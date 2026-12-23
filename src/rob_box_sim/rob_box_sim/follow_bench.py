"""Стенд слежения за человеком в чистом симе (#6080): насколько робот отстаёт и где встаёт.

Запускает его docker/sim/run_follow_bench.sh в контейнере ``follow``, когда Gazebo с человеком (``SIM_PERSON``) и Nav2
робота уже подняты, а поза в карте известна::

    python3 -m rob_box_sim.follow_bench run --scene doors --robot 0.15 --person 0.25 --out /results
    python3 -m rob_box_sim.follow_bench brake --out /results

``run`` повторяет тул ``follow_person``: цель ``NavigateToPose`` с его деревом, потом цели в ``goal_update`` по точкам
человека и лидару (follow_scene). Человек стоит ``stand_s``, идёт по маршруту сцены и встаёт; конец - робот догнал
его, потерял или вышло время. С ``--camera noisy`` точки человека - с ошибками и провалами камеры робота. Пишет
``run.json`` (follow_metrics) и ``track.csv``.

``brake`` - торможение перед стоящим человеком: команда вперёд, как с джойстика, пока сторож близости не остановит
робота. Пишет ``brake.json``: путь от первого нуля сторожа до остановки.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path
from typing import Callable

from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl

from rob_box_sim.follow_metrics import braking, caught_up, pair, person_clearance, pose_at, run_metrics
from rob_box_sim.follow_scene import CAMERAS, FRAME_PERIOD_S, Camera, Follower, Scene, load_scene
from rob_box_sim.geometry2d import Point, Pose2D
from rob_box_sim.nav_bench import Recorder, _pose_stamped, _spin_for, _yaw
from rob_box_sim.ros_exit import shutdown_rclpy
from rob_box_sim.walking_person import PERSON_CMD_TOPIC, PERSON_ODOM_TOPIC, Walk
from rob_box_sim.world_sdf import load_world_boxes

# Дерево, тема, шаг и свежесть скана тула follow_person (rob_box_mcp_tools/tools/follow.py).
FOLLOW_TREE = "/config/nav2/behavior_trees/follow_person.xml"
GOAL_UPDATE_TOPIC = "/goal_update"
STEP_S = 0.25
SCAN_MAX_AGE_S = 1.0

GROUND_TRUTH_TOPIC = "/sim/ground_truth/odom"
GUARD_STOP_TOPIC = "cmd_vel_emergency"
DRIVE_TOPIC = "cmd_vel_joy"
DRIVE_PERIOD_S = 0.05
DRIVE_LIMIT_S = 30.0
DRIVE_TURN_MAX = 0.3
BACK_OFF_MPS = -0.2
# Сколько держать команду после стопа: робот встал, запись до неподвижности есть.
HOLD_S = 2.0
# Дольше первого кадра с человеком не ждать: шумная камера не видит никого до 3.5 с подряд.
FIRST_FRAME_S = 10.0


class Stand:
    """Узел стенда: истина робота и человека по штампам Gazebo, лидар, нули сторожа, ходьба человека."""

    def __init__(self, nav):
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rob_box_nav_common.tf_lookup import Tf2Lookup
        from sensor_msgs.msg import LaserScan

        self.nav = nav
        self.recorder = Recorder(nav)
        self.truth: list[tuple[float, float, float, float]] = []
        self.person: list[tuple[float, float, float]] = []
        self.zeros: list[float] = []
        self.walk: Walk | None = None
        self.scan: tuple[float, ap.Scan] | None = None
        self._tf = Tf2Lookup(self.recorder.tf)
        self._twist = Twist
        self._goals = nav.create_publisher(PoseStamped, GOAL_UPDATE_TOPIC, 10)
        self._drive = nav.create_publisher(Twist, DRIVE_TOPIC, 10)
        self._person = nav.create_publisher(Twist, PERSON_CMD_TOPIC, 10)
        nav.create_subscription(Odometry, GROUND_TRUTH_TOPIC, self._on_truth, 50)
        nav.create_subscription(Odometry, PERSON_ODOM_TOPIC, self._on_person, 50)
        nav.create_subscription(Twist, GUARD_STOP_TOPIC, self._on_guard, 50)
        nav.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

    def now(self) -> float:
        return self.recorder.now()

    def robot(self) -> Pose2D:
        return Pose2D(*self.truth[-1][1:])

    def estimate(self) -> Pose2D | None:
        pose = self.recorder.estimate()
        return None if pose is None else Pose2D(*pose)

    def obstacles(self, robot: Pose2D | None) -> list[Point] | None:
        """Точки лидара в карте, как у тула; ``None`` - нет позы робота или свежего скана."""
        if robot is None or self.scan is None or self.now() - self.scan[0] > SCAN_MAX_AGE_S:
            return None
        scan = self.scan[1]
        laser = self._tf.latest("base_footprint", scan.frame_id, 0.0)
        return fl.obstacle_points(scan, laser, (robot.x, robot.y), robot.yaw)

    def ready(self) -> bool:
        return bool(self.truth and self.person and self.scan and self.recorder.estimate())

    def send_goal(self, goal: Pose2D) -> None:
        self._goals.publish(_pose_stamped(self.nav, goal))

    def drive(self, speed: float, done: Callable[[], bool]) -> None:
        """Команда ``speed`` вдоль оси x мира, как с джойстика, пока не ``done()``; курс и y держит у нуля."""
        import rclpy

        begun, sent = self.now(), -math.inf
        while not done():
            now = self.now()
            if now - begun > DRIVE_LIMIT_S:
                raise SystemExit(f"[follow] {speed} м/с: за {DRIVE_LIMIT_S:.0f} с не доехал ({self.robot()})")
            if now - sent >= DRIVE_PERIOD_S:
                robot, sent = self.robot(), now
                turn = -robot.yaw - (robot.y if speed > 0 else -robot.y)
                self._drive.publish(self._command(speed, turn=max(-DRIVE_TURN_MAX, min(DRIVE_TURN_MAX, turn))))
            rclpy.spin_once(self.nav, timeout_sec=0.01)

    def _command(self, vx: float, vy: float = 0.0, turn: float = 0.0):
        message = self._twist()
        message.linear.x, message.linear.y, message.angular.z = float(vx), float(vy), float(turn)
        return message

    def _on_truth(self, message) -> None:
        pose = message.pose.pose
        self.truth.append((_stamp(message), pose.position.x, pose.position.y, _yaw(pose.orientation)))

    def _on_person(self, message) -> None:
        at, place = _stamp(message), message.pose.pose.position
        self.person.append((at, place.x, place.y))
        if self.walk is not None:
            self._person.publish(self._command(*self.walk.command(at, (place.x, place.y))))

    def _on_guard(self, _message) -> None:
        self.zeros.append(self.now())

    def _on_scan(self, message) -> None:
        angles, limits = (message.angle_min, message.angle_increment), (message.range_min, message.range_max)
        self.scan = self.now(), ap.Scan(message.header.frame_id, *angles, *limits, message.ranges)


def _stamp(message) -> float:
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def connect() -> Stand:
    """Узел на часах сима; Nav2 активен, позы робота и человека приходят."""
    import rclpy
    from nav2_simple_commander.robot_navigator import BasicNavigator
    from rclpy.parameter import Parameter

    rclpy.init()
    nav = BasicNavigator(node_name="sim_follow_bench")
    nav.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    stand = Stand(nav)
    nav.waitUntilNav2Active(navigator="bt_navigator", localizer="bt_navigator")
    deadline = time.monotonic() + 60
    while not stand.ready():
        if time.monotonic() > deadline:
            raise SystemExit(
                f"[follow] за минуту не пришло: истина робота {len(stand.truth)}, человека {len(stand.person)}, "
                f"сканов {int(stand.scan is not None)}, поза в карте {stand.recorder.estimate()}"
            )
        rclpy.spin_once(nav, timeout_sec=0.2)
    _spin_for(nav, 3.0)
    return stand


def follow(stand: Stand, scene: Scene, camera: Camera, speed: float) -> dict:
    """Слежение одной сцены: исход, сколько кадров было и на скольких человек, сколько каких целей послано."""
    nav, deadline = stand.nav, stand.now() + FIRST_FRAME_S

    def shoot() -> None:
        camera.shoot(stand.now(), stand.robot(), stand.estimate(), stand.person[-1][1:])

    shoot()
    while not (first := camera.drain(math.inf)):
        if stand.now() > deadline:
            raise SystemExit("[follow] на старте камера не видит человека")
        _spin_for(nav, FRAME_PERIOD_S)
        shoot()
    follower = Follower(first[0], stand.now())

    def ended(outcome: str) -> dict:
        return {
            "outcome": outcome,
            "frames": camera.shots,
            "frames_seen": camera.seen,
            "goals": dict(follower.goals),
        }

    robot = stand.estimate()
    if not nav.goToPose(_pose_stamped(nav, follower.goal(robot, stand.obstacles(robot))), behavior_tree=FOLLOW_TREE):
        return ended("rejected")
    stand.walk = Walk(scene.route, speed, stand.now() + scene.stand_s)
    next_frame = next_step = 0.0
    while not nav.isTaskComplete():
        now = stand.now()
        if now >= next_frame:
            next_frame = now + FRAME_PERIOD_S
            shoot()
        if now < next_step:
            continue
        next_step = now + STEP_S
        robot = stand.estimate()
        goal = follower.step(camera.drain(now), robot, now, stand.obstacles(robot))
        if goal is not None:
            stand.send_goal(goal)
        if follower.lost(now):
            outcome = "lost"
        elif follower.no_way(now):
            outcome = "no_way"
        elif caught_up(pair(stand.truth, stand.person), stand.walk.end) is not None:
            outcome = "caught_up"
        elif now > stand.walk.end + scene.catch_up_s:
            outcome = "timeout"
        else:
            continue
        nav.cancelTask()
        _spin_for(nav, 1.0)
        return ended(outcome)
    return ended(f"nav2_{nav.getResult().name.lower()}")


def run(stand: Stand, args) -> dict:
    scene = load_scene(args.scenes, args.scene)
    boxes = load_world_boxes(args.worlds_dir / f"{scene.world}.sdf")
    camera = Camera(boxes, detector=CAMERAS[args.camera], seed=args.seed)
    begun, wall = stand.now(), time.monotonic()
    outcome = follow(stand, scene, camera, args.person)
    ended = stand.now()
    result = {
        "scene": scene.name,
        "robot_mps": args.robot,
        "person_mps": args.person,
        "camera": args.camera,
        **outcome,
        "time_s": round(ended - begun, 1),
        "rtf": round((ended - begun) / (time.monotonic() - wall), 2),
    }
    if stand.walk is not None:
        samples = [sample for sample in pair(stand.truth, stand.person) if sample.t >= begun]
        result.update(run_metrics(samples, stand.walk, boxes, stand.zeros))
        with open(args.out / "track.csv", "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["t", "x", "y", "yaw", "person_x", "person_y"])
            for t, robot, person in samples:
                writer.writerow([f"{value:.3f}" for value in (t - begun, robot.x, robot.y, robot.yaw, *person)])
    return result


def brake(stand: Stand, args) -> list[dict]:
    """Остановки сторожа перед стоящим человеком; между ними робот отъезжает на старт."""
    rows = []
    for speed in [speed for speed in args.speeds for _ in range(args.repeat)]:
        stand.zeros.clear()
        stand.drive(speed, lambda: bool(stand.zeros) and stand.now() > stand.zeros[0] + HOLD_S)
        stop_at, person = stand.zeros[0], stand.person[-1][1:]
        measured = braking(stand.truth, stop_at)
        if measured is None:
            raise SystemExit(f"[follow] {speed} м/с: за {HOLD_S} с после стопа робот не встал ({stand.robot()})")
        rows.append(
            {
                "command_mps": speed,
                **measured,
                "clearance_at_stop_m": round(person_clearance(pose_at(stand.truth, stop_at), person), 3),
                "clearance_left_m": round(person_clearance(stand.robot(), person), 3),
            }
        )
        print("[follow] " + json.dumps(rows[-1], ensure_ascii=False), flush=True)
        stand.drive(BACK_OFF_MPS, lambda: stand.robot().x <= 0.0)
        _spin_for(stand.nav, 2.0)
    return rows


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Стенд слежения за человеком (сим)")
    commands = parser.add_subparsers(dest="command", required=True)
    one = commands.add_parser("run", help="одна сцена")
    one.add_argument("--scene", required=True)
    one.add_argument("--robot", type=float, required=True, help="скорость робота, м/с: подпись, задаёт её оверлей Nav2")
    one.add_argument("--person", type=float, required=True, help="скорость человека, м/с")
    one.add_argument("--camera", choices=sorted(CAMERAS), default="exact")
    one.add_argument("--seed", type=int, default=0, help="зерно шумной камеры: какие кадры она пропустит")
    one.add_argument("--scenes", type=Path, default=Path("/follow/scenarios/follow.yaml"))
    one.add_argument("--worlds-dir", type=Path, default=Path("/sim_worlds"))
    stops = commands.add_parser("brake", help="торможение перед стоящим человеком")
    stops.add_argument("--speeds", type=float, nargs="+", default=[0.25, 0.4, 0.5])
    stops.add_argument("--repeat", type=int, default=3)
    for command in (one, stops):
        command.add_argument("--out", type=Path, default=Path("/results"))
    args = parser.parse_args(argv)

    import rclpy

    stand = connect()
    if args.command == "run":
        name, result = "run.json", run(stand, args)
        print("[follow] " + json.dumps(result, ensure_ascii=False), flush=True)
    else:
        name, result = "brake.json", brake(stand, args)
    (args.out / name).write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    stand.nav.destroy_node()
    shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""Прогон слоя карты в симе (#4369, ADR-0169 §7.2): робот объезжает кабинеты, слой собирает предметы.

Запускает его docker/sim/run_map_layer_bench.sh в контейнере ``lap``, когда Gazebo с миром ``building``, rtabmap, Nav2 и
узел слоя подняты::

    python3 -m rob_box_sim.map_layer_bench map
    python3 -m rob_box_sim.map_layer_bench lap S1 --seed 1 --out /results/1-s1.json

``map`` - проезд по кабинетам, пока rtabmap снимает карту. ``lap`` - проезд сценария (``map_layer_scene.RIDES``) по
готовой карте; запись проезда (``map_layer_lap``) судит ``map_layer_metrics``.

Рулит стенд по истине Gazebo, как оператор с пультом. Слою он отдаёт то же, что робот: кадры ``/perception/frames``, где
предметы - по правде мира, а место камеры - то, которое робот сам нашёл на карте. Ошибка локализации доходит до слоя.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from collections import deque
from pathlib import Path
from typing import Callable, Iterable, Iterator, Sequence

from rob_box_nav_common import map_layer_status
from rob_box_perception import camera_frame
from rob_box_perception.observation_frames import (
    FRAME_STATUS_NO_TRANSFORM,
    FRAME_STATUS_OK,
    FRAME_STATUS_TRANSFORM_STALE,
    LookupFn,
    NoTransform,
    TransformStale,
)

from rob_box_sim.building_survey import Leg, LegRun, pivot_of
from rob_box_sim.geometry2d import Pose2D
from rob_box_sim.map_layer_lap import Lap
from rob_box_sim.map_layer_scene import RIDES, rooms_route
from rob_box_sim.nav_bench import _yaw
from rob_box_sim.ros_exit import shutdown_rclpy
from rob_box_sim.truth_detections import TruthCamera

GROUND_TRUTH_TOPIC = "/sim/ground_truth/odom"
#: Вход веб-пульта twist_mux: сторож близости за ним остаётся в цепочке.
TELEOP_TOPIC = "/cmd_vel_web"
#: Такт руления; истина Gazebo приходит чаще.
TICK_S = 0.05
#: Шаг кадров камеры робота, 2 к/с, и сколько кадр ждёт место робота на свой штамп.
FRAME_S = 0.5
POSE_WAIT_S = 0.5
#: Робот на месте: истина и то, где он себя считает, расходятся не больше, м.
SEATED_M = 0.3
#: Сколько ждать, пока робот найдёт себя, а слой начнёт собирать, и сколько стоять в конце: слой дорассказывает.
READY_S = 120.0
LINGER_S = 5.0
#: Стоя rtabmap к карте не привязывается: пока слой ждёт, робот поворачивается туда и обратно, рад/с и с в сторону.
SWING_RADPS = 0.3
SWING_S = 2.0
#: Истины нет столько настоящих секунд - Gazebo встал.
SILENT_S = 30.0

#: Штамп истины, с, и где робот на самом деле.
Tick = tuple[float, Pose2D]
#: Команда стику: вперёд, м/с, и поворот, рад/с.
Push = Callable[[float, float], None]
#: Где робот себя считает на этот штамп и статус; ``None`` - не знает.
Locate = Callable[[float], tuple[Pose2D | None, str]]


class Shutter:
    """Камера на ходу: кадр раз в ``FRAME_S`` с местом робота на штамп кадра.

    Место на карте приходит позже истины Gazebo: кадр ждёт его до ``POSE_WAIT_S``. Слою кадры уходят по порядку.
    """

    def __init__(self, lap: Lap, camera: TruthCamera, locate: Locate, send: Callable[[str], None]) -> None:
        self._lap = lap
        self._camera = camera
        self._locate = locate
        self._send = send
        self._taken: deque[Tick] = deque()
        self._next_at = -math.inf

    def tick(self, now: float, truth: Pose2D) -> None:
        # Полтакта - на дробные штампы: иначе кадр съезжал бы на такт.
        if now > self._next_at - TICK_S / 2:
            self._next_at = now + FRAME_S
            self._taken.append((now, truth))
        while self._taken and self._develop(now, *self._taken[0]):
            self._taken.popleft()

    def _develop(self, now: float, stamp: float, truth: Pose2D) -> bool:
        """Записать кадр и отдать его слою. ``False`` - место на его штамп ещё не пришло."""
        estimate, status = self._locate(stamp)
        if status == FRAME_STATUS_TRANSFORM_STALE and now - stamp < POSE_WAIT_S:
            return False
        view = self._camera.look(truth)
        self._lap.saw(stamp, truth, estimate, view)
        self._send(camera_frame.payload(self._camera.frame(stamp, view, estimate, status)))
        return True


def locate(lookup: LookupFn, stamp: float) -> tuple[Pose2D | None, str]:
    """Где робот себя считает на карте; не знает - причина теми же словами, что у узла детекций."""
    try:
        base = lookup("map", "base_footprint", stamp, 0.0)
    except NoTransform:
        return None, FRAME_STATUS_NO_TRANSFORM
    except TransformStale:
        return None, FRAME_STATUS_TRANSFORM_STALE
    return Pose2D(base.translation[0], base.translation[1], base.yaw), FRAME_STATUS_OK


def filmed(ticks: Iterable[Tick], shutter: Shutter) -> Iterator[Tick]:
    """Те же такты с включённой камерой. Снимает она и стоя: без свежих кадров слой не собирает."""
    for now, truth in ticks:
        shutter.tick(now, truth)
        yield now, truth


def lacks(lap: Lap, carried_to: Pose2D | None) -> list[str]:
    """Чего не хватает, чтобы ехать. Перенесённый робот своего места не знает: слою остаётся только быть на связи."""
    if not lap.samples:
        return ["кадров нет"]
    last = lap.samples[-1]
    missing = []
    if carried_to is not None:
        away = math.dist(last.truth[:2], (carried_to.x, carried_to.y))
        if away > SEATED_M:
            missing.append(f"робот не перенесён, до места {away:.1f} м")
    elif last.estimate is None:
        missing.append("робот не знает, где он на карте")
    elif (error := math.dist(last.truth[:2], last.estimate[:2])) > SEATED_M:
        missing.append(f"робот ошибается местом на {error:.1f} м")
    if not lap.layer:
        missing.append("слой молчит")
    elif carried_to is None and not lap.layer[-1]["collecting"]:
        missing.append(f"слой не собирает: {lap.layer[-1]['why']}")
    return missing


def wait_ready(ticks: Iterator[Tick], lap: Lap, carried_to: Pose2D | None, push: Push) -> None:
    """Не ехать, пока робот не найдёт себя, а слой не начнёт собирать. Перенесённому искать себя рано: он стоит."""
    begun = None
    for now, _ in ticks:
        begun = now if begun is None else begun
        waited = now - begun
        missing = lacks(lap, carried_to)
        if not missing:
            push(0.0, 0.0)
            _say("ready", wait_s=waited)
            return
        if waited > READY_S:
            raise SystemExit(f"[map_layer] {READY_S:.0f} с прошло, а ехать нельзя: {'; '.join(missing)}")
        if carried_to is None:
            push(0.0, SWING_RADPS if waited % (2 * SWING_S) < SWING_S else -SWING_RADPS)


def drive(ticks: Iterator[Tick], legs: Sequence[Leg], push: Push) -> None:
    """Проехать отрезки, как оператор с пультом. Робот встал и не поехал - прогон кончен."""
    now, pose = next(ticks)
    corner = pivot_of(pose)
    for leg in legs:
        run, begun = LegRun(leg, corner, now, pose), now
        while run.passed is None:
            now, pose = next(ticks)
            push(*run.command(now, pose))
        where = {"x": pose.x, "y": pose.y, "yaw": pose.yaw}
        _say(leg.name, ok=run.passed, dur_s=now - begun, cross_max_m=run.cross_max_m, retries=run.retries, **where)
        if not run.passed:
            raise SystemExit(f"[map_layer] {leg.name}: робот встал у ({pose.x:.2f}, {pose.y:.2f}) и дальше не едет")
        corner = (leg.x, leg.y)


def stand_still(ticks: Iterator[Tick], push: Push, seconds: float) -> None:
    """Постоять, отпустив стик."""
    begun, _ = next(ticks)
    for now, _ in ticks:
        push(0.0, 0.0)
        if now - begun >= seconds:
            return


class Stand:
    """Узел стенда: истина Gazebo, стик, место робота на карте, кадры и рассказ слоя.

    Своих часов у него нет: время - штампы истины.
    """

    def __init__(self, node):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rob_box_perception.observation_frames import Tf2Lookup
        from rob_box_perception.utils.pull_tf import PullTfBuffer
        from std_msgs.msg import String

        self._node = node
        self._lookup = Tf2Lookup(PullTfBuffer(node))
        self._twist, self._string = Twist, String
        self._stick = node.create_publisher(Twist, TELEOP_TOPIC, 10)
        self._frames = node.create_publisher(String, camera_frame.TOPIC, 10)
        self._truth: Tick | None = None
        node.create_subscription(Odometry, GROUND_TRUTH_TOPIC, self._on_truth, 1)

    def truths(self) -> Iterator[Tick]:
        """Истина робота раз в ``TICK_S``. Замолчала - прогон кончен, а не висит."""
        import rclpy

        at, heard = -math.inf, time.monotonic()
        while True:
            rclpy.spin_once(self._node, timeout_sec=0.1)
            if self._truth is not None and self._truth[0] >= at + TICK_S:
                at, heard = self._truth[0], time.monotonic()
                yield self._truth
            elif time.monotonic() - heard > SILENT_S:
                raise SystemExit(f"[map_layer] {GROUND_TRUTH_TOPIC} молчит {SILENT_S:.0f} с: Gazebo встал")

    def push(self, forward: float, turn: float) -> None:
        message = self._twist()
        message.linear.x, message.angular.z = float(forward), float(turn)
        self._stick.publish(message)

    def locate(self, stamp: float) -> tuple[Pose2D | None, str]:
        return locate(self._lookup, stamp)

    def show(self, text: str) -> None:
        """Кадр слою."""
        self._frames.publish(self._string(data=text))

    def listen(self, heard: Callable[[str], None]) -> None:
        """Рассказ слоя, с последнего сообщения."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        kept = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._node.create_subscription(self._string, map_layer_status.TOPIC, lambda message: heard(message.data), kept)

    def _on_truth(self, message) -> None:
        stamp, pose = message.header.stamp, message.pose.pose
        self._truth = (
            stamp.sec + stamp.nanosec * 1e-9,
            Pose2D(pose.position.x, pose.position.y, _yaw(pose.orientation)),
        )


def survey(stand: Stand) -> None:
    """Проезд, по которому rtabmap снимет карту."""
    ticks = stand.truths()
    drive(ticks, rooms_route(), stand.push)
    stand_still(ticks, stand.push, LINGER_S)


def record(stand: Stand, scenario: str, seed: int) -> Lap:
    """Проезд сценария с камерой и слоем."""
    ride = RIDES[scenario]
    lap = Lap(scenario, list(ride.without), {name: list(shift) for name, shift in ride.moved.items()})
    stand.listen(lap.heard)
    scene = lap.scene()
    camera = TruthCamera(scene.boxes, scene.classes, seed=seed)
    ticks = filmed(stand.truths(), Shutter(lap, camera, stand.locate, stand.show))
    wait_ready(ticks, lap, ride.carried_to, stand.push)
    drive(ticks, ride.legs, stand.push)
    stand_still(ticks, stand.push, LINGER_S)
    return lap


def _say(what: str, **values) -> None:
    """Строка журнала прогона."""
    numbers = {key: round(value, 2) if isinstance(value, float) else value for key, value in values.items()}
    print(f"[map_layer] {what} {json.dumps(numbers, ensure_ascii=False)}", flush=True)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Прогон слоя карты (сим)")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("map", help="проезд, пока rtabmap снимает карту")
    ride = commands.add_parser("lap", help="проезд сценария по готовой карте")
    ride.add_argument("scenario", choices=sorted(RIDES))
    ride.add_argument("--seed", type=int, required=True, help="зерно ошибок детектора")
    ride.add_argument("--out", type=Path, required=True, help="куда записать проезд")
    args = parser.parse_args(argv)

    import rclpy

    rclpy.init()
    node = rclpy.create_node("sim_map_layer_bench")
    try:
        stand = Stand(node)
        if args.command == "map":
            survey(stand)
        else:
            record(stand, args.scenario, args.seed).save(args.out)
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

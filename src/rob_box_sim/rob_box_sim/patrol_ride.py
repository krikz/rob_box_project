"""Обход дома в симе: настоящий тул ``patrol`` объезжает точки и оглядывается, судит правда Gazebo.

Запускает его docker/sim/run_map_layer_bench.sh в контейнере ``lap``, когда Gazebo с миром ``building``, rtabmap и Nav2 подняты::

    python3 -m rob_box_sim.patrol_ride --out /results/patrol.json

Едет тот же код, что в ``mcp_server``: Nav2, замки руля, сторож локализации. Вместо узла зрения - :class:`Eyes`: он отвечает так же,
двумя ответами и в те же сроки, и запоминает, где робот на самом деле стоял на каждом снимке.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
import threading
import time
import types
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

from rob_box_perception.room_look import ANSWER_SUFFIX, REQUEST_TOPIC, RESULT_TOPIC

from rob_box_sim import building_floor as bf
from rob_box_sim.geometry2d import Pose2D, clearance
from rob_box_sim.map_item_trips import MAP_DB, at_work, free_the_wheel
from rob_box_sim.map_layer_bench import GROUND_TRUTH_TOPIC
from rob_box_sim.nav_bench import _yaw
from rob_box_sim.robot_camera import CAMERA_HFOV
from rob_box_sim.ros_exit import shutdown_rclpy

#: Точки у входа: холл, тамбур, вахта и комнаты с узкой дверью и мебелью.
PLACES = ("холл", "вход", "вахта", "столовая", "аудитория 101")
#: Сколько на роботе идёт снимок и сколько думает модель, с (замер 30.12.2026: 1,4 и 4-11).
SHOT_S = 1.4
ANSWER_S = 7.0
#: Открытое окно, которое обход обязан найти: место и номер взгляда - и что робот о нём скажет.
OPEN_WINDOW = ("столовая", 2)
FOUND = "Столовая: открыто окно."
#: Сколько ждать, пока робот найдёт себя на карте, и как часто писать путь, с.
READY_S = 90.0
TRACK_S = 0.2
#: Планки: снимков на месте, сколько градусов комнаты может остаться неснятым, насколько от старта робот вернулся, м.
LOOKS = 6
UNSEEN_MAX_DEG = 10.0
HOME_M = 0.35


@dataclass(frozen=True)
class Look:
    """Снимок: где робот на самом деле стоял и куда смотрел."""

    place: str
    x: float
    y: float
    yaw: float


@dataclass
class Ride:
    """Обход целиком."""

    success: bool = False
    said: str = ""
    data: Mapping[str, Any] = field(default_factory=dict)
    took_s: float = 0.0
    looks: list[Look] = field(default_factory=list)
    #: Подписи снимков, ушедших хозяину в Telegram.
    photos: list[str] = field(default_factory=list)
    #: Путь: x, y, курс.
    track: list[tuple[float, float, float]] = field(default_factory=list)
    #: Самое тесное место: от корпуса до стен и мебели, м.
    clear_m: float = math.inf

    def of(self, place: str) -> list[Look]:
        return [look for look in self.looks if look.place == place]

    @property
    def home_m(self) -> float:
        """От старта до места, где робот кончил."""
        return math.dist(self.track[0][:2], self.track[-1][:2]) if self.track else math.inf


def unseen_deg(looks: Sequence[Look]) -> float:
    """Самый широкий сектор комнаты, которого нет ни на одном снимке, град."""
    if not looks:
        return 360.0
    yaws = sorted(look.yaw % (2 * math.pi) for look in looks)
    steps = [after - before for before, after in zip(yaws, [*yaws[1:], yaws[0] + 2 * math.pi])]
    return max(0.0, math.degrees(max(steps) - CAMERA_HFOV))


def failures(ride: Ride) -> list[str]:
    """Чего обход не сделал; пусто - всё взято."""
    wrong = [] if ride.success else ["обход сорвался"]
    for place in PLACES:
        looks = ride.of(place)
        if len(looks) != LOOKS:
            wrong.append(f"{place}: снимков {len(looks)} вместо {LOOKS}")
        elif unseen_deg(looks) > UNSEEN_MAX_DEG:
            wrong.append(f"{place}: не снято {unseen_deg(looks):.0f}°")
    if not ride.said.startswith(FOUND[:-1]) or ride.photos != [FOUND]:
        wrong.append(f"открытое окно не названо: «{ride.said}», снимки {ride.photos}")
    if ride.clear_m <= 0.0:
        wrong.append("задел стену или мебель")
    if ride.home_m > HOME_M:
        wrong.append(f"до старта {ride.home_m:.2f} м")
    return wrong


def report(ride: Ride) -> list[str]:
    """Обход словами: итог, места и чего он не сделал."""
    took = f"{ride.took_s:.0f} с, теснее всего {ride.clear_m:.2f} м, до старта {ride.home_m:.2f} м"
    lines = [f"{took}: {ride.said}"]
    for place in PLACES:
        looks = ride.of(place)
        lines.append(f"{place}: снимков {len(looks)}, не снято {unseen_deg(looks):.0f}°")
    return lines + [f"НЕ ВЗЯТО: {what}" for what in failures(ride)]


class Watch:
    """Правда Gazebo: где робот, каким путём ехал и насколько тесно ему было."""

    def __init__(self, ride: Ride) -> None:
        self._ride = ride
        self._solid = bf.floor_boxes()
        self._next_at = -math.inf
        self.pose: Pose2D | None = None

    def on_truth(self, message: Any) -> None:
        stamp, pose = message.header.stamp, message.pose.pose
        self.at(stamp.sec + stamp.nanosec * 1e-9, Pose2D(pose.position.x, pose.position.y, _yaw(pose.orientation)))

    def at(self, now: float, pose: Pose2D) -> None:
        self.pose = pose
        if now >= self._next_at:
            self._next_at = now + TRACK_S
            self._ride.track.append((pose.x, pose.y, pose.yaw))
            self._ride.clear_m = min(self._ride.clear_m, clearance(pose, self._solid))


class Eyes:
    """Узел зрения робота: «снял» через :data:`SHOT_S`, что на снимке - ещё через :data:`ANSWER_S`."""

    def __init__(self, watch: Watch, ride: Ride, tell: Callable[[str], None], sleep: Callable[[float], None] = time.sleep) -> None:
        self._watch, self._ride, self._tell, self._sleep = watch, ride, tell, sleep

    def on_request(self, message: Any) -> None:
        threading.Thread(target=self.look, args=(json.loads(message.data),), daemon=True).start()

    def look(self, request: Mapping[str, str]) -> None:
        place = request["who"].removeprefix("обход ")
        self._sleep(SHOT_S)
        truth, number = self._watch.pose, len(self._ride.of(place))
        self._ride.looks.append(Look(place, truth.x, truth.y, truth.yaw))
        self._say(request["request_id"], ok=True)
        self._sleep(ANSWER_S)
        window = "yes" if (place, number) == OPEN_WINDOW else "no"
        answers = {"window": window, "water": "not_visible", "light": "no"}
        self._say(request["request_id"] + ANSWER_SUFFIX, ok=True, answers=answers, id=f"{place}-{number}")

    def _say(self, request_id: str, **said: Any) -> None:
        self._tell(json.dumps({"request_id": request_id, **said}, ensure_ascii=False))


def the_tool(node: Any, folder: Path, ride: Ride) -> Any:
    """``patrol`` над узлом ``node`` - собран, как в ``mcp_server``; точки - в базе в ``folder``."""
    import rob_box_mcp_tools

    # Пакет тулов тянет за собой музыку, голос и сеть: в образе сима их нет, а обходу они не нужны.
    tools = types.ModuleType("rob_box_mcp_tools.tools")
    tools.__path__ = [str(Path(rob_box_mcp_tools.__file__).parent / "tools")]
    sys.modules.setdefault(tools.__name__, tools)
    from rob_box_mcp_tools.map_pose import MapPoseSource, OnDemandTf
    from rob_box_mcp_tools.tools.patrol import PatrolTool
    from rob_box_mcp_tools.waypoint_store import WaypointStore

    store = WaypointStore(str(folder / "waypoints.db"))
    store.create_map("этаж", db_path=MAP_DB)
    for point in bf.named_points():
        if point.label in PLACES:
            store.save_waypoint(point.label, point.x, point.y, point.yaw, frame_id="map")

    def post(_chat: Any, photo: str, _kind: str) -> None:
        ride.photos.append(json.loads(photo)["caption"])

    return PatrolTool(node, store, MapPoseSource(lambda: OnDemandTf(node)), post)


def go(tool: Any, watch: Watch, ride: Ride) -> None:
    """Дождаться, пока робот знает, где он, а руль свободен, - и обойти."""
    until = time.monotonic() + READY_S
    while watch.pose is None or not tool._pose_source().ok or tool.twist_locks.block() is not None:
        if time.monotonic() > until:
            raise SystemExit(f"[patrol] {READY_S:.0f} с прошло, а ехать нельзя: {tool._pose_source()}, руль {tool.twist_locks.block()}")
        time.sleep(1.0)
    begun = time.monotonic()
    result = tool.execute()
    ride.took_s = time.monotonic() - begun
    ride.success, ride.data = bool(result.success), result.data or {}
    ride.said = str(ride.data.get("summary") or result.message or result.error)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Обход дома (сим)")
    parser.add_argument("--out", type=Path, required=True, help="куда записать обход")
    args = parser.parse_args(argv)

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    from std_msgs.msg import String

    rclpy.init()
    bench = rclpy.create_node("sim_patrol_bench")
    robot = rclpy.create_node("sim_patrol", parameter_overrides=[Parameter("use_sim_time", value=True)])
    ride = Ride()
    try:
        watch = Watch(ride)
        bench.create_subscription(Odometry, GROUND_TRUTH_TOPIC, watch.on_truth, 1)
        voice = bench.create_publisher(String, RESULT_TOPIC, 10)
        eyes = Eyes(watch, ride, lambda text: voice.publish(String(data=text)))
        bench.create_subscription(String, REQUEST_TOPIC, eyes.on_request, 10)
        free_the_wheel(robot)
        with tempfile.TemporaryDirectory() as folder, at_work(robot), at_work(bench):
            go(the_tool(robot, Path(folder), ride), watch, ride)
    finally:
        args.out.write_text(json.dumps(asdict(ride), ensure_ascii=False, indent=1), encoding="utf-8")
        for line in report(ride):
            print(f"[patrol] {line}", flush=True)
        bench.destroy_node()
        robot.destroy_node()
        shutdown_rclpy(rclpy)
    return 1 if failures(ride) else 0


if __name__ == "__main__":
    raise SystemExit(main())

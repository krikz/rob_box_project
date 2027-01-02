"""S5 слоя карты (#4369, ADR-0169 §7.2): «поезжай к столу» в симе, по правде Gazebo.

Запускает его docker/sim/run_map_layer_bench.sh в контейнере ``lap``, когда слой уже помнит кабинеты::

    python3 -m rob_box_sim.map_item_trips --out /results/trips.json

Едет настоящий тул ``go_to_map_item`` - тот же код, что в ``mcp_server``: тема слоя, костмап и планировщик Nav2, замки
руля, сторож локализации. Вместо модели - готовые просьбы (``ERRANDS``), вместо реестра карт робота - такая же база с
точками кабинетов. Камера снимает всю дорогу, как на проезде (``map_layer_bench``).

Куда робот встал, судит правда Gazebo: сколько от корпуса до края предмета, куда смотрит нос и не задел ли он чего.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
import threading
import types
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Iterator, Mapping, Sequence

from rob_box_sim.geometry2d import ROBOT_FOOTPRINT, Box, Pose2D, clearance, signed_distance, wrap_angle
from rob_box_sim.map_layer_bench import Shutter, Stand, Tick, _say, filmed, wait_ready
from rob_box_sim.map_layer_lap import Lap
from rob_box_sim.map_layer_scene import furnished
from rob_box_sim.ros_exit import shutdown_rclpy
from rob_box_sim.truth_detections import TruthCamera

from rob_box_sim import building_floor as bf

#: Карта, на которой стенд ездит: её файл в контейнерах rtabmap и слоя.
MAP_DB = "/maps/rtabmap.db"
#: Зерно ошибок детектора: у проездов ``map_layer_bench`` - 1…6.
SEED = 7
#: Сколько ждать после ответа тула, с: робот докатывается, а нос он доворачивает уже у цели.
SETTLE_S = 2.0
#: Замки руля и как часто их шлют на роботе, с.
LOCKS = ("/joystick_lock", "/teleop_lock")
LOCK_PERIOD_S = 0.05


@dataclass(frozen=True)
class Errand:
    """Просьба человека - аргументами тула - и предмет сцены, который он имел в виду."""

    item: str
    target: str
    near: str = ""
    nearest: bool = False

    def said(self) -> str:
        """Она же словами, для таблицы."""
        words = f"{'ближайший ' if self.nearest else ''}{self.target}"
        return f"{words}, {self.near}" if self.near else words


#: Пять подъездов подряд из холла - к предметам, которые проезды S1 и S2 находят каждый раз. До ближайшего стула по
#: прямой - через стену, в соседний кабинет, а у точки аудитории 203 за стеной ещё и стол соседней. В столовой столов
#: несколько, и слой может помнить не один: там просят ближайший.
ERRANDS = (
    Errand("canteen_table_3_3", "стол", near="столовая", nearest=True),
    Errand("room_207_desk", "стол", near="аудитория 207"),
    Errand("room_208_chair", "стул", nearest=True),
    Errand("room_203_desk", "стол", near="аудитория 203"),
    Errand("room_211_desk", "стол", near="аудитория 211"),
)


@dataclass(frozen=True)
class Trip:
    """Поездка: что просили и что вышло."""

    item: str
    said: str
    #: Что ответил тул: удалось ли, фраза и данные.
    success: bool
    answer: str
    data: Mapping[str, Any]
    #: Где робот встал на самом деле: x, y, курс.
    stop: tuple[float, float, float]
    #: От корпуса до края предмета, м, и на сколько градусов нос смотрит мимо него.
    gap_m: float
    off_deg: float
    #: Самое тесное место дороги: от корпуса до стен и мебели, м. Не больше нуля - задел.
    clear_m: float
    took_s: float

    @classmethod
    def load_all(cls, path: Path) -> list["Trip"]:
        return [cls(**{**row, "stop": tuple(row["stop"])}) for row in json.loads(path.read_text(encoding="utf-8"))]


def save_all(trips: Sequence[Trip], path: Path) -> None:
    path.write_text(json.dumps([asdict(trip) for trip in trips], ensure_ascii=False, indent=1), encoding="utf-8")


def gap_to(pose: Pose2D, box: Box) -> float:
    """От корпуса робота до края предмета, м."""
    return signed_distance(ROBOT_FOOTPRINT.corners_at(pose), box.corners())


def nose_off_deg(pose: Pose2D, box: Box) -> float:
    """На сколько градусов нос смотрит мимо предмета; прямо в него - 0."""
    turns = [wrap_angle(math.atan2(y - pose.y, x - pose.x) - pose.yaw) for x, y in box.corners()]
    if min(turns) <= 0.0 <= max(turns) and max(turns) - min(turns) < math.pi:
        return 0.0
    return math.degrees(min(abs(turn) for turn in turns))


def travel(ticks: Iterator[Tick], errand: Errand, go: Callable[..., Any], box: Box) -> Trip:
    """Одна поездка к предмету ``box``. ``go`` - тул: он ждёт её конца в своём потоке, а здесь идут кадры и правда."""
    solid = bf.floor_boxes()  # стульев в мире нет, они есть только у детектора: задеть стул нельзя
    clear, begun, answered = math.inf, None, None
    with ThreadPoolExecutor(max_workers=1) as pool:
        answer = pool.submit(go, target=errand.target, near=errand.near, nearest=errand.nearest)
        for now, truth in ticks:
            begun = now if begun is None else begun
            clear = min(clear, clearance(truth, solid))
            if answered is None and answer.done():
                answered = now
            if answered is not None and now - answered >= SETTLE_S:
                break
    result = answer.result()
    return Trip(
        item=errand.item,
        said=errand.said(),
        success=bool(result.success),
        answer=str(result.message or result.error or ""),
        data=result.data or {},
        stop=(truth.x, truth.y, truth.yaw),
        gap_m=gap_to(truth, box),
        off_deg=nose_off_deg(truth, box),
        clear_m=clear,
        took_s=answered - begun,
    )


def tools_of_robot() -> None:
    """Пакет тулов робота без его ``__init__``: тот тянет за собой музыку, голос и сеть, а в образе сима их нет."""
    import rob_box_mcp_tools

    tools = types.ModuleType("rob_box_mcp_tools.tools")
    tools.__path__ = [str(Path(rob_box_mcp_tools.__file__).parent / "tools")]
    sys.modules.setdefault(tools.__name__, tools)


def the_tool(node: Any, folder: Path) -> Any:
    """``go_to_map_item`` над узлом ``node`` - собран, как в ``mcp_server``; точки кабинетов - в базе в ``folder``."""
    tools_of_robot()
    from rob_box_mcp_tools.map_layer_source import MapLayerSource
    from rob_box_mcp_tools.map_pose import MapPoseSource, OnDemandTf
    from rob_box_mcp_tools.tools.map_item_trip import GoToMapItemTool
    from rob_box_mcp_tools.waypoint_store import WaypointStore

    store = WaypointStore(str(folder / "waypoints.db"))
    store.create_map("этаж", db_path=MAP_DB)
    for point in map(bf.room_point, bf.ROOMS):
        store.save_waypoint(point.label, point.x, point.y, point.yaw, frame_id="map")
    return GoToMapItemTool(node, store, MapPoseSource(lambda: OnDemandTf(node)), MapLayerSource(node))


def free_the_wheel(node: Any) -> None:
    """Руль свободен. На роботе это говорят пульт и арбитр, в симе их нет, а замка не слышно - тул не поедет."""
    from rclpy.clock import Clock, ClockType
    from std_msgs.msg import Bool

    locks = [node.create_publisher(Bool, topic, 10) for topic in LOCKS]

    def tell() -> None:
        for lock in locks:
            lock.publish(Bool(data=False))

    node.create_timer(LOCK_PERIOD_S, tell, clock=Clock(clock_type=ClockType.STEADY_TIME))


@contextmanager
def at_work(node: Any) -> Iterator[None]:
    """Подписки и ответы узла тула - в своих потоках, как в ``mcp_server``."""
    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield
    finally:
        executor.shutdown()
        thread.join(timeout=5.0)


def run(stand: Stand, go: Callable[..., Any]) -> list[Trip]:
    """Все поездки подряд."""
    scene = furnished()
    lap = Lap("S5")
    stand.listen(lap.heard)
    camera = TruthCamera(scene.boxes, scene.classes, seed=SEED)
    ticks = filmed(stand.truths(), Shutter(lap, camera, stand.locate, stand.show))
    wait_ready(ticks, lap, None, stand.push)
    boxes = {box.name: box for box in scene.boxes}
    trips = []
    for errand in ERRANDS:
        trip = travel(ticks, errand, go, boxes[errand.item])
        trips.append(trip)
        numbers = {name: getattr(trip, name) for name in ("success", "gap_m", "off_deg", "clear_m", "took_s")}
        _say(errand.item, **numbers, answer=trip.answer)
    return trips


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Подъезд к предметам карты (сим)")
    parser.add_argument("--out", type=Path, required=True, help="куда записать поездки")
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.parameter import Parameter

    rclpy.init()
    bench = rclpy.create_node("sim_map_item_trips")
    robot = rclpy.create_node("sim_go_to_map_item", parameter_overrides=[Parameter("use_sim_time", value=True)])
    try:
        free_the_wheel(robot)
        with tempfile.TemporaryDirectory() as folder, at_work(robot):
            save_all(run(Stand(bench), the_tool(robot, Path(folder)).execute), args.out)
    finally:
        bench.destroy_node()
        robot.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

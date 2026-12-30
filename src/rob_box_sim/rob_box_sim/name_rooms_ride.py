"""Съёмка карты в симе, комнаты называют по дороге: настоящие ``save_waypoint`` и ``finish_mapping``, судит правда Gazebo.

Запускает его docker/sim/run_map_layer_bench.sh в контейнере ``lap``, пока rtabmap снимает карту::

    python3 -m rob_box_sim.name_rooms_ride --out /results/rooms.json

Рулит стенд, как оператор с пультом, и в каждом кабинете говорит, как он называется. Точка встаёт там, где робот себя в этот миг
считает; на обратной дороге петля замыкается, карта сдвигается, и ``finish_mapping`` переставляет точки вслед за ней. Правда
Gazebo знает, где робот стоял на самом деле.
"""

from __future__ import annotations

import argparse
import json
import math
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Iterator, Mapping, Sequence

from rob_box_sim import building_floor as bf
from rob_box_sim.geometry2d import Pose2D, wrap_angle
from rob_box_sim.map_item_trips import MAP_DB, at_work, tools_of_robot
from rob_box_sim.map_layer_bench import LINGER_S, Stand, Tick, drive, stand_still
from rob_box_sim.map_layer_scene import rooms_route
from rob_box_sim.ros_exit import shutdown_rclpy

#: Планка: насколько точка на готовой карте может быть мимо места, где комнату назвали, м и град.
OFF_M = 0.3
OFF_DEG = 5.0

Place = tuple[float, float, float]


@dataclass(frozen=True)
class Named:
    """Комната: где робот стоял, когда её назвали, где записал её тогда и где она на готовой карте."""

    label: str
    truth: Place
    said: Place
    kept: Place

    def off_m(self, place: Place) -> float:
        return math.dist(place[:2], self.truth[:2])

    def off_deg(self, place: Place) -> float:
        return math.degrees(abs(wrap_angle(place[2] - self.truth[2])))


@dataclass(frozen=True)
class Survey:
    """Съёмка: названные комнаты и что робот сказал в конце."""

    rooms: tuple[Named, ...]
    answer: str
    data: Mapping[str, Any]


def failures(survey: Survey) -> list[str]:
    """Чего съёмка не сделала; пусто - всё взято."""
    wrong = [] if survey.rooms else ["ни одной комнаты не названо"]
    for room in survey.rooms:
        if room.off_m(room.kept) > OFF_M or room.off_deg(room.kept) > OFF_DEG:
            wrong.append(f"{room.label}: на карте мимо на {room.off_m(room.kept):.2f} м и {room.off_deg(room.kept):.0f}°")
    return wrong


def report(survey: Survey) -> list[str]:
    lines = [f"«{survey.answer}»"]
    for room in survey.rooms:
        lines.append(f"{room.label}: мимо на {room.off_m(room.said):.2f} м, когда назвали, и на {room.off_m(room.kept):.2f} м на карте")
    return lines + [f"НЕ ВЗЯТО: {what}" for what in failures(survey)]


def label_of(leg: str) -> str | None:
    """Как называется кабинет, если отрезок кончается в нём."""
    room = next((room for room in bf.ROOMS if leg == f"{room.id}_in"), None)
    return room.label if room else None


def go(stand: Stand, save: Any, finish: Any, store: Any, room_ids: Sequence[str]) -> Survey:
    """Проехать съёмку, назвать каждый кабинет и дописать карту."""
    ticks: Iterator[Tick] = stand.truths()
    truths: dict[str, Pose2D] = {}
    said: dict[str, Place] = {}
    for leg in rooms_route(room_ids):
        drive(ticks, [leg], stand.push)
        label = label_of(leg.name)
        if label:
            stand_still(ticks, stand.push, 1.0)
            _, truths[label] = next(ticks)
            told = save.execute(label)
            if not told.success:
                raise SystemExit(f"[rooms] {label}: {told.error}")
            said[label] = (told.data["x"], told.data["y"], told.data["theta"])
    stand_still(ticks, stand.push, LINGER_S)
    done = finish.execute()
    if not done.success:
        raise SystemExit(f"[rooms] карта не дописана: {done.error}")
    kept = {point["name"]: (point["x"], point["y"], point["theta"]) for point in store.list_waypoints()}
    rooms = tuple(
        Named(label, (truth.x, truth.y, truth.yaw), said[label], kept[label.lower()]) for label, truth in truths.items()
    )
    return Survey(rooms, str(done.message), done.data or {})


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Съёмка карты с названиями комнат (сим)")
    parser.add_argument("--out", type=Path, required=True, help="куда записать съёмку")
    parser.add_argument("--rooms", nargs="*", default=(), help="только эти кабинеты; без них - все")
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.parameter import Parameter

    rclpy.init()
    bench = rclpy.create_node("sim_name_rooms_bench")
    robot = rclpy.create_node("sim_name_rooms", parameter_overrides=[Parameter("use_sim_time", value=True)])
    try:
        tools_of_robot()
        from rob_box_mcp_tools.map_pose import MapPoseSource, OnDemandTf
        from rob_box_mcp_tools.tools.mapping import FinishMappingTool, MapGraph
        from rob_box_mcp_tools.tools.navigation import SaveWaypointTool
        from rob_box_mcp_tools.waypoint_store import WaypointStore

        with tempfile.TemporaryDirectory() as folder, at_work(robot):
            store, graph = WaypointStore(str(Path(folder) / "waypoints.db")), MapGraph(robot)
            store.create_map("этаж", db_path=MAP_DB)
            save = SaveWaypointTool(robot, store, MapPoseSource(lambda: OnDemandTf(robot)), graph)
            survey = go(Stand(bench), save, FinishMappingTool(robot, store, map_graph=graph), store, args.rooms)
    finally:
        bench.destroy_node()
        robot.destroy_node()
        shutdown_rclpy(rclpy)
    args.out.write_text(json.dumps(asdict(survey), ensure_ascii=False, indent=1), encoding="utf-8")
    for line in report(survey):
        print(f"[rooms] {line}", flush=True)
    return 1 if failures(survey) else 0


if __name__ == "__main__":
    raise SystemExit(main())

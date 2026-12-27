"""Поездки к предметам карты (#4369, ADR-0169 §7.2, S5) без ROS: о чём просят, дорога и как робот встал."""

from __future__ import annotations

import itertools
import math
import threading
import time
from types import SimpleNamespace

import pytest
from rob_box_nav_common.map_layer_status import CONFIRMED
from rob_box_sim.geometry2d import Box, Pose2D
from rob_box_sim.map_item_trips import ERRANDS, SETTLE_S, Errand, Trip, gap_to, nose_off_deg, save_all, travel
from rob_box_sim.map_layer_bench import TICK_S
from rob_box_sim.map_layer_metrics import arrived, main
from rob_box_sim.map_layer_scene import furnished
from robot_tools import robot_tools

from rob_box_sim import building_floor as bf

with robot_tools():
    from rob_box_mcp_tools.core import map_items
    from rob_box_mcp_tools.map_pose import MapPose

SCENE = furnished()
BOXES = {box.name: box for box in SCENE.boxes if box.name in SCENE.classes}
ROOMS = {room.id: bf.room_point(room) for room in bf.ROOMS}
#: Перегородки между кабинетами - стенами слоя карты.
WALLS = [
    {"x1": box.cx, "y1": box.cy - box.sy / 2, "x2": box.cx, "y2": box.cy + box.sy / 2}
    for box in bf.floor_boxes()
    if box.name.startswith("partition_")
]
#: Стол метр на метр в трёх метрах впереди робота.
DESK = Box("desk", 3.0, 0.0, 1.0, 1.0, 0.8)
FRONT_M = 0.3064


def _room_of(item: str) -> bf.NamedPoint:
    return next(point for name, point in ROOMS.items() if item.startswith(f"{name}_"))


def _on_the_map(name: str, box: Box) -> dict:
    """Предмет слоя - только поля, по которым тул выбирает."""
    return {
        "item_id": name,
        "class_name": SCENE.classes[name],
        "state": CONFIRMED,
        "x": box.cx,
        "y": box.cy,
        "last_seen": 0.0,
    }


# ── О чём просят ─────────────────────────────────────────────────────────────


@pytest.mark.parametrize("number", range(len(ERRANDS)), ids=[errand.item for errand in ERRANDS])
def test_errand_is_about_its_item(number):
    """Слой нашёл всю мебель этажа; робот стоит там, куда привела прошлая просьба, - тул выберет тот самый предмет."""
    errand = ERRANDS[number]
    here = _room_of(ERRANDS[number - 1].item) if number else bf.EXTRA_POINTS[0]
    items = [_on_the_map(name, box) for name, box in BOXES.items()]
    place = map_items.Place("этаж", [{"name": point.label, "x": point.x, "y": point.y} for point in ROOMS.values()])
    chosen = map_items.choose(
        {"items": items, "walls": WALLS, "collecting": True, "why": ""},
        place,
        MapPose("ok", x=here.x, y=here.y, theta=here.yaw),
        0.0,
        errand.target,
        errand.near,
        errand.nearest,
    )
    assert chosen.item is not None, chosen.trouble
    assert chosen.item["item_id"] == errand.item


def test_errands_ask_for_different_items_of_the_floor():
    items = [errand.item for errand in ERRANDS]
    assert len(set(items)) == 5 and set(items) <= BOXES.keys()


# ── Как робот встал ──────────────────────────────────────────────────────────


@pytest.mark.parametrize(
    ("pose", "gap_m", "off_deg"),
    [
        (Pose2D(1.7, 0.0, 0.0), 0.8 - FRONT_M, 0.0),
        (Pose2D(1.7, 0.4, 0.0), 0.8 - FRONT_M, 0.0),  # нос смотрит в стол, хоть и не в середину
        (Pose2D(1.7, 0.0, math.pi / 2), 0.8 - 0.3025, 90.0 - math.degrees(math.atan2(0.5, 0.8))),
        (Pose2D(1.7, 0.0, math.pi), 0.8 - 0.3036, 180.0 - math.degrees(math.atan2(0.5, 0.8))),
    ],
    ids=["faces it", "faces its corner", "sideways", "from behind"],
)
def test_stop_is_judged_from_the_body_and_the_nose(pose, gap_m, off_deg):
    assert gap_to(pose, DESK) == pytest.approx(gap_m, abs=0.002)
    assert nose_off_deg(pose, DESK) == pytest.approx(off_deg, abs=0.1)


# ── Дорога ───────────────────────────────────────────────────────────────────


class Robot:
    """Тул и робот: пока тул ждёт, робот едет по ``poses``; доехал - тул отвечает."""

    def __init__(self, poses, answer):
        self.asked = None
        self._poses, self._answer = poses, answer
        self._arrived = threading.Event()

    def go(self, **asked):
        self.asked = asked
        assert self._arrived.wait(timeout=10.0)
        return self._answer

    def ticks(self):
        rest = itertools.chain(self._poses, itertools.repeat(self._poses[-1]))
        for number, pose in enumerate(rest):
            if number >= len(self._poses):
                self._arrived.set()
                time.sleep(0.001)  # ответ приходит в другом потоке
            yield number * TICK_S, pose


ANSWER = SimpleNamespace(
    success=True, message="Подъехал к предмету «стол»", error=None, data={"localization": "confident"}
)


def test_trip_records_the_answer_the_stop_and_the_tightest_place():
    """Робот идёт коридором на восток, у самой стены, и встаёт посреди него."""
    y_wall = bf.CORRIDOR_AXIS - bf.WALL_T / 2
    poses = [Pose2D(20.0 + 0.1 * step, y_wall - 0.4 if step == 5 else 0.0) for step in range(10)]
    robot = Robot(poses, ANSWER)
    box = Box("desk", poses[-1].x + FRONT_M + 0.4 + 0.5, 0.0, 1.0, 1.0, 0.8)
    trip = travel(robot.ticks(), Errand("desk", "стол", near="кафедра"), robot.go, box)
    assert robot.asked == {"target": "стол", "near": "кафедра", "nearest": False}
    assert (trip.success, trip.answer, trip.data) == (True, ANSWER.message, ANSWER.data)
    assert trip.stop == (poses[-1].x, 0.0, 0.0)
    assert (trip.gap_m, trip.off_deg) == pytest.approx((0.4, 0.0), abs=0.002)
    assert trip.clear_m == pytest.approx(0.4 - 0.3025, abs=0.002)
    assert trip.took_s >= len(poses) * TICK_S


def test_stop_is_taken_after_the_robot_settles():
    """Тул ответил, а робот ещё доворачивает: судим, как он встал в конце."""
    robot = Robot([Pose2D(20.0, 0.0)], ANSWER)
    turned = Pose2D(20.0, 0.0, 0.5)
    begun = []

    def ticks():
        for now, pose in robot.ticks():
            if robot._arrived.is_set():
                begun.append(now)
            yield now, turned if begun and now - begun[0] > SETTLE_S / 2 else pose

    assert travel(ticks(), ERRANDS[2], robot.go, DESK).stop == (20.0, 0.0, 0.5)


def test_refusal_is_a_trip_too():
    refused = SimpleNamespace(success=False, message="", error="no_room", data=None)
    robot = Robot([Pose2D(20.0, 0.0)], refused)
    trip = travel(robot.ticks(), ERRANDS[2], robot.go, BOXES[ERRANDS[2].item])
    assert (trip.success, trip.answer, trip.data) == (False, "no_room", {})


# ── Планки S5 ────────────────────────────────────────────────────────────────


def _trip(**changes):
    told = {"success": True, "answer": "Подъехал", "data": {"localization": "confident"}}
    place = {"stop": (0.0, 0.0, 0.0), "gap_m": 0.4, "off_deg": 5.0, "clear_m": 0.1, "took_s": 60.0}
    return Trip(**{"item": "desk", "said": "стол", **told, **place, **changes})


@pytest.mark.parametrize(
    ("changes", "ok"),
    [
        ({}, True),
        ({"gap_m": 0.1, "off_deg": 30.0}, True),
        ({"gap_m": 0.09}, False),
        ({"gap_m": 0.61}, False),
        ({"off_deg": 30.1}, False),
        ({"clear_m": 0.0}, False),
        ({"data": {"localization": "unchecked"}}, False),
        ({"data": {}}, False),
        ({"success": False, "answer": "Не нашёл, как проехать"}, False),
    ],
)
def test_every_bar_of_a_trip_holds_and_fails(changes, ok):
    [(scenario, row)] = arrived([_trip(**changes)])
    assert (scenario, row.what, row.ok) == ("S5", "стол", ok)
    assert ("не доехал («Не нашёл, как проехать»)" in row.got) == (not changes.get("success", True))


def test_saved_trips_give_the_table(tmp_path, capsys):
    trips = [_trip(), _trip(said="ближайший стул", gap_m=0.7)]
    save_all(trips, tmp_path / "trips.json")
    assert Trip.load_all(tmp_path / "trips.json") == trips
    assert main([str(tmp_path)]) == 1
    marks = [line.rstrip(" |")[-1] for line in capsys.readouterr().out.strip().splitlines()[2:]]
    assert marks == ["✓", "✗"]
    save_all(trips[:1], tmp_path / "trips.json")
    assert main([str(tmp_path)]) == 0

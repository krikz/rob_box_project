"""Обход дома в симе (``rob_box_sim.patrol_ride``) без ROS: что снято, как отвечает зрение и когда обход не засчитан."""

from __future__ import annotations

import json
import math
from types import SimpleNamespace

import pytest
from rob_box_sim.geometry2d import Pose2D
from rob_box_sim.patrol_ride import (
    ANSWER_S,
    FOUND,
    LOOKS,
    OPEN_WINDOW,
    PLACES,
    SHOT_S,
    Eyes,
    Look,
    Ride,
    Watch,
    failures,
    report,
    unseen_deg,
)
from robot_tools import robot_tools

from rob_box_sim import building_floor as bf

with robot_tools():
    from rob_box_mcp_tools.core import patrol

POINTS = {point.label: point for point in bf.named_points()}


def circle(place: str = "холл", skip: int = 0) -> list[Look]:
    """Круг взглядов обхода; ``skip`` последних не хватает."""
    return [Look(place, 0.0, 0.0, yaw) for yaw in patrol.headings(0.3)[: LOOKS - skip]]


def whole() -> Ride:
    """Обход, в котором всё взято."""
    looks = [look for place in PLACES for look in circle(place)]
    track = [(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (0.2, 0.0, 0.0)]
    said = f"{FOUND[:-1]}, свет выключен. Холл: окна закрыты."
    return Ride(success=True, said=said, looks=looks, photos=[FOUND], track=track, clear_m=0.25, took_s=498.0)


def test_places_are_points_of_the_floor_and_the_bench_counts_the_looks_of_the_tool():
    assert set(PLACES) <= POINTS.keys() and OPEN_WINDOW[0] in PLACES
    assert LOOKS == patrol.LOOKS and OPEN_WINDOW[1] < LOOKS


@pytest.mark.parametrize(
    ("looks", "unseen"),
    [
        (circle(), 0.0),
        (circle(skip=1), 120.0 - 69.7),
        ([Look("холл", 0.0, 0.0, 3.1)], 360.0 - 69.7),
        ([], 360.0),
        # Взгляды по разные стороны от ±180°: счёт идёт по кругу.
        ([Look("холл", 0.0, 0.0, math.radians(yaw)) for yaw in (-170, 170, 110, 50, -10, -70)], 100.0 - 69.7),
    ],
    ids=["whole circle", "one look is missing", "one look", "none", "across the seam"],
)
def test_unseen_sector(looks, unseen):
    assert unseen_deg(looks) == pytest.approx(unseen, abs=0.1)


def test_a_whole_patrol_is_taken():
    assert failures(whole()) == []
    assert report(whole())[0].startswith("498 с, теснее всего 0.25 м, до старта 0.20 м: Столовая: открыто окно")
    assert len(report(whole())) == 1 + len(PLACES)


@pytest.mark.parametrize(
    ("spoil", "why"),
    [
        ({"success": False}, "обход сорвался"),
        ({"looks": [look for look in whole().looks if look.place != "вахта"]}, "вахта: снимков 0 вместо 6"),
        ({"looks": [Look(look.place, 0.0, 0.0, 0.0) for look in whole().looks]}, "холл: не снято 290°"),
        ({"said": "Столовая, холл: окна закрыты."}, "открытое окно не названо"),
        ({"photos": []}, "открытое окно не названо"),
        ({"clear_m": 0.0}, "задел стену или мебель"),
        ({"track": [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]}, "до старта 1.00 м"),
        ({"track": []}, "до старта inf м"),
    ],
    ids=["failed", "a place is missing", "looks one way", "says nothing", "no photo", "touched", "not home", "never moved"],
)
def test_every_bar_holds(spoil, why):
    ride = whole()
    for name, value in spoil.items():
        setattr(ride, name, value)
    assert any(why in what for what in failures(ride))
    assert any(line.startswith("НЕ ВЗЯТО") and why in line for line in report(ride))


def test_eyes_answer_twice_and_remember_where_the_robot_stood():
    ride, said, slept = Ride(), [], []
    watch = Watch(ride)
    eyes = Eyes(watch, ride, lambda text: said.append(json.loads(text)), slept.append)
    place, number = OPEN_WINDOW
    for index in range(number + 1):
        watch.pose = Pose2D(6.0, -2.6, float(index))
        eyes.look({"request_id": f"room-{index}", "who": f"обход {place}"})
    assert ride.looks == [Look(place, 6.0, -2.6, float(index)) for index in range(number + 1)]
    assert slept == [SHOT_S, ANSWER_S] * (number + 1)
    assert [answer["request_id"] for answer in said[-2:]] == [f"room-{number}", f"room-{number}/answer"]
    assert said[-2] == {"request_id": f"room-{number}", "ok": True}
    assert [answer["answers"]["window"] for answer in said if "answers" in answer] == ["no"] * number + ["yes"]


def test_watch_keeps_the_way_and_the_tightest_place():
    ride = Ride()
    watch = Watch(ride)

    def truth(second: float, x: float) -> SimpleNamespace:
        stamp = SimpleNamespace(sec=int(second), nanosec=int(second % 1 * 1e9))
        orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
        pose = SimpleNamespace(position=SimpleNamespace(x=x, y=0.0), orientation=orientation)
        return SimpleNamespace(header=SimpleNamespace(stamp=stamp), pose=SimpleNamespace(pose=pose))

    for second, x in ((0.0, 0.0), (0.05, 0.5), (0.25, 20.0)):
        watch.on_truth(truth(second, x))
    assert watch.pose == Pose2D(20.0, 0.0, 0.0)
    assert [pose[0] for pose in ride.track] == [0.0, 20.0]  # чаще, чем раз в TRACK_S, путь не пишется
    assert ride.clear_m == pytest.approx(bf.CORRIDOR_AXIS - bf.WALL_T / 2 - 0.3025, abs=0.005)

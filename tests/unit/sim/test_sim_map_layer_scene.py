"""Что стоит на этаже ``building`` для слоя карты и как робот это объезжает (#4369, ADR-0169 §7.2)."""

from __future__ import annotations

import pytest
from rob_box_sim.building_survey import SPAWN, route_clearance
from rob_box_sim.geometry2d import Pose2D, signed_distance
from rob_box_sim.map_layer_metrics import SCENARIOS
from rob_box_sim.map_layer_scene import CHAIR, CHAIR_ROOMS, RIDES, SHIFTED, TAKEN_OUT, furnished, rooms_route

from rob_box_sim import building_floor as bf

DESK = "room_204_desk"


def _box(scene, name):
    return next(box for box in scene.boxes if box.name == name)


def test_chairs_stand_apart_and_out_of_the_way():
    scene = furnished()
    chairs = [box for box in scene.boxes if scene.classes.get(box.name) == CHAIR]
    assert {chair.name for chair in chairs} == {f"{room}_chair" for room in CHAIR_ROOMS}
    for chair in chairs:
        others = [box for box in scene.boxes if box is not chair]
        assert min(signed_distance(chair.corners(), box.corners()) for box in others) > 0.2, chair.name
    assert route_clearance(rooms_route(), chairs)[0] > 0.5


def test_item_is_taken_away_or_moved():
    scene = furnished()
    desk = _box(scene, DESK)
    assert {box.name for box in scene.boxes} - {box.name for box in scene.without(DESK).boxes} == {DESK}
    moved = _box(scene.moved(DESK, 1.0, -0.5), DESK)
    assert (moved.cx - desk.cx, moved.cy - desk.cy) == pytest.approx((1.0, -0.5))


def test_unknown_item_or_room_is_refused():
    with pytest.raises(ValueError, match="room_204_sofa"):
        furnished().without("room_204_sofa")
    with pytest.raises(ValueError, match="room_204_cabinet"):
        furnished().moved("room_204_cabinet", 1.0, 0.0)  # шкаф детектору незнаком: двигать его — ничего не проверить
    with pytest.raises(ValueError, match="room_999"):
        rooms_route(["room_999"])


def test_point_belongs_to_the_nearest_item_of_its_class():
    scene = furnished()
    desk = _box(scene, DESK)
    south = desk.cy - desk.sy / 2
    assert scene.owner("dining table", desk.cx, desk.cy) == (DESK, 0.0)
    assert scene.owner("dining table", desk.cx, south - 0.4) == (DESK, pytest.approx(0.4))
    assert scene.owner("dining table", desk.cx, south - 1.1) == (None, pytest.approx(1.1))
    assert scene.owner("sink", desk.cx, desk.cy)[0] is None


def test_route_visits_the_asked_rooms_from_west_to_east():
    legs = rooms_route(["room_210", "aud_101"])[1:-1]
    names = [f"{room}_{part}" for room in ("aud_101", "room_210") for part in ("axis", "in", "out")]
    assert [leg.name for leg in legs] == names
    assert [leg.slow for leg in legs] == [False, True, True] * 2  # через дверь — медленно
    assert len(rooms_route()) == 3 * len(bf.ROOMS) + 2


# ── Проезды ──────────────────────────────────────────────────────────────────


def test_every_scenario_has_its_ride():
    assert set(RIDES) == set(SCENARIOS)


@pytest.mark.parametrize("scenario", sorted(RIDES))
def test_robot_fits_between_the_furniture_on_every_ride(scenario):
    ride = RIDES[scenario]
    gap, leg = route_clearance(ride.legs, furnished().boxes, ride.carried_to or SPAWN)
    assert gap > 0.15, leg


def test_rearranged_furniture_is_in_the_rooms_robot_visits():
    changed = {name.rpartition("_")[0] for name in (*TAKEN_OUT, *SHIFTED)}
    visited = {leg.name.removesuffix("_in") for leg in RIDES["S3"].legs if leg.name.endswith("_in")}
    assert changed < visited  # и кабинеты без перемен: там слой ничего менять не должен


def test_carried_robot_drives_out_of_the_room_it_is_really_in():
    ride = RIDES["S4"]
    room = next(room for room in bf.ROOMS if room.id == "room_206")
    assert ride.carried_to == Pose2D(*(getattr(bf.room_point(room), axis) for axis in ("x", "y", "yaw")))
    assert (ride.legs[0].x, ride.legs[0].y) == (ride.carried_to.x, 0.0)

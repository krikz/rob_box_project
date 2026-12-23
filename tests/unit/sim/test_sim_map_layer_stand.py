"""Сценарии слоя карты (#4369, ADR-0169 §7.2) без Gazebo: слой настоящий, детектор — по правде этажа."""

from __future__ import annotations

import pytest
from map_layer_offline import OfflineStand
from rob_box_sim.geometry2d import Pose2D
from rob_box_sim.map_layer_metrics import SCENARIOS, evaluate
from rob_box_sim.map_layer_scene import rooms_route

from rob_box_sim import building_floor as bf

#: Три соседних кабинета и коридор между ними. До первой двери 5 м: слой после запуска 10 с ждёт, что привязка верна.
START = Pose2D(32.0, 0.0)
ROUTE = rooms_route(("room_203", "room_204", "room_210"))[1:-1]


def _in_room(room_id: str) -> Pose2D:
    point = next(bf.room_point(room) for room in bf.ROOMS if room.id == room_id)
    return Pose2D(point.x, point.y, point.yaw)


@pytest.fixture(scope="module")
def laps(tmp_path_factory):
    stand = OfflineStand(tmp_path_factory.mktemp("layer"), START)
    laps = [stand.lap("S1", ROUTE)]
    stand.restart()
    laps.append(stand.lap("S2", ROUTE))
    laps.append(stand.lap("S4", ROUTE, kidnap=_in_room("room_206")))
    stand.restart()
    without, moved = ["room_203_chair", "room_210_desk"], {"room_204_desk": [1.0, 1.5]}
    laps += [stand.lap("S3", ROUTE, without=without, moved=moved) for _ in range(3)]
    return laps


def test_layer_passes_every_scenario(laps):
    rows = evaluate(laps)
    assert {scenario for scenario, _ in rows} == set(SCENARIOS)
    assert not [f"{scenario} {row.what}: {row.got}, планка {row.bar}" for scenario, row in rows if not row.ok]


def test_unnoticed_kidnap_fails_the_scenario(tmp_path):
    """rtabmap не заметил, что робота перенесли: слой пишет предметы в чужой кабинет, и S4 это видит."""
    stand = OfflineStand(tmp_path, START)
    laps = [stand.lap("S1", ROUTE), stand.lap("S4", ROUTE, kidnap=_in_room("room_206"), still_linked=True)]
    failed = {row.what for scenario, row in evaluate(laps) if scenario == "S4" and not row.ok}
    assert "вкладов и промахов по ним" in failed

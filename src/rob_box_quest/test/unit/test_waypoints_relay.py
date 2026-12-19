"""Точки навигации для карты мостика: разбор темы и решение, когда слать событие (issue #5698)."""

from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from rob_box_quest.core import waypoints
from rob_box_quest.core.waypoints import WaypointsRelay, parse_waypoints


def _message(**overrides) -> str:
    payload = {
        "version": 1,
        "map": "этаж полный",
        "frame_id": "map",
        "stamp": 1797170000.0,
        "waypoints": [
            {"name": "холл", "x": 0.7512, "y": 0.2849, "yaw": 2.6181},
            {"name": "аудитория 101", "x": 13.98, "y": 0.08, "yaw": -0.01},
        ],
    }
    payload.update(overrides)
    return json.dumps(payload, ensure_ascii=False)


def test_good_message_becomes_points_in_map_frame() -> None:
    snapshot, note = parse_waypoints(_message())
    assert note is None
    assert snapshot == {
        "map": "этаж полный",
        "points": [
            {"name": "холл", "x": 0.751, "y": 0.285, "yaw": 2.618},
            {"name": "аудитория 101", "x": 13.98, "y": 0.08, "yaw": -0.01},
        ],
    }


def test_no_active_map_is_an_empty_list_not_an_error() -> None:
    snapshot, note = parse_waypoints(_message(map="", waypoints=[]))
    assert snapshot == {"map": "", "points": []}
    assert note is None


@pytest.mark.parametrize(
    "text,reason",
    [
        ("", "не JSON"),
        ("не json", "не JSON"),
        ("[1, 2]", "не объект"),
        (_message(version=2), "версия 2"),
        (_message(frame_id="odom"), "кадр 'odom'"),
        (_message(waypoints="холл"), "waypoints"),
        (_message(map=None), "map"),
    ],
)
def test_unusable_message_is_refused_with_a_reason(text: str, reason: str) -> None:
    snapshot, note = parse_waypoints(text)
    assert snapshot is None
    assert reason in note


def test_broken_point_is_skipped_and_the_rest_stay() -> None:
    points = [
        {"name": "холл", "x": 1.0, "y": 2.0, "yaw": 0.5},
        {"name": "", "x": 1.0, "y": 2.0},
        {"name": "без координат"},
        {"name": "бесконечность", "x": float("inf"), "y": 0.0},
        {"name": "правда вместо числа", "x": True, "y": 0.0},
        "не точка",
        {"name": "  вход   главный ", "x": 3, "y": 4},
    ]
    snapshot, note = parse_waypoints(_message(waypoints=points))
    assert snapshot["points"] == [
        {"name": "холл", "x": 1.0, "y": 2.0, "yaw": 0.5},
        {"name": "вход главный", "x": 3.0, "y": 4.0, "yaw": 0.0},
    ]
    assert "пропущено точек без имени или координат: 5" in note


def test_long_name_and_long_list_are_cut() -> None:
    many = [{"name": f"точка {index}", "x": index, "y": 0} for index in range(waypoints.MAX_POINTS + 5)]
    many[0]["name"] = "о" * 80
    snapshot, note = parse_waypoints(_message(waypoints=many))
    assert len(snapshot["points"]) == waypoints.MAX_POINTS
    assert len(snapshot["points"][0]["name"]) == waypoints.MAX_NAME_CHARS
    assert snapshot["points"][0]["name"].endswith("…")
    assert f"показаны первые {waypoints.MAX_POINTS}" in note


class _Harness:
    def __init__(self) -> None:
        self.clock = 100.0
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.relay = WaypointsRelay(self.sent.append, self.warnings.append, now=lambda: self.clock)

    def publish(self, text: str) -> None:
        self.relay.on_message(SimpleNamespace(data=text))

    def tick(self, seconds: float = 1.0) -> None:
        self.clock += seconds
        event = self.relay.poll(ts_ms=int(self.clock * 1000))
        if event is not None:
            self.sent.append(event)


def test_nothing_is_sent_until_the_topic_arrives() -> None:
    harness = _Harness()
    for _ in range(30):
        harness.tick()
    assert harness.sent == []


def test_points_go_out_once_and_then_as_a_heartbeat() -> None:
    harness = _Harness()
    harness.publish(_message())
    harness.tick()
    assert [event["type"] for event in harness.sent] == ["nav_waypoints"]
    assert harness.sent[0]["map"] == "этаж полный"
    assert [point["name"] for point in harness.sent[0]["points"]] == ["холл", "аудитория 101"]
    assert harness.sent[0]["ts_ms"] == 101000

    # Тема повторяется раз в 5 с без изменений: событие — не чаще раза в HEARTBEAT_S.
    for step in range(1, 11):
        if step % 5 == 0:
            harness.publish(_message())
        harness.tick()
    assert len(harness.sent) == 3


def test_changed_list_goes_out_at_the_next_tick() -> None:
    harness = _Harness()
    harness.publish(_message())
    harness.tick()
    harness.publish(_message(waypoints=[{"name": "столовая", "x": 5, "y": 6, "yaw": 0}]))
    harness.tick()
    assert len(harness.sent) == 2
    assert [point["name"] for point in harness.sent[1]["points"]] == ["столовая"]


def test_bad_message_keeps_the_previous_points_and_warns_once() -> None:
    harness = _Harness()
    harness.publish(_message())
    harness.tick()
    for _ in range(3):
        harness.publish("не json")
    harness.tick(waypoints.HEARTBEAT_S)
    assert [point["name"] for point in harness.sent[-1]["points"]] == ["холл", "аудитория 101"]
    assert len([warning for warning in harness.warnings if "не JSON" in warning]) == 1


def test_silent_topic_clears_the_marks() -> None:
    harness = _Harness()
    harness.publish(_message())
    harness.tick()
    harness.tick(waypoints.STALE_AFTER_S + 1.0)
    assert harness.sent[-1]["points"] == []
    assert harness.sent[-1]["map"] == ""
    assert any("молчит" in warning for warning in harness.warnings)
    # Тема вернулась — точки возвращаются.
    harness.publish(_message())
    harness.tick()
    assert [point["name"] for point in harness.sent[-1]["points"]] == ["холл", "аудитория 101"]


def test_broadcast_failure_does_not_escape_the_timer() -> None:
    warnings: list[str] = []

    def broken(_event: dict) -> None:
        raise RuntimeError("сокет закрыт")

    relay = WaypointsRelay(broken, warnings.append)
    relay.on_message(SimpleNamespace(data=_message()))
    relay.on_timer()
    assert any("не разослан" in warning for warning in warnings)

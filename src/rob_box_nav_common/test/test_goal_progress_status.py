"""Формат защёлки сторожа продвижения к цели (#6753): издатель — followpath_watchdog, читатель — тул навигации."""

import json

from rob_box_nav_common import goal_progress_status as status


def test_payload_round_trips():
    text = status.payload("ab12", 20.64, 10.8, 30.04, "нет продвижения к цели 30 с", 1797900000.1234)
    data = status.parse(text)
    assert data["state"] == status.STATE_STALLED and data["goal_id"] == "ab12"
    assert (data["remaining_m"], data["best_m"], data["stalled_s"]) == (20.64, 10.8, 30.0)
    assert data["t"] == 1797900000.123
    assert data["note"] == "нет продвижения к цели 30 с"


def test_parse_rejects_foreign_messages():
    assert status.parse("не json") is None
    assert status.parse(None) is None
    assert status.parse(json.dumps({"v": 2, "state": "stalled"})) is None
    assert status.parse(json.dumps({"v": 1, "state": "alive"})) is None
    assert status.parse(json.dumps([1, 2])) is None

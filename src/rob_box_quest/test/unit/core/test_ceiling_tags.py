"""Метки потолка: раскладка и видимые → событие ceiling_tags (issue #5888)."""

from __future__ import annotations

import json
from types import SimpleNamespace

from rob_box_quest.core import ceiling_tags as ct

LAYOUT = {
    "version": 1,
    "frame": "map",
    "source": "sim",
    "family": "36h11",
    "size": 0.119,
    "tags": {"107": {"x": 6.0, "y": 0.5, "z": 2.9, "yaw": 0.0}, "100": {"x": 0.0, "y": 0.5, "z": 2.9, "yaw": 1.5708}},
}


def _msg(payload) -> SimpleNamespace:
    return SimpleNamespace(data=json.dumps(payload) if not isinstance(payload, str) else payload)


def test_layout_is_parsed_sorted_and_trimmed() -> None:
    layout, note = ct.parse_layout(json.dumps(LAYOUT))
    assert note is None
    assert layout == {
        "size": 0.119,
        "source": "sim",
        "tags": [{"id": 100, "x": 0.0, "y": 0.5, "yaw": 1.571}, {"id": 107, "x": 6.0, "y": 0.5, "yaw": 0.0}],
    }


def test_layout_rejects_wrong_frame_version_and_skips_bad_tags() -> None:
    assert ct.parse_layout(json.dumps({**LAYOUT, "frame": "world"}))[0] is None
    assert ct.parse_layout(json.dumps({**LAYOUT, "version": 2}))[0] is None
    assert ct.parse_layout("не json") == (None, "раскладка: не JSON")
    layout, note = ct.parse_layout(json.dumps({**LAYOUT, "tags": {"100": {"x": 1, "y": 2}, "x1": {"x": 1, "y": 2}}}))
    assert [tag["id"] for tag in layout["tags"]] == [100]
    assert "пропущено" in note


def test_seen_ids() -> None:
    assert ct.parse_seen(json.dumps({"t": 1.0, "ids": [107, 100, 100, "101", True, -3]})) == ([100, 101, 107], None)
    assert ct.parse_seen(json.dumps({"t": 1.0}))[0] is None


class _Box:
    def __init__(self) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.clock = 100.0
        self.relay = ct.CeilingTagsRelay(self.sent.append, self.warnings.append, now=lambda: self.clock)


def test_no_source_no_event() -> None:
    box = _Box()
    box.relay.on_timer()
    assert box.sent == []


def test_layout_then_seen_then_heartbeat_and_staleness() -> None:
    box = _Box()
    box.relay.on_layout(_msg(LAYOUT))
    assert len(box.sent) == 1
    assert [tag["id"] for tag in box.sent[0]["tags"]] == [100, 107]
    assert box.sent[0]["seen"] == []
    box.clock += 1.0
    box.relay.on_seen(_msg({"t": 1.0, "ids": [107]}))
    assert box.sent[-1]["seen"] == [107]
    # Тот же набор и раскладка — без нового события, пока не пора повторить.
    box.clock += 1.0
    box.relay.on_layout(_msg(LAYOUT))
    box.relay.on_seen(_msg({"t": 2.0, "ids": [107]}))
    assert len(box.sent) == 2
    # Видимые замолчали дольше 4 с — видимых нет.
    box.clock += ct.SEEN_STALE_S + 0.1
    box.relay.on_timer()
    assert box.sent[-1]["seen"] == []
    # Повтор раз в 5 с.
    count = len(box.sent)
    box.clock += ct.HEARTBEAT_S + 0.1
    box.relay.on_layout(_msg(LAYOUT))
    assert len(box.sent) == count + 1
    # Раскладка замолчала дольше 20 с — меток нет.
    box.clock += ct.LAYOUT_STALE_S + 1
    box.relay.on_timer()
    assert box.sent[-1]["tags"] == []
    assert any("молчит" in warning for warning in box.warnings)


def test_seen_changes_are_limited_to_five_per_second() -> None:
    box = _Box()
    box.relay.on_layout(_msg(LAYOUT))
    box.clock += 0.3
    box.relay.on_seen(_msg({"t": 1.0, "ids": [100]}))
    box.clock += 0.05
    box.relay.on_seen(_msg({"t": 1.05, "ids": [107]}))
    assert box.sent[-1]["seen"] == [100]
    box.clock += 0.3
    box.relay.on_timer()
    assert box.sent[-1]["seen"] == [107]


def test_bad_messages_warn_once_and_keep_previous() -> None:
    box = _Box()
    box.relay.on_layout(_msg(LAYOUT))
    for _ in range(3):
        box.relay.on_layout(_msg("мусор"))
    assert len(box.warnings) == 1
    assert len(box.sent) == 1
    assert box.sent[0]["tags"]

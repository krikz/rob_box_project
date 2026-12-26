"""Мебель и стены карты на плане этажа: тема слоя карты → событие ``map_items`` (#5473, ADR-0169)."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_nav_common import map_layer_status
from rob_box_quest.core import map_items
from rob_box_quest.core.map_items import MapItemsRelay, parse_layer

WALL = {"x1": 0.0, "y1": 0.5, "x2": 4.25, "y2": 0.5}


def _item(class_name="couch", x=1.2344, y=-2.0, nickname="", state=map_layer_status.CONFIRMED, **overrides) -> dict:
    """Запись Предмета, какой её шлёт слой: ``asdict(MapItem)``."""
    return {
        "item_id": "a1b2",
        "class_name": class_name,
        "state": state,
        "x": x,
        "y": y,
        "extent_m": 1.6,
        "hits": 12,
        "first_seen": 1797957000.0,
        "last_seen": 1797957100.0,
        "seen_from": [{"x": 0.0, "y": 0.0, "yaw": 0.0}],
        "misses": 0,
        "last_missed": None,
        "portrait": {"features": ["рыжая обивка"], "nickname": nickname, "nickname_source": "robot"},
        **overrides,
    }


def _message(items=(), walls=()) -> str:
    return map_layer_status.payload(1797957123.5, "place-a", True, "", items, walls=walls)


def test_layer_becomes_what_the_plan_draws() -> None:
    items = [
        _item(nickname="Барсик"),
        _item("chair", x=3.0, y=4.0, state=map_layer_status.STALE, extent_m=0.5),
        _item("tv", state=map_layer_status.GONE),
    ]
    assert parse_layer(_message(items, [WALL])) == (
        {
            "items": [
                {"name": "диван Барсик", "x": 1.234, "y": -2.0, "width": 1.6, "stale": False},
                {"name": "стул", "x": 3.0, "y": 4.0, "width": 0.5, "stale": True},
            ],
            "walls": [[0.0, 0.5, 4.25, 0.5]],
        },
        None,
    )


@pytest.mark.parametrize("text", [None, "", "не json", "[]", '{"v": 2, "items": []}', '{"v": 1, "items": "диван"}'])
def test_foreign_message_is_refused_as_a_whole(text) -> None:
    assert parse_layer(text) == (None, "сообщение чужого формата")


def test_layer_without_portraits_and_walls_is_still_drawn() -> None:
    """Слой до кличек и стен этих полей не слал."""
    snapshot, note = parse_layer('{"v": 1, "items": [{"class_name": "couch", "x": 1, "y": 2}]}')
    assert snapshot == {"items": [{"name": "диван", "x": 1.0, "y": 2.0, "width": 0.0, "stale": False}], "walls": []}
    assert note is None


def test_broken_record_is_skipped_and_the_rest_stay() -> None:
    items = [_item(x=float("inf")), _item(y=None), _item(x=True), _item(class_name=""), "не предмет", _item("bed")]
    walls = [{"x1": 0.0, "y1": 0.0, "x2": 1.0}, "не стена", WALL]
    snapshot, note = parse_layer(_message(items, walls))
    assert [item["name"] for item in snapshot["items"]] == ["кровать"]
    assert snapshot["walls"] == [[0.0, 0.5, 4.25, 0.5]]
    assert note == "предметы — пропущено негодных записей: 5; стены — пропущено негодных записей: 2"


def test_long_name_and_long_lists_are_cut() -> None:
    items = [_item(nickname="о" * 80)] * (map_items.MAX_ITEMS + 3)
    snapshot, note = parse_layer(_message(items, [WALL] * (map_items.MAX_WALLS + 1)))
    assert len(snapshot["items"]) == map_items.MAX_ITEMS
    assert len(snapshot["walls"]) == map_items.MAX_WALLS
    name = snapshot["items"][0]["name"]
    assert len(name) == map_items.MAX_NAME_CHARS and name.endswith("…")
    assert f"показаны первые {map_items.MAX_ITEMS}" in note and f"показаны первые {map_items.MAX_WALLS}" in note


def test_signs_the_robot_read_stand_on_the_plan_by_their_own_words() -> None:
    """Прочитанная табличка (#7302) — предмет с её текстом в кавычках; битая запись остальных не прячет."""
    sign = {"text": "Склад № 3", "x": 4.0, "y": -1.5, "width_m": 0.4, "facing": 3.14, "place": "дверь"}
    signs = [sign, {**sign, "text": "о" * 80}, {**sign, "x": None}, {**sign, "text": " "}]
    message = map_layer_status.payload(1797957123.5, "place-a", True, "", [_item()], signs=signs)
    snapshot, note = parse_layer(message)
    couch, store, long_one = snapshot["items"]
    assert couch["name"] == "диван"
    assert store == {"name": "«Склад № 3»", "x": 4.0, "y": -1.5, "width": 0.4, "stale": False}
    assert len(long_one["name"]) == map_items.MAX_NAME_CHARS and long_one["name"].endswith("…»")
    assert note == "надписи — пропущено негодных записей: 2"


class _Harness:
    def __init__(self) -> None:
        self.clock = 100.0
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.relay = MapItemsRelay(self.sent.append, self.warnings.append, now=lambda: self.clock)

    def publish(self, text: str) -> None:
        self.relay.on_message(SimpleNamespace(data=text))

    def tick(self, seconds: float = 1.0) -> None:
        self.clock += seconds
        self.relay.on_timer()

    def shown(self) -> list[str]:
        return [item["name"] for item in self.sent[-1]["items"]]


def test_no_layer_no_event() -> None:
    harness = _Harness()
    for _ in range(30):
        harness.tick()
    assert harness.sent == []


def test_event_goes_out_on_change_and_repeats_for_latecomers() -> None:
    harness = _Harness()
    harness.publish(_message([_item()], [WALL]))
    harness.tick()
    assert harness.sent[0]["type"] == "map_items"
    assert harness.sent[0]["walls"] == [[0.0, 0.5, 4.25, 0.5]]
    for _ in range(int(map_items.HEARTBEAT_S) - 1):
        harness.tick()
    assert len(harness.sent) == 1
    harness.tick()
    assert len(harness.sent) == 2
    harness.publish(_message([_item(), _item("bed", x=5.0)], [WALL]))
    harness.tick()
    assert len(harness.sent) == 3
    assert harness.shown() == ["диван", "кровать"]


def test_silent_layer_keeps_the_furniture_and_another_map_replaces_it() -> None:
    harness = _Harness()
    harness.publish(_message([_item()], [WALL]))
    harness.tick(3600.0)
    assert harness.shown() == ["диван"]
    harness.publish(_message())
    harness.tick()
    assert (harness.sent[-1]["items"], harness.sent[-1]["walls"]) == ([], [])


def test_bad_message_keeps_the_previous_furniture_and_warns_once() -> None:
    harness = _Harness()
    harness.publish(_message([_item()]))
    for _ in range(3):
        harness.publish("не json")
    harness.tick()
    assert harness.shown() == ["диван"]
    assert len(harness.warnings) == 1 and map_layer_status.TOPIC in harness.warnings[0]


def test_broadcast_failure_does_not_escape_the_timer() -> None:
    def broken(_event: dict) -> None:
        raise RuntimeError("сокет закрыт")

    warnings: list[str] = []
    relay = MapItemsRelay(broken, warnings.append)
    relay.on_message(SimpleNamespace(data=_message([_item()])))
    relay.on_timer()
    assert any("не разослан" in warning for warning in warnings)

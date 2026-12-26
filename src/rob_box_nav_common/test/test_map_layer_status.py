"""Слой карты на шине (#4369): формат, который пишет нода ``map_layer`` и читает тул ``map_items``."""

import json

import pytest

from rob_box_nav_common import map_layer_status as status

CHAIR = {"item_id": "a1", "class_name": "chair", "state": status.CONFIRMED, "x": 1.2, "y": 0.4}
WALL = {"x1": -2.0, "y1": 2.05, "x2": 2.0, "y2": 2.05}


def test_message_carries_the_map_the_reason_and_the_items():
    data = json.loads(status.payload(1797957123.5, "place-a", False, "режим rtabmap — mapping", [CHAIR]))
    assert data == {
        "v": 1,
        "t": 1797957123.5,
        "map": "place-a",
        "collecting": False,
        "why": "режим rtabmap — mapping",
        "items": [CHAIR],
        "wanted": [],
        "signs": [],
        "walls": [],
    }


def test_payload_survives_its_own_parse():
    items, walls = (item for item in [CHAIR]), (wall for wall in [WALL])
    data = status.parse(status.payload(5.0, "place-a", True, "", items, ["a1"], walls))
    assert data["collecting"] is True and data["items"] == [CHAIR]
    assert (data["wanted"], data["walls"]) == (["a1"], [WALL])


def test_reason_stays_readable_in_topic_echo():
    assert "режим" in status.payload(5.0, "", False, "режим rtabmap — mapping", [])


@pytest.mark.parametrize(
    "text",
    [
        None,
        "",
        "не json",
        "[1, 2]",
        json.dumps({"v": 2, "items": []}),
        json.dumps({"v": 1}),
        json.dumps({"v": 1, "items": {"a1": CHAIR}}),
    ],
)
def test_foreign_or_broken_messages_are_ignored(text):
    assert status.parse(text) is None


def test_names_are_the_ones_in_the_docs():
    assert (status.TOPIC, status.RENAME_SERVICE, status.PHOTO_SERVICE) == (
        "/map_layer/items",
        "/map_layer/rename",
        "/map_layer/photo",
    )

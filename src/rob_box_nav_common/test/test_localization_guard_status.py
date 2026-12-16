"""Состояние сторожа локализации на шине (#5379): формат, который читают тул навигации и консоль площадки."""

import json

import pytest

from rob_box_nav_common import localization_guard_status as status


def test_lost_state_carries_the_reason_and_both_times():
    data = json.loads(status.payload(True, status.REASON_ODOM, 1797370000.12345, 1797369999.5))
    assert data == {"v": 1, "t": 1797370000.123, "state": "lost", "reason": "odom", "since": 1797369999.5}


def test_alive_state_has_no_reason():
    data = json.loads(status.payload(False, status.REASON_ODOM, 10.0, 9.0))
    assert data["state"] == "alive" and data["reason"] == ""


def test_payload_survives_its_own_parse():
    text = status.payload(True, status.REASON_LOCALIZATION_POSE, 5.0, 4.0)
    assert status.parse(text)["reason"] == "localization_pose"


@pytest.mark.parametrize(
    "text",
    [
        None,
        "",
        "не json",
        "[1, 2]",
        json.dumps({"v": 2, "state": "lost"}),
        json.dumps({"v": 1, "state": "maybe"}),
        json.dumps({"v": 1}),
    ],
)
def test_foreign_or_broken_messages_are_ignored(text):
    assert status.parse(text) is None


def test_topic_is_under_navigation():
    assert status.TOPIC == "/navigation/localization_guard"

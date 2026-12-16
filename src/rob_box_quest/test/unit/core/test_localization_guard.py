"""«НЕТ КАРТЫ» на мостике: состояние сторожа локализации /navigation/localization_guard (issue #5379)."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_quest.core import localization_guard as lg

# Издатель на роботе (rob_box_nav_common, PR #5934): грузится файлом, без пакета — модуль чистый.
_ROBOT_GUARD = (
    Path(__file__).resolve().parents[5] / "src/rob_box_nav_common/rob_box_nav_common/localization_guard_status.py"
)

T = 1797380000.0


def _msg(**fields) -> SimpleNamespace:
    payload = {"v": 1, "t": T, "state": "lost", "reason": "odom", "since": T - 12}
    payload.update(fields)
    return SimpleNamespace(data=json.dumps(payload))


def test_lost_and_alive_are_parsed() -> None:
    guard, note = lg.parse_guard(_msg().data)
    assert note is None
    assert guard == {"state": "lost", "reason": "odom", "since": T - 12}
    alive, note = lg.parse_guard(_msg(state="alive", reason="").data)
    assert note is None
    assert alive["reason"] == ""


def test_odd_reason_of_lost_guard_does_not_hide_the_alarm() -> None:
    guard, _ = lg.parse_guard(_msg(reason="rm -rf /").data)
    assert guard["state"] == "lost"
    assert guard["reason"] == "unknown"
    guard, _ = lg.parse_guard(_msg(reason="new_reason").data)
    assert guard["reason"] == "new_reason"


@pytest.mark.parametrize(
    "text",
    ["мусор", "[1]", _msg(v=2).data, _msg(state="maybe").data, _msg(since="вчера").data],
)
def test_bad_messages_have_a_note(text: str) -> None:
    guard, note = lg.parse_guard(text)
    assert guard is None
    assert note


class _Box:
    def __init__(self) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.clock = T
        self.relay = lg.LocalizationGuardRelay(self.sent.append, self.warnings.append, now=lambda: self.clock)


def test_relay_sends_state_at_once_and_repeats_it_for_late_joiners() -> None:
    box = _Box()
    box.relay.on_timer()
    assert box.sent == []  # сторож ничего не прислал — про карту молчим
    box.relay.on_message(_msg())
    assert box.sent[-1] == {
        "type": "localization_guard",
        "state": "lost",
        "reason": "odom",
        "age_s": 12.0,
        "ts_ms": int(T * 1000),
    }
    box.clock += 1.0
    box.relay.on_timer()
    assert len(box.sent) == 1  # то же состояние — до повтора тихо
    box.clock += lg.HEARTBEAT_S
    box.relay.on_timer()
    assert len(box.sent) == 2
    assert box.sent[-1]["age_s"] == 18.0
    box.relay.on_message(_msg(state="alive", reason="", since=box.clock))
    assert box.sent[-1]["state"] == "alive"
    assert box.sent[-1]["age_s"] == 0.0


def test_bad_message_is_noted_once_and_keeps_the_last_state() -> None:
    box = _Box()
    box.relay.on_message(_msg())
    for _ in range(3):
        box.relay.on_message(SimpleNamespace(data="мусор"))
    assert len(box.warnings) == 1
    assert "#5379" in box.warnings[0]
    box.clock += lg.HEARTBEAT_S
    box.relay.on_timer()
    assert box.sent[-1]["state"] == "lost"


def test_broadcast_failure_does_not_raise() -> None:
    warnings: list[str] = []

    def broken(_event: dict) -> None:
        raise RuntimeError("ws closed")

    relay = lg.LocalizationGuardRelay(broken, warnings.append, now=lambda: T)
    relay.on_message(_msg())
    assert any("не разослано" in warning for warning in warnings)


@pytest.mark.skipif(not _ROBOT_GUARD.exists(), reason="нет исходника сторожа")
def test_contract_with_robot_guard() -> None:
    """Всё, что публикует сторож (rob_box_nav_common.localization_guard_status), консоль принимает без замечаний."""
    spec = importlib.util.spec_from_file_location("robot_localization_guard", _ROBOT_GUARD)
    robot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(robot)
    assert robot.TOPIC == lg.TOPIC
    for reason in (robot.REASON_START, robot.REASON_ODOM, robot.REASON_LOCALIZATION_POSE):
        assert reason in lg.REASONS
        guard, note = lg.parse_guard(robot.payload(True, reason, T, T - 3))
        assert note is None
        assert guard == {"state": "lost", "reason": reason, "since": T - 3}
    guard, note = lg.parse_guard(robot.payload(False, "odom", T, T))
    assert note is None
    assert guard == {"state": "alive", "reason": "", "since": T}

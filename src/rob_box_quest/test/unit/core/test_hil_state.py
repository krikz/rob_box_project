"""«Замок HIL»: тема /hil/state со стенда → событие hil_state для мостика (ADR-0178 §4, Э2)."""

from __future__ import annotations

import json
from types import SimpleNamespace

from rob_box_quest.core import hil_state as hs

ON = {"v": 1, "on": True, "world": "building_recess", "since": 1797550000.04, "rtf": 0.914}


def _msg(payload) -> SimpleNamespace:
    return SimpleNamespace(data=payload if isinstance(payload, str) else json.dumps(payload))


def test_parse_on_off_and_garbage() -> None:
    assert hs.parse_hil_state(json.dumps(ON)) == (
        {"on": True, "world": "building_recess", "since": 1797550000.0, "rtf": 0.91},
        None,
    )
    state, note = hs.parse_hil_state(json.dumps({"v": 1, "on": False}))
    assert note is None and state == {"on": False, "world": None, "since": None, "rtf": None}
    # Мир — только короткое имя; rtf и since — только числа в разумных пределах.
    state, _ = hs.parse_hil_state(json.dumps({**ON, "world": "../../etc", "rtf": float("inf"), "since": -1}))
    assert state == {"on": True, "world": None, "since": None, "rtf": None}
    assert hs.parse_hil_state("мусор")[0] is None
    assert hs.parse_hil_state(json.dumps({"v": 2, "on": True}))[0] is None
    assert hs.parse_hil_state(json.dumps({"v": 1, "on": "да"}))[0] is None


class _Box:
    def __init__(self) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.clock = 100.0
        self.relay = hs.HilStateRelay(self.sent.append, self.warnings.append, now=lambda: self.clock)


def test_on_every_message_then_off_when_silent() -> None:
    box = _Box()
    box.relay.on_timer()
    assert box.sent == []  # стенда не было — событий нет
    box.relay.on_message(_msg(ON))
    box.clock += 2.0
    box.relay.on_message(_msg(ON))
    assert [event["on"] for event in box.sent] == [True, True]
    assert box.sent[0]["type"] == "hil_state" and box.sent[0]["world"] == "building_recess"
    box.clock += hs.HIL_STALE_S - 0.5
    box.relay.on_timer()
    assert len(box.sent) == 2
    box.clock += 1.0
    box.relay.on_timer()
    assert box.sent[-1] == {"type": "hil_state", "on": False, "world": None, "since": None, "rtf": None,
                            "ts_ms": int(box.clock * 1000)}
    box.relay.on_timer()
    assert len(box.sent) == 3  # «выключен» — один раз


def test_explicit_off_and_notes_once() -> None:
    box = _Box()
    box.relay.on_message(_msg({"v": 1, "on": False}))
    assert box.sent == []  # стенда не было — «выключен» не шлём
    box.relay.on_message(_msg(ON))
    box.relay.on_message(_msg({"v": 1, "on": False}))
    assert [event["on"] for event in box.sent] == [True, False]
    box.relay.on_message(_msg("мусор"))
    box.relay.on_message(_msg("мусор"))
    assert box.warnings == ["🧪 [ADR-0178] стенд HIL: /hil/state: не версия 1 или нет on"]


def test_health_for_the_site_watchdog_follows_the_stand() -> None:
    """Поле ``hil`` в /healthz (#6565): по нему сторож площадки не путает молчание одометрии на стенде с обрывом."""
    box = _Box()
    assert box.relay.health() == {"on": False, "world": None, "since": None}
    box.relay.on_message(_msg(ON))
    assert box.relay.health() == {"on": True, "world": "building_recess", "since": 1797550000.0}
    box.clock += hs.HIL_STALE_S
    assert box.relay.health()["on"] is True, "на границе срока стенд ещё есть — как у on_timer"
    box.clock += 0.5
    # Тема замолчала — стенда нет, даже если таймер ещё не сработал.
    assert box.relay.health() == {"on": False, "world": None, "since": None}
    box.relay.on_message(_msg(ON))
    box.relay.on_message(_msg({"v": 1, "on": False}))
    assert box.relay.health()["on"] is False

"""Панель «КОД»: карточка кода трека и снимок плеера → событие music_code (#6949, Ж4)."""

from __future__ import annotations

import json
from types import SimpleNamespace

from rob_box_quest.core import music_code_feed as mc

FIRST = "set14725:01:A:4ad4a752"
SECOND = "set14725:02:B:6277e27e"
#: Карточка, как её пишет робот (журнал mcp_server 23.12.2026).
CODE = {
    "v": 1,
    "set": "set14725",
    "track": FIRST,
    "section": "intro",
    "t": 1798014726.7,
    "lines": ["Clock.bpm = 102", 'd1 >> play("X...X...X...X..X")', "p1 >> jbass(offbeat, amp=0.20)"],
    "changed": [],
}


def _string(payload) -> SimpleNamespace:
    return SimpleNamespace(data=payload if isinstance(payload, str) else json.dumps(payload, ensure_ascii=False))


def _state(track=FIRST, *, state="playing", stops_at=None, dj=None) -> SimpleNamespace:
    return _string(
        {
            "state": state,
            "track_id": track,
            "form_ends_at": None,
            "stops_at": stops_at,
            "dj": {"enabled": True, "title": "ночной город · трек 1 из 6"} if dj is None else dj,
            "ts": 1.0,
        }
    )


class _Box:
    def __init__(self) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.sessions: list[str] = []
        self.clock = 50.0
        self.relay = mc.MusicCodeRelay(
            self.sent.append, lambda: self.sessions, self.warnings.append, now=lambda: self.clock
        )

    def shown(self) -> list:
        """Что уходило на экраны: ``(трек, секция)`` или ``None`` — код погас."""
        return [(event["track"], event["section"]) if event["playing"] else None for event in self.sent]


def test_card_keeps_only_contract_fields_and_clips() -> None:
    card, note = mc.parse_music_code(json.dumps({**CODE, "changed": [2, 0, 2, 7, -1, True, "1"], "path": "/data/x"}))
    assert note is None
    assert card == {
        "set": "set14725",
        "track": FIRST,
        "section": "intro",
        "lines": CODE["lines"],
        "changed": [0, 2],  # строк три: номера вне строк и не числа отброшены
    }
    long_code = {**CODE, "set": None, "section": None, "lines": ["p1 >> x\t\x07" + "y" * 300] * 90, "changed": [59, 60]}
    card, _ = mc.parse_music_code(json.dumps(long_code))
    assert card["set"] is None and card["section"] is None
    assert len(card["lines"]) == mc.MAX_LINES and len(card["lines"][0]) == mc.MAX_CHARS
    assert card["lines"][0].startswith("p1 >> x  y") and card["changed"] == [59]


def test_broken_cards_are_named_in_the_log_once() -> None:
    assert mc.parse_music_code("не json") == (None, "карточка не JSON-объект")
    assert mc.parse_music_code(json.dumps({**CODE, "v": 2}))[1] == "карточка версии 2, понимаю 1"
    assert mc.parse_music_code(json.dumps({**CODE, "track": " "})) == (None, "карточка без трека")
    assert mc.parse_music_code(json.dumps({**CODE, "lines": []})) == (None, "карточка без строк кода")
    assert mc.parse_music_code(json.dumps({**CODE, "lines": ["a", 1]})) == (None, "карточка без строк кода")
    box = _Box()
    box.relay.on_code(_string("мусор"))
    box.relay.on_code(_string("мусор"))
    assert box.warnings == ["🎛 [#6949] КОД: карточка не JSON-объект"] and box.sent == []


def test_player_snapshot_old_and_new_format() -> None:
    assert mc.parse_music_state("playing") == mc.PlayerSnapshot(playing=True)
    assert mc.parse_music_state("idle") == mc.PlayerSnapshot(playing=False)
    assert mc.parse_music_state("") is None and mc.parse_music_state("[]") is None
    assert mc.parse_music_state(json.dumps({"state": "paused"})) is None
    single = mc.parse_music_state(_state(dj={"enabled": False, "title": "", "brief": "клубняк\nпобыстрее"}).data)
    assert single.title == "клубняк побыстрее"
    assert mc.parse_music_state(_state(stops_at=True).data).stops_at is None
    assert mc.parse_music_state(_state(dj=True).data).title == ""


def test_card_is_shown_while_its_track_plays_and_every_change_goes_to_clients() -> None:
    box = _Box()
    box.relay.on_code(_string(CODE))
    assert box.sent == []  # карточка обогнала снимок плеера: ждёт его
    box.relay.on_state(_state())
    assert box.sent == [
        {
            "type": "music_code",
            "playing": True,
            "set": "set14725",
            "track": FIRST,
            "section": "intro",
            "lines": CODE["lines"],
            "changed": [],
            "title": "ночной город · трек 1 из 6",
            "ts_ms": 50_000,
        }
    ]
    box.relay.on_state(_state())  # плеер повторил тот же снимок — экран не трогаем
    box.relay.on_code(_string(CODE))
    assert len(box.sent) == 1
    box.relay.on_code(_string({**CODE, "section": "drop", "changed": [2]}))
    assert box.shown()[-1] == (FIRST, "drop") and box.sent[-1]["changed"] == [2]
    box.relay.on_state(_state(None, state="idle"))
    assert box.sent[-1] == {"type": "music_code", "playing": False, "ts_ms": 50_000}
    box.relay.on_code(_string({**CODE, "section": "outro"}))  # опоздавшая смена смолкшего трека ничего не зажигает
    box.relay.on_timer()
    assert box.shown() == [(FIRST, "intro"), (FIRST, "drop"), None]


def test_next_track_of_a_set_does_not_blink() -> None:
    box = _Box()
    box.relay.on_state(_state())
    box.relay.on_code(_string(CODE))
    box.relay.on_state(_state(SECOND))  # карточки второго трека ещё нет: прежний код держится
    box.clock += mc.SWITCH_HOLD_S - 0.5
    box.relay.on_timer()
    assert box.shown() == [(FIRST, "intro")]
    box.relay.on_code(_string({**CODE, "track": SECOND}))
    assert box.shown() == [(FIRST, "intro"), (SECOND, "intro")]
    # Карточка третьего трека обогнала снимок: до снимка на экране второй.
    third = "set14725:03:A:00000001"
    box.relay.on_code(_string({**CODE, "track": third}))
    assert box.shown()[-1] == (SECOND, "intro")
    box.relay.on_state(_state(third))
    assert box.shown()[-1] == (third, "intro") and None not in box.shown()


def test_track_without_code_goes_dark_after_the_hold() -> None:
    box = _Box()
    box.relay.on_state(_state())
    box.relay.on_code(_string(CODE))
    box.relay.on_state(_state("melody:7", dj={"enabled": False}))  # запись: кода у неё нет и не будет
    box.clock += mc.SWITCH_HOLD_S
    box.relay.on_timer()
    box.relay.on_timer()
    assert box.shown() == [(FIRST, "intro"), None]


def test_lost_idle_is_covered_by_stops_at() -> None:
    box = _Box()
    box.relay.on_code(_string(CODE))
    box.relay.on_state(_state(stops_at=60.0))
    box.clock = 60.0 + mc.STOPS_AT_GRACE_S
    box.relay.on_timer()
    assert box.shown() == [(FIRST, "intro")]
    box.clock += 0.5
    box.relay.on_timer()
    assert box.shown() == [(FIRST, "intro"), None]


def test_garbage_state_keeps_the_picture_and_unknown_track_shows_nothing() -> None:
    box = _Box()
    box.relay.on_code(_string(CODE))
    box.relay.on_state(_string("playing"))  # старый вид снимка: какой трек — неизвестно, код показывать нечего
    assert box.sent == []
    box.relay.on_state(_state())
    box.relay.on_state(_string("{мусор"))
    assert box.shown() == [(FIRST, "intro")]


def test_joined_client_gets_what_is_true_now_once() -> None:
    box = _Box()
    box.sessions = ["a"]
    box.relay.on_timer()
    box.relay.on_timer()
    assert box.shown() == [None]  # «не играет» тоже: на экране вернувшегося мог остаться доигравший код
    box.relay.on_code(_string(CODE))
    box.relay.on_state(_state())
    box.relay.on_timer()
    assert box.shown() == [None, (FIRST, "intro")]
    box.sessions = ["a", "b"]
    box.relay.on_timer()
    box.relay.on_timer()
    assert box.shown() == [None, (FIRST, "intro"), (FIRST, "intro")]


def test_memory_is_bounded_and_failures_do_not_raise() -> None:
    box = _Box()
    for number in range(9):
        box.relay.on_code(_string({**CODE, "track": f"t{number}"}))
    assert list(box.relay._cards) == ["t6", "t7", "t8"]

    def fail(_event: dict) -> None:
        raise RuntimeError("сервер не поднят")

    def no_sessions() -> list:
        raise RuntimeError("нет сервера")

    warnings: list[str] = []
    relay = mc.MusicCodeRelay(fail, no_sessions, warnings.append, now=lambda: 1.0)
    relay.on_code(_string(CODE))
    relay.on_state(_state())
    relay.on_timer()
    assert "не разослано" in warnings[0] and "нет списка сеансов" in warnings[1]

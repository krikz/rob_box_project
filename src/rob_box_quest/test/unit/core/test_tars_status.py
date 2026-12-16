"""Тесты core.tars_status (issue #3253, Ш3): формирование, троттлинг, прочерки."""

from __future__ import annotations

import json

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_core.speaker_wire import fill_speaker_result
from rob_box_quest.core.tars_status import (
    HEARTBEAT_S,
    MIN_INTERVAL_S,
    NEARBY_TTL_S,
    TarsStatusAggregator,
    TarsStatusRelay,
    format_tts,
    tars_voice,
)


def test_no_sources_means_no_event() -> None:
    agg = TarsStatusAggregator()
    assert agg.poll(0.0, 1, None, None) is None
    assert agg.poll(0.0, 1, "", "  ") is None


def test_missing_fields_are_absent_not_invented() -> None:
    agg = TarsStatusAggregator()
    ev = agg.poll(0.0, 5, "minimax", "voice1")
    assert ev == {"type": "tars_status", "tts": "minimax · voice1", "ts_ms": 5}
    # llm и wake — нет источника, ключей нет никогда.
    assert "llm" not in ev and "wake" not in ev
    assert "topic" not in ev and "nearby" not in ev


def test_format_tts() -> None:
    assert format_tts("yandex", "alena") == "yandex · alena"
    assert format_tts("yandex", None) == "yandex"
    assert format_tts(None, "alena") is None


def test_tars_voice_is_own_voice_else_personality_voice() -> None:
    # 16.12: ТАРС говорил Russian_ReliableMan, а «синтез» на ТАРС 1 показывал голос личности.
    assert tars_voice("English_Jovialman", "Russian_ReliableMan") == "Russian_ReliableMan"
    # "" — ТАРС своего голоса не выбирал, None — робот голоса агентов не различает: голос личности.
    assert tars_voice("English_Jovialman", "") == "English_Jovialman"
    assert tars_voice("English_Jovialman", None) == "English_Jovialman"
    assert tars_voice("English_Jovialman", "   ") == "English_Jovialman"
    assert tars_voice("", None) == ""


def test_dj_topic_from_music_state() -> None:
    agg = TarsStatusAggregator()
    agg.note_music_state({"dj": {"enabled": True, "theme": " рок 80-х "}})
    assert agg.snapshot(0.0, None, None) == {"topic": "DJ · рок 80-х"}
    agg.note_music_state({"dj": {"enabled": True}})
    assert agg.snapshot(0.0, None, None) == {"topic": "DJ"}
    agg.note_music_state({"state": "idle", "dj": {"enabled": False, "theme": "старая"}})
    assert agg.snapshot(0.0, None, None) == {"topic": "обычный режим"}


def test_music_state_garbage_ignored() -> None:
    agg = TarsStatusAggregator()
    agg.note_music_state(None)
    agg.note_music_state("x")
    agg.note_music_state({"dj": {"enabled": "yes"}})
    assert agg.snapshot(0.0, None, None) == {}


def test_nearby_known_only_and_ttl() -> None:
    agg = TarsStatusAggregator()
    agg.note_speaker({"is_known": False, "name": "Кто-то"}, 0.0)
    assert "nearby" not in agg.snapshot(0.0, None, None)
    agg.note_speaker({"is_known": True, "name": "Борис", "confidence": 0.9}, 10.0)
    assert agg.snapshot(11.0, None, None)["nearby"] == "Борис"
    # inconclusive и неузнанный кадры не стирают узнанного
    agg.note_speaker({"is_known": False, "inconclusive": True, "reason": "short"}, 20.0)
    agg.note_speaker({"is_known": False}, 21.0)
    assert agg.snapshot(22.0, None, None)["nearby"] == "Борис"
    # устарел → прочерк
    assert "nearby" not in agg.snapshot(10.0 + NEARBY_TTL_S + 1, None, None)


def test_throttle_changes_not_faster_than_min_interval() -> None:
    agg = TarsStatusAggregator()
    assert agg.poll(0.0, 1, "minimax", "a") is not None
    assert agg.poll(0.5, 2, "yandex", "b") is None  # изменилось, но рано
    ev = agg.poll(MIN_INTERVAL_S, 3, "yandex", "b")
    assert ev is not None and ev["tts"] == "yandex · b"


def test_unchanged_is_silent_until_heartbeat() -> None:
    agg = TarsStatusAggregator()
    assert agg.poll(0.0, 1, "minimax", "a") is not None
    assert agg.poll(HEARTBEAT_S - 0.1, 2, "minimax", "a") is None
    assert agg.poll(HEARTBEAT_S, 3, "minimax", "a") is not None


def test_field_disappearing_is_reported_after_interval() -> None:
    agg = TarsStatusAggregator()
    agg.note_speaker({"is_known": True, "name": "Борис"}, 0.0)
    assert agg.poll(0.0, 1, "minimax", "a")["nearby"] == "Борис"
    ev = agg.poll(NEARBY_TTL_S + 1, 2, "minimax", "a")
    assert ev is not None and "nearby" not in ev


# ───────────── TarsStatusRelay: колбэки подписок + таймер ─────────────


class _Msg:
    def __init__(self, data: str) -> None:
        self.data = data


def _speaker(payload: dict):
    """``SpeakerResult`` из настоящего .msg (ADR-0150 PR-2)."""
    return fill_speaker_result(install_dialog_msgs_stub().SpeakerResult(), payload)


def _relay(tts=("minimax", "v1")):
    sent: list = []
    logs: list = []
    relay = TarsStatusRelay(lambda: tts, sent.append, logs.append)
    return relay, sent, logs


def test_relay_timer_broadcasts_status_from_topics() -> None:
    relay, sent, _ = _relay()
    relay.on_music_state(_Msg(json.dumps({"state": "playing", "dj": {"enabled": True, "theme": "джаз"}})))
    relay.on_speaker_result(_speaker({"is_known": True, "name": "Борис"}))
    relay.on_timer()
    assert len(sent) == 1
    ev = sent[0]
    assert ev["type"] == "tars_status"
    assert ev["tts"] == "minimax · v1"
    assert ev["topic"] == "DJ · джаз"
    assert ev["nearby"] == "Борис"
    assert "llm" not in ev and "wake" not in ev
    relay.on_timer()  # без изменений — молчим (троттлинг)
    assert len(sent) == 1


def test_relay_silent_without_data_and_survives_bad_json() -> None:
    relay, sent, _ = _relay(tts=("", ""))
    relay.on_music_state(_Msg("не json"))
    relay.on_speaker_result(install_dialog_msgs_stub().SpeakerResult())
    relay.on_timer()
    assert sent == []


def test_relay_broadcast_failure_does_not_raise() -> None:
    logs: list = []

    def boom(_ev):
        raise RuntimeError("ws down")

    relay = TarsStatusRelay(lambda: ("minimax", "v1"), boom, logs.append)
    relay.on_timer()
    assert logs and "ws down" in logs[0]


def test_llm_and_wake_appear_only_after_latched_topics() -> None:
    from rob_box_quest.core.tars_status import format_llm, format_wake

    assert format_llm({"provider": "minimax", "model": "M2"}) == "minimax · M2"
    assert format_llm({"provider": "deepseek"}) == "deepseek"
    assert format_llm({"model": "M2"}) is None
    assert format_llm("x") is None
    assert format_wake({"words": ["робот", " робокс ", 5, ""]}) == "робот, робокс"
    assert format_wake({"words": []}) is None
    assert format_wake({"words": "робот"}) is None

    agg = TarsStatusAggregator()
    agg.note_llm({"provider": "minimax", "model": "M2", "chain": ["minimax"]})
    agg.note_wake({"words": ["робот", "робокс"]})
    ev = agg.poll(0.0, 7, None, None)
    assert ev == {"type": "tars_status", "llm": "minimax · M2",
                  "wake": "робот, робокс", "ts_ms": 7}


def test_relay_routes_llm_and_wake_callbacks() -> None:
    from types import SimpleNamespace

    sent: list = []
    relay = TarsStatusRelay(lambda: (None, None), sent.append, lambda _t: None)
    relay.on_llm_status(SimpleNamespace(data=json.dumps({"provider": "deepseek", "model": "v4"})))
    relay.on_wake_words(SimpleNamespace(data=json.dumps({"words": ["робот"]})))
    relay.on_wake_words(SimpleNamespace(data="не json"))
    relay.on_timer()
    assert len(sent) == 1
    assert sent[0]["llm"] == "deepseek · v4" and sent[0]["wake"] == "робот"


def test_alone_mode_appears_while_on_and_goes_away_with_off() -> None:
    """#5972: режим «наедине» — защёлкнутая тема супервизора {on, until, ts} (секунды unix)."""
    from rob_box_quest.core.tars_status import parse_alone_mode

    assert parse_alone_mode({"on": True, "until": 1797400000.5, "ts": 1797399400}) == (True, 1797400000500)
    assert parse_alone_mode({"on": False, "until": None, "ts": 1}) == (False, None)
    assert parse_alone_mode({"on": "yes"}) is None
    assert parse_alone_mode({"until": 5}) is None
    assert parse_alone_mode("x") is None
    assert parse_alone_mode({"on": True, "until": True}) == (True, None)

    agg = TarsStatusAggregator()
    agg.note_alone_mode({"on": False, "until": None, "ts": 1})
    assert agg.snapshot(0.0, None, None) == {}
    agg.note_alone_mode({"on": True, "until": 1797400000, "ts": 1797399400})
    assert agg.snapshot(0.0, None, None) == {"alone": True, "alone_until_ms": 1797400000000}
    agg.note_alone_mode("не тот формат")
    assert agg.snapshot(0.0, None, None)["alone"] is True
    agg.note_alone_mode({"on": False, "until": None, "ts": 1797400001})
    assert agg.snapshot(0.0, None, None) == {}


def test_relay_routes_alone_mode_and_sends_the_change() -> None:
    from types import SimpleNamespace

    sent: list = []
    relay = TarsStatusRelay(lambda: ("minimax", "v1"), sent.append, lambda _t: None)
    relay.on_timer()
    assert "alone" not in sent[-1]
    relay.on_alone_mode(SimpleNamespace(data=json.dumps({"on": True, "until": 1797400000, "ts": 1797399400})))
    relay.on_alone_mode(SimpleNamespace(data="не json"))
    relay._agg._last_sent_at -= MIN_INTERVAL_S  # смена уходит не раньше MIN_INTERVAL_S после прошлого события
    relay.on_timer()
    assert sent[-1]["alone"] is True and sent[-1]["alone_until_ms"] == 1797400000000


def test_personality_alone_mode_has_its_own_fields() -> None:
    """#5972: «наедине» Личности — /dialog/alone_mode той же формы, поля personality_alone*."""
    agg = TarsStatusAggregator()
    agg.note_alone_mode({"on": True, "until": 100, "ts": 1})
    agg.note_personality_alone({"on": True, "until": 200, "ts": 1})
    assert agg.snapshot(0.0, None, None) == {
        "alone": True,
        "alone_until_ms": 100000,
        "personality_alone": True,
        "personality_alone_until_ms": 200000,
    }
    agg.note_personality_alone({"on": False, "until": None, "ts": 2})
    assert agg.snapshot(0.0, None, None) == {"alone": True, "alone_until_ms": 100000}


def test_relay_routes_personality_alone() -> None:
    from types import SimpleNamespace

    sent: list = []
    relay = TarsStatusRelay(lambda: (None, None), sent.append, lambda _t: None)
    relay.on_personality_alone(SimpleNamespace(data=json.dumps({"on": True, "until": None, "ts": 1})))
    relay.on_timer()
    assert sent[-1]["personality_alone"] is True and "personality_alone_until_ms" not in sent[-1]

"""ADR-0149 PR-6 — медиакоманды движка v2 (эпик #3312, #3265).

Поведение, а не текст промпта: какая фраза — какая команда, разбор событий ``/voice/music/event``,
``<music_state>`` — из latched-снимка плеера. Без ROS.
"""

from __future__ import annotations

import json

import pytest

from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command
from rob_box_dialog_host.music_player_state import (
    build_music_event_payload,
    build_music_state_payload,
    parse_music_event,
    parse_music_state,
)
from rob_box_dialog.music_state import MusicStateMemory

# ---------------------------------------------------------------------------
# Разбор фраз: сет, заказ музыки, мелодия по имени, стоп
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("text,persona,theme", [
    ("включи диджей сет на тему космос", "", "космос"),
    ("запусти диджей-сет про киберпанк", "", "киберпанк"),
    ("ты диджей Робокс на тему детский праздник", "диджей Робокс", "детский праздник"),
])
def test_themed_set_phrase_gives_persona_and_theme(text, persona, theme):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ
    assert (command.set_persona, command.set_theme) == (persona, theme)


@pytest.mark.parametrize("text,persona", [
    ("ты диджей Снупдог", "диджей Снупдог"),
    # «у нас сегодня …» — тему выделяет dj_set из heard_text (theme_grounding.heard_theme, 07.10)
    ("включи диджей сет у нас сегодня славянская вечеринка", ""),
    ("включи диджей сет", ""),
])
def test_set_phrase_without_a_theme_is_a_closed_command(text, persona):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and command.closed
    assert (command.persona, command.set_theme) == (persona, "")


@pytest.mark.parametrize("text", ["поставь клубный трек", "включи музыку"])
def test_generic_order_is_a_closed_request_for_music(text):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.REQUEST_MUSIC and command.closed


def test_v2_persona_does_not_swallow_the_theme_tail():
    command = parse_media_command("ты диджей Робокс на тему космос")
    assert command.set_persona == "диджей Робокс" and command.set_theme == "космос"
    assert command.persona == "диджей Робокс на тему космос" and command.closed


@pytest.mark.parametrize("text", [
    "включи свет", "поставь что-то", "сыграй что-нибудь весёлое", "включи звук",
    "поставь музыку про зайчиков", "поставь музыку погромче",
])
def test_not_a_generic_music_request(text):
    assert parse_media_command(text).intent is not MediaIntent.REQUEST_MUSIC


def test_dj_request_with_a_track_list_is_not_a_closed_command():
    command = parse_media_command("ты диджей Снупдог и сыграй Still Dre и Next Episode")
    assert command.intent is MediaIntent.DJ and not command.closed and command.set_theme == ""


def test_stop_music_is_a_closed_stop():
    command = parse_media_command("выключи музыку")
    assert command.intent is MediaIntent.STOP and command.closed


# ---------------------------------------------------------------------------
# Разбор событий плеера
# ---------------------------------------------------------------------------


def _event(name, track_id, **fields):
    return build_music_event_payload(name, track_id, ts=1.0, **fields)


def test_event_parser_ignores_garbage_and_unknown_events():
    assert parse_music_event("не json") is None
    assert parse_music_event(json.dumps({"event": "boom", "track_id": "x"})) is None
    ev = parse_music_event(_event("rejected", "t1", reason="exec_error"))
    assert ev.event == "rejected" and ev.track_id == "t1" and ev.fields["reason"] == "exec_error"


# ---------------------------------------------------------------------------
# <music_state> — из latched-снимка
# ---------------------------------------------------------------------------


def test_music_state_tag_is_built_from_the_v2_snapshot():
    dj = {"enabled": True, "set_id": "set42", "track_no": 3, "bpm": 132, "theme": "космос",
          "persona": "диджей Робокс", "title": "космос · трек 3"}
    snap = parse_music_state(build_music_state_payload(playing=True, track_id="set42:03:A:9f", dj=dj, ts=100.0))
    memory = MusicStateMemory()
    memory.observe_state(snap, now=100.0)
    tag = memory.section(now=101.0)
    assert tag["playing"] == "yes" and tag["track"] == "космос · трек 3" and tag["dj"] == "on"
    assert tag["set_theme"] == "космос" and tag["set_track_no"] == "3" and tag["bpm"] == "132"


def test_music_state_tag_without_set_fields():
    snap = parse_music_state(build_music_state_payload(playing=True, track_id="t1", dj=False, ts=100.0))
    memory = MusicStateMemory()
    memory.observe_state(snap, now=100.0)
    tag = memory.section(now=101.0)
    assert tag["track"] == "без названия" and "set_theme" not in tag and "bpm" not in tag


@pytest.mark.parametrize("text,mood", [
    ("включи музыку для танцев", "groove"),
    ("Робот включи музыку для танцев", "groove"),
    ("поставь музыку для работы", "calm"),
    ("включи музыку для сна", "calm"),
    ("поставь музыку для тренировки", "epic"),
])
def test_music_for_occasion_is_request_music_with_mood(text, mood):
    from rob_box_music import knowledge
    command = parse_media_command(text)
    assert command.intent is MediaIntent.REQUEST_MUSIC and command.closed and command.mood == mood
    assert mood in knowledge.MOOD_ENERGY


@pytest.mark.parametrize("text,name", [
    ("поставь калинку", "калинку"),
    ("включи песню калинка", "калинка"),
    ("поставь к элизе", "к элизе"),
])
def test_named_play_is_unchanged_by_occasion_rule(text, name):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.PLAY_NAMED and command.name == name and command.mood == ""


@pytest.mark.parametrize("text", ["включи музыку для Маши", "включи музыку для танцев на тему космос"])
def test_unknown_occasion_is_not_request_music(text):
    assert parse_media_command(text).intent is not MediaIntent.REQUEST_MUSIC

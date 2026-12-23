"""Issue #3775 — «сочини новые треки под тему X» — просьба о СЕТЕ с темой, а не об одном треке.

Живой прогон 21.10: на «сочини новые треки под тему …» заказан один инструментал вместо сета. «Ты диджей Воландеморт
и у нас сегодня сэт для …» — сет без темы в команде, так задумано (07.10): тему из свободных слов берёт ``dj_set``
из ``heard_text`` (``theme_grounding.heard_theme``). Как слова темы доходят до заказа —
``rob_box_mcp_tools/test/test_issue_3775_theme_reaches_generation.py``.
"""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command

DJ_PHRASE = "Ты диджей Воландеморт и у нас сегодня сэт для пленников прибывших в Эскобар"
SET_PHRASE = "сочини новые треки под тему Ты Воландеморт и сэт для пленников прибывших в Эскобар"
SET_THEME = "ты воландеморт и сэт для пленников прибывших в эскобар"


def test_dj_phrase_has_a_persona_and_no_theme():
    command = parse_media_command(DJ_PHRASE)
    assert command.intent is MediaIntent.DJ and command.closed
    assert (command.persona, command.set_theme) == ("диджей Воландеморт", "")


@pytest.mark.parametrize("text, theme", [
    (SET_PHRASE, SET_THEME),
    ("[TG] " + SET_PHRASE, SET_THEME),
    ("сочини сет про космос", "космос"),
    ("сгенерируй треки про дождь", "дождь"),
])
def test_compose_many_tracks_is_a_generated_set(text, theme):
    command = parse_media_command(text)
    assert (command.intent, command.kind, command.name) == (MediaIntent.GENERATE, "set", theme)


@pytest.mark.parametrize("text, kind", [
    ("сочини трек про стрижей и ежей", "instrumental"),
    ("сочини песню про робота", "robot_song"),
    ("сгенерируй музыку", "instrumental"),
])
def test_single_track_and_song_are_not_a_set(text, kind):
    command = parse_media_command(text)
    assert (command.intent, command.kind) == (MediaIntent.GENERATE, kind)

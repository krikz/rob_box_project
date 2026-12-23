"""ADR-0153 S3 — слова breaks и dnb узнаёт грамматика медиакоманд: «брейкбит сет на тему X» → стиль ``breaks``,
«драм-н-бейс сет на тему X» (STT пишет и словами врозь) → ``dnb``. Слова стиля темой не становятся.
"""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import MediaCommand, MediaIntent, parse_media_command


def _set_command(text: str) -> MediaCommand:
    """Разбор заказа сета: фраза покрыта грамматикой целиком либо в ней названа тема."""
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and (command.closed or command.set_theme), command
    return command


@pytest.mark.parametrize("text,style,theme", [
    ("Робот, включи брейкбит сет на тему космос", "breaks", "космос"),
    ("включи брейк бит сет на тему город", "breaks", "город"),
    ("давай брейкс про котов", "breaks", "котов"),
    ("Робот, включи драм-н-бейс сет на тему киберпанк", "dnb", "киберпанк"),
    ("включи драм н бейс на тему лес", "dnb", "лес"),
    ("поставь драм энд бейс сет", "dnb", None),
    ("давай днб про котов", "dnb", "котов"),
    ("включи джангл", "dnb", None),
])
def test_style_words_start_a_set_of_the_style_and_stay_out_of_the_theme(text, style, theme):
    command = _set_command(text)
    assert command.style == style and command.set_theme == (theme or ""), command


@pytest.mark.parametrize("text,theme", [("включи сет на тему джунгли", "джунгли"),
                                        ("включи брейкданс сет", "брейкданс")])
def test_words_close_to_style_words_stay_the_theme(text, theme):
    command = _set_command(text)
    assert command.style == "" and command.set_theme == theme, command


@pytest.mark.parametrize("text", ["расскажи про драм-н-бейс", "что такое брейкбит"])
def test_style_word_in_another_request_is_not_a_style_set(text):
    command = parse_media_command(text)
    assert not (command.intent is MediaIntent.DJ and command.style), command

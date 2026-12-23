"""ADR-0153 S2 — слова synthwave и chiptune узнаёт грамматика медиакоманд: «синтвейв сет на тему X» → стиль
``synthwave``, «8-битный/восьмибитный сет» → ``chiptune``.

«8-бит», «8битный» (#3476/#3492) по-прежнему не тема сета — и теперь выбирают стиль chiptune.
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
    ("включи синтвейв сет на тему киберпанк", "synthwave", "киберпанк"),
    ("включи синтвейв", "synthwave", None),
    ("давай ретровейв на тему ночной город", "synthwave", "ночной город"),
    ("включи аутран сэт про машины", "synthwave", "машины"),
    ("включи восьмибитный сет на тему марио", "chiptune", "марио"),
    ("включи 8-битный сет на тему марио", "chiptune", "марио"),
    ("включи 8 бит на тему тетрис", "chiptune", "тетрис"),
    ("давай чиптюн про денди", "chiptune", "денди"),
    ("включи диджей сет на тему космос в стиле синтвейв", "synthwave", "космос"),
])
def test_style_words_start_a_set_of_the_style_and_stay_out_of_the_theme(text, style, theme):
    command = _set_command(text)
    assert command.style == style and command.set_theme == (theme or ""), command


def test_eight_bit_dj_persona_phrase_picks_chiptune():
    """Живая фраза 06.10: «ты диджей 8битный …» — персона остаётся, стиль сета — chiptune."""
    command = parse_media_command("ты диджей 8битный, у нас сегодня вечеринка")
    assert command.intent is MediaIntent.DJ and command.style == "chiptune"


@pytest.mark.parametrize("text", ["что такое синтвейв", "расскажи про чиптюн", "сыграй 1812 overture"])
def test_style_word_in_another_request_is_not_a_style_set(text):
    command = parse_media_command(text)
    assert not (command.intent is MediaIntent.DJ and command.style), command

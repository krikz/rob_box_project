"""ADR-0153 S6 — слова джаза узнаёт грамматика медиакоманд: «джаз сет на тему X» → стиль ``jazz``, «джазовый»,
«свинг», «бибоп». Слова стиля темой не становятся; «свинья», «джаггер» — не стиль, а тема."""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import MediaCommand, MediaIntent, parse_media_command


def _set_command(text: str) -> MediaCommand:
    """Разбор заказа сета: фраза покрыта грамматикой целиком либо в ней названа тема."""
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and (command.closed or command.set_theme), command
    return command


@pytest.mark.parametrize("text,theme", [
    ("Робот, включи джаз сет на тему Моцарт", "моцарт"),
    ("Робот, включи джаз сет на тему в пещере горного короля", "в пещере горного короля"),
    ("включи джазовый сет на тему осень", "осень"),
    ("включи свинг сет на тему тридцатые", "тридцатые"),
    ("давай джаз сет", None),
])
def test_jazz_words_start_a_jazz_set_and_stay_out_of_the_theme(text, theme):
    command = _set_command(text)
    assert command.style == "jazz" and command.set_theme.lower() == (theme or ""), command


@pytest.mark.parametrize("text,theme", [
    ("включи сет на тему свинья", "свинья"),
    ("включи сет на тему джаггер", "джаггер"),
])
def test_words_close_to_jazz_words_stay_the_theme(text, theme):
    command = _set_command(text)
    assert command.style == "" and command.set_theme == theme, command

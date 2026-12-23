"""ADR-0153 S4 — слова lo-fi узнаёт грамматика медиакоманд: «лоуфай сет на тему X» → стиль ``lofi``, «лоу-фай»
и «lo fi» (STT пишет и через дефис, и врозь), «чилл». Слова стиля темой не становятся; «чили», «лофт» — не стиль.
"""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import MediaCommand, MediaIntent, parse_media_command


def _set_command(text: str) -> MediaCommand:
    """Разбор заказа сета: фраза покрыта грамматикой целиком либо в ней названа тема."""
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and (command.closed or command.set_theme), command
    return command


@pytest.mark.parametrize("text,theme", [
    ("Робот, включи лоуфай сет на тему дождливый вечер", "дождливый вечер"),
    ("Робот, включи лоуфай сет на тему Моцарт", "моцарт"),
    ("включи лоу-фай сет на тему город", "город"),
    ("включи лоу фай про котов", "котов"),
    ("давай lo-fi сет", None),
    ("включи чилл сет на тему море", "море"),
])
def test_lofi_words_start_a_lofi_set_and_stay_out_of_the_theme(text, theme):
    command = _set_command(text)
    assert command.style == "lofi" and command.set_theme.lower() == (theme or ""), command


@pytest.mark.parametrize("text,theme", [("включи сет на тему чили", "чили"), ("включи сет на тему лофт", "лофт")])
def test_words_close_to_lofi_words_stay_the_theme(text, theme):
    command = _set_command(text)
    assert command.style == "" and command.set_theme == theme, command

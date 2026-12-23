"""Issue #3455 — «сыграй интерстеллар сэт»: слово «сет/сэт» без «диджей» — DJ-сет с темой, решает грамматика.

Живой прогон 06.10 06:56Z: «сыграй интерстеллар сэт» → ``play_named('интерстеллар сэт')`` → мимо базы мелодий →
LLM. Поведение: фраза → интент, тема и стиль сета; заказ по имени и смена темы посреди сета — как были.
"""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command


@pytest.mark.parametrize("text,theme", [
    ("сыграй интерстеллар сэт", "интерстеллар"),
    ("[TG] сыграй интерстеллар сэт", "интерстеллар"),
    ("сыграй интерстеллар сет", "интерстеллар"),
    ("поставь космический сэтик", "космический"),
    ("включи сэт на тему космос", "космос"),
    ("сэт на тему интерстеллар", "интерстеллар"),
    ("сэтик про котов", "котов"),
    ("запусти сэт про роботов", "роботов"),
    ("сыграй сет на тему космос пожалуйста", "космос"),
    ("включи диджей сэт на тему космос", "космос"),
    ("сыграй dj set про космос", "космос"),
])
def test_set_word_is_a_dj_set_with_the_theme(text, theme):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and command.set_theme == theme
    assert (command.set_persona, command.style, command.tracks) == ("", "", 0)


@pytest.mark.parametrize("text", ["включи сэт", "поставь сетик", "давай сет", "сэт"])
def test_set_word_without_theme_is_a_closed_set_order(text):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and command.closed
    assert (command.persona, command.set_theme, command.style, command.tracks) == ("", "", "", 0)


@pytest.mark.parametrize("text,theme", [
    ("сыграй рейв интерстеллар сэт", "интерстеллар"),
    ("рейв на тему космос", "космос"),
])
def test_style_word_goes_to_style_not_theme(text, theme):
    """#3453: «рейв» — стиль, в тему не попадает."""
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and (command.set_theme, command.style) == (theme, "rave")


@pytest.mark.parametrize("text,name,themed", [
    ("поставь калинку", "калинку", False),
    ("сыграй к элизе", "к элизе", False),
    ("давай тему терминатора", "терминатора", True),  # #3410/#3412: тема посреди сета
])
def test_play_named_and_theme_switch_unchanged(text, name, themed):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.PLAY_NAMED and command.name == name and command.themed is themed


@pytest.mark.parametrize("text,intent", [
    ("сет был классный", MediaIntent.NONE),
    ("какой сет", MediaIntent.NONE),
    ("выключи сэт", MediaIntent.STOP),
    ("хватит сэт", MediaIntent.STOP),
])
def test_set_word_in_other_phrases_is_not_a_start(text, intent):
    assert parse_media_command(text).intent is intent

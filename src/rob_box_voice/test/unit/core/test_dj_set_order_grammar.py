"""Просьба включить сет одной фразой: где реплика целиком — заказ сета, а где в ней что-то ещё.

Живая фраза 06.10 19:08 UTC: «Робот, ты диджей 8битный и нас сегодня вечеринка любителей денди и классической музыки
замути сэт на 30 минут». «и нас» (STT вместо «у нас») не выделяло тему, и реплика считалась незакрытой, хотя просьба
в ней одна — «замути сэт», а остальное — тема.

Саму тему грамматика не вырезает: её берёт ``dj_set`` из слов человека (``heard_text``) —
``theme_grounding.heard_theme``, тест на настоящем туле — ``rob_box_mcp_tools/test/test_dj_set_theme_from_phrase.py``.
"""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import MediaIntent, is_spoken_theme_set, parse_media_command

LIVE_1908 = ("Робот, ты диджей 8битный и нас сегодня вечеринка любителей денди и классической музыки "
             "замути сэт на 30 минут")
RETRO_1530 = "ретро 8-бит Mario Tetris Aladdin Contra замути сэт на 30 минут"


def _is_set_order(text: str) -> bool:
    """Реплика целиком — просьба включить сет, с темой или без."""
    command = parse_media_command(text)
    return command.intent is MediaIntent.DJ and bool(command.closed or command.set_theme)


def test_live_phrase_is_a_whole_set_order():
    command = parse_media_command(LIVE_1908)
    assert command.intent is MediaIntent.DJ and command.closed
    # ADR-0153 S2: «8битный» — стиль chiptune (код), темой по-прежнему не становится
    assert (command.persona, command.style, command.tracks) == ("диджей 8битный", "chiptune", 24)
    assert command.set_theme == ""


def test_set_order_without_persona_is_recognised_too():
    command = parse_media_command(RETRO_1530)
    assert command.intent is MediaIntent.DJ and command.closed
    assert (command.persona, command.style, command.tracks) == ("", "chiptune", 24)  # «8-бит» — стиль


@pytest.mark.parametrize("text", [
    "ты диджей вася замути сэт и поставь still dre",   # вторая просьба
    "ты диджей вася а может замути сэт?",             # вопрос
    "Робот, ты диджей Пёс, сыграй Still Dre и Next Episode",
    "Робот, расскажи анекдот",
    "ты диджей вася вечеринка у меня, я не хочу сэт",  # отрицание / ссылка на себя
])
def test_phrase_with_more_than_a_set_order_is_not_one(text):
    assert not _is_set_order(text)


@pytest.mark.parametrize("text", [
    "замути сэт и включи погромче",  # вторая просьба
    "замути сэт погромче",           # громкость
    "не замути сэт",                 # отрицание
    "замути сэт?",                   # вопрос
    "расскажи про сэт",              # не просьба запустить
])
def test_spoken_theme_set_refuses_anything_beyond_one_set_order(text):
    assert is_spoken_theme_set(text) is False


def test_spoken_theme_set_accepts_one_set_order_with_theme_words():
    assert is_spoken_theme_set("давай замути мне сэт про космос и котов") is True


# ── 07.10: тема «у нас сегодня …» — не грамматикой ────────────────
LIVE_U_NAS = ("Робот, ты диджей 8битный и у нас сегодня вечеринка любителей денди и классической музыки "
              "замути сэт на 30 минут")
ATLAS = "Ты диджей Атлас и у нас сегодня вечеринка любителей кино, играй мелодии из топовых фильмов"


@pytest.mark.parametrize("text,persona,style,tracks", [
    (LIVE_U_NAS, "диджей 8битный", "chiptune", 24),
    (ATLAS, "диджей Атлас", "", 0),
])
def test_spoken_theme_is_not_cut_by_the_grammar(text, persona, style, tracks):
    """Раньше: тема «вечеринка любителей денди и классической музыки замути сэт» / «… играй мелодии из топовых
    фильмов» — сырой хвост в поиск и в TTS."""
    command = parse_media_command(text)
    assert _is_set_order(text) and command.set_theme == ""
    assert (command.persona, command.style, command.tracks) == (persona, style, tracks)


def test_question_and_named_order_are_not_set_orders():
    assert parse_media_command("что сейчас играет").intent is MediaIntent.NOW_PLAYING
    named = parse_media_command("Робот, поставь к Элизе")
    assert named.intent is MediaIntent.PLAY_NAMED and named.name == "к элизе"

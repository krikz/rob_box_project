"""Длина DJ-сета из фразы — решает код (решение Шифу 06.10: сет set80093 дошёл до 53-го трека).

Поведение: «сет на 3 трека», «три десятка», «на полчаса» → ``tracks=N``; без числа ``tracks`` — 0; тема-перечисление
после двоеточия — тема как сказана.
"""

from __future__ import annotations

import pytest

from rob_box_music.set_plan import MAX_TRACKS, TRACK_SECONDS
from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command
from rob_box_voice.core.set_length_words import split_set_length


@pytest.mark.parametrize("text,tracks,theme,style", [
    ("Робот, включи сет на 3 трека: Марио, Тетрис, Зельда", 3, "Марио, Тетрис, Зельда", ""),
    ("включи сет на три десятка треков про космос", 30, "космос", ""),
    ("сет на 20 треков на тему космос", 20, "космос", ""),
    ("включи диджей сет на двадцать пять треков", 25, "", ""),
    ("включи сет на десяток треков", 10, "", ""),
    ("включи диджей сет на полчаса", round(30 * 60 / TRACK_SECONDS), "", ""),
    ("включи рейв на 40 минут про котов", round(40 * 60 / TRACK_SECONDS), "котов", "rave"),
    ("включи диджей сет на два часа", MAX_TRACKS, "", ""),  # зажато, а не отказ
    ("включи сет: Марио, Тетрис и Контра", 0, "Марио, Тетрис и Контра", ""),
    ("включи сет на тему космос", 0, "космос", ""),
    ("сыграй mambo nr 5 сет", 0, "mambo nr 5", ""),  # цифра темы — не длина
])
def test_set_length_comes_from_the_phrase_as_a_number(text, tracks, theme, style):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.DJ and command.closed
    assert (command.tracks, command.set_theme, command.style) == (tracks, theme, style)


def test_no_number_means_no_length_and_non_dj_phrases_keep_their_meaning():
    assert parse_media_command("включи диджей сет").tracks == 0
    assert parse_media_command("поставь 3 трека").intent is not MediaIntent.DJ
    assert parse_media_command("ты диджей Вася: давай").set_theme == ""  # двоеточие без темы — не перечисление


def test_split_keeps_the_punctuation_of_the_list_theme():
    assert split_set_length("включи сет на 3 трека: Марио, Тетрис") == (3, "включи сет : Марио, Тетрис")
    assert split_set_length("сыграй mambo nr 5 сет") == (0, "сыграй mambo nr 5 сет")

"""Срок звучания из слов заказа (#3609): «сыграй чардаш на пять минут» — чардаш и 300 секунд.

Владелец 24.12: «он игнорирует, когда я произношу длительность: сказал «на пять минут» — имел в виду, чтоб хор пел
пять минут». Слова о сроке уходили в название: искалась пьеса «чардаш на пять минут».
"""

from __future__ import annotations

import pytest

from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command
from rob_box_voice.core.set_length_words import play_time_span, split_play_time, tokens


@pytest.mark.parametrize("text,seconds,rest", [
    ("спой хором лет ит сноу на пять минут", 300, "спой хором лет ит сноу"),
    ("спой хором калинку на 5 минут", 300, "спой хором калинку"),
    ("спой калинку на 5 мин", 300, "спой калинку"),
    ("спой хором джингл беллз на полчаса", 1800, "спой хором джингл беллз"),
    ("спой калинку на пол часа", 1800, "спой калинку"),
    ("сыграй вагнера на час", 3600, "сыграй вагнера"),
    ("сыграй чардаш на минутку", 60, "сыграй чардаш"),
    ("спой калинку на полторы минуты", 90, "спой калинку"),
    ("спой хором калинку на три с половиной минуты", 210, "спой хором калинку"),
    ("спой хором калинку на 3 минуты 30 секунд", 210, "спой хором калинку"),
    ("спой калинку на час и двадцать минут", 4800, "спой калинку"),
    ("сыграй сонату на двадцать пять минут", 1500, "сыграй сонату"),
    ("спой калинку на десять-пятнадцать минут", 900, "спой калинку"),  # из двух чисел — большее
])
def test_time_after_na_is_how_long_to_play(text, seconds, rest):
    assert split_play_time(text) == (seconds, rest)


@pytest.mark.parametrize("text,seconds,rest", [
    ("сыграй чардаш минут на десять", 600, "сыграй чардаш"),
    ("сыграй чардаш минут пять", 300, "сыграй чардаш"),
    ("сыграй вагнера часа на два", 7200, "сыграй вагнера"),
    ("играй баха в течение получаса", 1800, "играй баха"),
    ("играй калинку на протяжении пяти минут", 300, "играй калинку"),
    ("спой калинку где-то на пять минут", 300, "спой калинку"),
    ("спой хором калинку хотя бы на две минуты", 120, "спой хором калинку"),
])
def test_other_ways_to_say_the_time(text, seconds, rest):
    assert split_play_time(text) == (seconds, rest)


@pytest.mark.parametrize("text,rest", [
    ("на пять минут спой хором калинку", "спой хором калинку"),
    ("спой на пять минут калинку", "спой калинку"),
    ("спой хором калинку, на пять минут, погромче", "спой хором калинку, погромче"),
    ("спой калинку, на пять минут.", "спой калинку."),
])
def test_rest_of_the_phrase_stays_as_said(text, rest):
    assert split_play_time(text) == (300, rest)


@pytest.mark.parametrize("text", [
    "сыграй пять минут",  # «Пять минут» — песня из «Карнавальной ночи»
    "спой тридцать минут тату",
    "спой на пять голосов калинку",
    "поставь пять минут на три голоса",
    "спой пять минут пять минут бой часов",
    "сыграй mambo nr 5",
    "сыграй на пианино калинку",
    "сыграй семь сорок",
    "играй, пока не скажу стоп",
    "сыграй на",
    "",
])
def test_number_that_is_not_a_time_stays_in_the_title(text):
    assert split_play_time(text) == (None, text)


@pytest.mark.parametrize("text,span", [
    ("сыграй чардаш на пять минут", (300, 2, 5)),
    ("сыграй чардаш примерно на пять минут и погромче", (300, 2, 6)),  # оговорка — тоже слова срока
    ("сыграй пять минут", (0, 0, 0)),
])
def test_place_of_the_time_in_the_phrase(text, span):
    assert play_time_span([word for word, _start, _end in tokens(text)]) == span


def test_song_named_after_minutes_can_have_a_time_of_its_own():
    assert split_play_time("спой пять минут на полчаса") == (1800, "спой пять минут")


@pytest.mark.parametrize("text,intent,name", [
    ("сыграй чардаш на пять минут", MediaIntent.PLAY_NAMED, "чардаш"),
    ("сыграй на час калинку", MediaIntent.PLAY_NAMED, "калинку"),
    ("сыграй чардаш на пять минут на синтезаторе", MediaIntent.PLAY_NAMED, "чардаш"),
    ("включи музыку на десять минут", MediaIntent.REQUEST_MUSIC, "музыку"),
    ("включи техно минут на десять", MediaIntent.REQUEST_MUSIC, "техно"),
    ("сочини песню про кота на две минуты", MediaIntent.GENERATE, "кота"),
    ("сыграй пять минут", MediaIntent.PLAY_NAMED, "пять минут"),
])
def test_time_is_not_a_part_of_the_ordered_title(text, intent, name):
    command = parse_media_command(text)
    assert (command.intent, command.name, command.closed) == (intent, name, True)


def test_more_of_the_same_author_keeps_its_meaning_with_a_time():
    command = parse_media_command("ещё баха на пять минут")
    assert (command.intent, command.name, command.more) == (MediaIntent.PLAY_NAMED, "баха", True)


@pytest.mark.parametrize("text", [
    "выключи музыку на пять минут",  # не «стоп» навсегда
    "сделай музыку тише на пять минут",
    "сыграй что-нибудь на пять минут",  # не пьеса «на пять минут»
    "играй ещё минут пять",
])
def test_time_of_anything_else_is_read_by_the_model(text):
    command = parse_media_command(text)
    assert (command.intent, command.closed) == (MediaIntent.NONE, False)


def test_set_length_in_minutes_is_still_counted_in_tracks():
    command = parse_media_command("включи сет на 40 минут про котов")
    assert command.intent is MediaIntent.DJ
    assert command.tracks > 1 and command.set_theme == "котов"

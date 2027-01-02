"""Чьи слова в куске от уха: громкость каждого и паузы между ними (``core/far_words.py``)."""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_voice.core import far_words
from rob_box_voice.core.far_words import Word, call, goes_on, levels, spoken

WAKE = ["роббокс", "робокс", "робот", "робби", "рома"]
#: Человек в двух шагах и телевизор в углу, дБ.
HIS, OTHERS = -40.0, -55.0


def said(*parts, pause=0.1):
    """Слова подряд по 0,3 с: ``(что, насколько громко, пауза перед первым)``."""
    words, at = [], 0.0
    for text, loud, *before in parts:
        at += before[0] - pause if before else 0.0
        for word in text.split():
            at += pause
            words.append(Word(word, at, at + 0.3, loud))
            at += 0.3
    return words


def text_of(words):
    return " ".join(word.text for word in words)


def test_a_word_has_its_time_and_its_loudness():
    sound = np.zeros(32000)
    sound[4000:10000] = 0.1 * np.sin(np.arange(6000))
    sound[16000:24000] = 0.01 * np.sin(np.arange(8000))
    letters = [("р", 0.3), ("о", 0.4), ("б", 0.5), (" ", 0.7), ("д", 1.1), ("а", 1.4)]
    one, two = spoken(letters, levels((sound * 32767).astype("<i2").tobytes()))
    assert (one.text, one.began, one.ended) == ("роб", 0.3, 0.5) and (two.text, two.began, two.ended) == ("да", 1.1, 1.4)
    assert one.loud == pytest.approx(-23.0, abs=0.3) and one.loud - two.loud == pytest.approx(20.0, abs=0.3)


@pytest.mark.parametrize(
    "heard, words",
    [
        ("тробот который час", ["т", "робот", "который", "час"]),
        ("алютвключиробот кто", ["алютвключи", "робот", "кто"]),
        ("робот включи свет", ["робот", "включи", "свет"]),
        ("наши роботы", ["наши", "роботы"]),
    ],
)
def test_the_name_glued_to_someones_word_is_a_word_of_its_own(heard, words):
    """Своё распознавание слышит телевизор и просьбу без паузы - и пишет их слитно."""
    letters = [(letter, number * 0.1) for number, letter in enumerate(heard)]
    assert [word.text for word in spoken(letters, np.zeros(400))] == words


def test_letters_may_come_in_pieces():
    assert [word.text for word in spoken([("\u2581ро", 0.1), ("бот", 0.2), ("\u2581да", 0.5)], np.zeros(100))] == ["робот", "да"]
    assert spoken([], np.zeros(0)) == []


@pytest.mark.parametrize(
    "parts, heard",
    [
        ([("салют включи", OTHERS), ("робот кто сегодня приходил", HIS)], "робот кто сегодня приходил"),
        ([("робот который час", HIS), ("любимая дочь переведи", OTHERS, 0.5)], "робот который час"),
        ([("робот который час", HIS), ("любимая дочь переведи", OTHERS)], "робот который час"),
        ([("робот сколько будет семь", HIS), ("на три", OTHERS)], "робот сколько будет семь на три"),
        ([("робот включи", HIS), ("свет", OTHERS), ("в гараже", HIS)], "робот включи свет в гараже"),
        ([("ну ладно робот", HIS), ("выключи музыку", HIS - 4.0)], "ну ладно робот выключи музыку"),
        ([("робот", HIS), ("что ты слышишь", OTHERS)], "робот что ты слышишь"),
        ([("робот", HIS), ("новости к этому часу", OTHERS, 0.5)], "робот"),
        ([("робби включи свет", HIS)], "робби включи свет"),
    ],
)
def test_a_request_is_told_from_the_words_of_others(parts, heard):
    mine = call(said(*parts), WAKE, OTHERS)
    assert mine.text == heard and mine.loud == HIS


@pytest.mark.parametrize(
    "parts",
    [
        [("наш робот вчера опять застрял", HIS)],
        [("новости к этому часу", OTHERS)],
        [("вчера рома включи свет", HIS)],
        [("обновление робот игры живут долго", HIS)],
        [("новый робот компании уже в продаже", HIS)],
    ],
)
def test_talk_about_the_robot_is_not_a_call(parts):
    assert call(said(*parts), WAKE, OTHERS) is None


def test_in_a_silent_room_the_words_before_the_name_are_his():
    """Телевизора нет - и «музыку» перед именем сказал он же."""
    words = said(("музыку робот выключи", HIS))
    assert call(words, WAKE, None).text == "музыку робот выключи"
    assert call(words, WAKE, OTHERS).text == "робот выключи"


def test_as_loud_as_the_television_he_is_told_by_the_name_only():
    mine = call(said(("о погоде", HIS - 4.0), ("робот включи свет", HIS), ("и на завтра", HIS - 4.0)), WAKE, HIS - 4.0)
    assert mine.text == "робот включи свет и на завтра"


@pytest.mark.parametrize(
    "parts, others, heard",
    [
        ([("и какой сегодня день", HIS)], OTHERS, "и какой сегодня день"),
        ([("о погоде", OTHERS), ("а завтра", HIS, 0.5), ("и на неделю вперёд", OTHERS, 0.5)], OTHERS, "а завтра"),
        ([("новости к этому часу", OTHERS)], OTHERS, ""),
        ([("новости к", OTHERS), ("этому", OTHERS + 9.0), ("часу в студии", OTHERS)], OTHERS, ""),
        ([("да", HIS - 4.0)], OTHERS, "да"),
        ([("вполголоса", OTHERS)], None, "вполголоса"),
    ],
)
def test_who_goes_on_without_the_name(parts, others, heard):
    assert text_of(goes_on(said(*parts), HIS, others)) == heard


def test_a_word_without_sound_breaks_nothing():
    words = spoken([(letter, 5.0) for letter in "робот"], np.zeros(10))
    assert words[0].loud == far_words.SILENT_DB and call(words, WAKE, OTHERS).text == "робот"

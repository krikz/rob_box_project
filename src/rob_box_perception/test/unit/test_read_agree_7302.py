"""Согласие двух чтений (#7302): настоящая надпись остаётся, выдуманная - нет, спорная буква - «?»."""

import pytest

from rob_box_perception.read_agree import agreed

PLATE = [0.28, 0.16, 0.46, 0.27]
POSTER = [0.8, 0.0, 0.86, 0.02]


def row(text, box=None, place="табличка на стене"):
    return {"text": text, "place": place, "box": box}


def texts(first, second):
    return [one["text"] for one in agreed(first, second)]


@pytest.mark.unit
def test_the_answer_is_the_first_reading_as_it_was():
    first = [row("101 АУДИТОРИЯ", PLATE), row("РАСПИСАНИЕ ЗАНЯТИЙ", [0.79, 0.11, 0.86, 0.12], "лист на доске")]
    second = [row("Расписание занятий", [0.78, 0.1, 0.86, 0.13]), row("101 Аудитория", [0.28, 0.17, 0.45, 0.27])]
    assert agreed(first, second) == first


@pytest.mark.unit
@pytest.mark.parametrize(
    ("made_up", "again"),
    [
        ("ЭКОЛОГИЯ ТЕПЛОГО ТАЗА", "ЭКОЛОГИЯ ТЕА"),
        ("ЭКОЛОГИЯ ТЕПЛОГО ТАЗА", "Семинар по А?"),
        ("Бутерброд апельсин", "Встреча группы в 16:00"),
        ("БИБЛИОТЕКА", "ОФИС"),
    ],
)
def test_words_made_up_anew_each_time_are_dropped(made_up, again):
    """Мелкий обрезанный плакат кадра 27.12: что модель додумала, второй раз не повторилось."""
    assert texts([row(made_up, POSTER), row("101", PLATE)], [row("101", PLATE), row(again, POSTER)]) == ["101"]


@pytest.mark.unit
def test_nothing_is_left_when_the_second_reading_saw_nothing():
    assert agreed([row("Склад", PLATE)], []) == []
    assert agreed([], [row("Склад", PLATE)]) == []


@pytest.mark.unit
@pytest.mark.parametrize(
    ("one", "other", "left"),
    [
        ("КАФЕ", "К?ФЕ", "К?ФЕ"),
        ("Каб. 312", "Каб. 313", "Каб. 31?"),
        ("Встреча группы 8, 15:00", "Встреча группы В 16:00", "Встреча группы ?, ?:00"),
        ("Прошу не беспокоить", "Прошу не беспокоит", "Прошу не беспокоит?"),
    ],
)
def test_a_disputed_letter_is_a_question_mark(one, other, left):
    assert texts([row(one, PLATE)], [row(other, PLATE)]) == [left]


@pytest.mark.unit
def test_latin_letters_that_look_the_same_do_not_argue():
    assert texts([row("Ремни 6PK1230")], [row("Ремни 6РК1230")]) == ["Ремни 6PK1230"]
    assert texts([row("Щётки")], [row("Щетки")]) == ["Щётки"]


@pytest.mark.unit
def test_two_lines_of_a_plate_may_come_as_one_sign_or_as_two():
    lines = [row("101", [0.33, 0.17, 0.41, 0.23]), row("АУДИТОРИЯ", [0.32, 0.24, 0.41, 0.26])]
    whole = [row("101 АУДИТОРИЯ", PLATE)]
    assert texts(whole, lines[::-1]) == ["101 АУДИТОРИЯ"]
    assert texts(lines, whole) == ["101", "АУДИТОРИЯ"]


@pytest.mark.unit
def test_the_same_words_in_another_place_prove_nothing():
    here, there = [0.0, 0.4, 0.1, 0.5], [0.8, 0.4, 0.9, 0.5]
    assert texts([row("СТОЛОВАЯ", here)], [row("СТОЛОВАЯ", there)]) == []
    assert texts([row("СТОЛОВАЯ", here)], [row("СТОЛОВАЯ", None)]) == ["СТОЛОВАЯ"], "рамки нет - место любое"

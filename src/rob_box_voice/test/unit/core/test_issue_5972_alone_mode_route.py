"""core.operator_wake (#5972): режим «наедине» ТАРС - фраза шлема идёт ТАРС без слова вызова до срока режима.

Режим включает и выключает сессия ТАРС (ядро ``rob_box_dialog.alone``: «тарс, мы наедине», «мы не одни», 10 минут
тишины), супервизор издаёт защёлкнутую ``/avatar/alone_mode`` (``rob_box_voice.core.alone_feed``), stt_node держит
срок и маршрутизирует фразы шлема.
"""

import json
from types import SimpleNamespace

import pytest

from rob_box_voice.core.echo_window import Spoken
from rob_box_voice.core.operator_wake import ALONE_TOPIC, FOLLOWUP_S, heard_during, on_alone_mode, route

WORDS = ["тарс", "tars", "старс"]
WALL = 1_797_400_000.0


def node(until=0.0):
    return SimpleNamespace(operator_wake_words=WORDS, _operator_alone_until=until)


def test_the_topic_is_the_one_the_supervisor_publishes():
    from rob_box_voice.core.alone_feed import TARS_TOPIC

    assert ALONE_TOPIC == TARS_TOPIC == "/avatar/alone_mode"


@pytest.mark.parametrize("data, until", [
    (json.dumps({"on": True, "until": WALL + 600, "ts": WALL}), WALL + 600),
    (json.dumps({"on": False, "until": None, "ts": WALL}), 0.0),
    ("не json", 0.0),
    (json.dumps(["список"]), 0.0),
])
def test_the_topic_message_sets_the_deadline(data, until):
    n = node(until=123.0)
    on_alone_mode(n, data)
    assert n._operator_alone_until == until


def test_in_the_mode_a_phrase_without_the_wake_goes_to_tars():
    got = route(node(WALL + 600), "  который час ", 10.0, wall=WALL)
    assert got.command == "который час" and not got.woke and "наедине" in got.line


def test_in_the_mode_the_wake_is_still_cut():
    got = route(node(WALL + 600), "тарс мы не одни", 10.0, wall=WALL)
    assert got.command == "мы не одни" and got.woke


def test_robot_speech_heard_by_the_helmet_is_not_a_command_in_the_mode():
    said = (Spoken("sp1", "Понял, мы наедине — слушаю без имени."),)
    got = route(node(WALL + 600), "понял мы наедине слушаю без имени", 10.0, said, wall=WALL)
    assert got.command is None and "речь робота" in got.line


@pytest.mark.parametrize("until, wall", [(0.0, WALL), (WALL - 1, WALL)])
def test_without_the_mode_or_after_its_deadline_the_wake_is_needed(until, wall):
    got = route(node(until), "который час", 10.0, wall=wall)
    assert got.command is None and "Нет operator-вейка" in got.line


def test_callers_without_the_wall_clock_keep_the_old_route():
    """Вызов без часов платы (старые тесты, другой вызывающий) режима не видит - маршрут прежний."""
    assert route(node(WALL + 600), "который час", 10.0).command is None


# Стенд 16.12.2026 15:28-15:46Z: личность играла Бегемота, шлем слышал динамик. Фразы - дословно из журнала stt_node:
# эти ушли ТАРС как слова владельца, и ТАРС пять раз ответил динамиком робота (say).
SAID_BY_ROBOT = (Spoken("sp7", "Позвольте представиться: кот Бегемот собственной персоной, любимый шут Воланда!"),)


@pytest.mark.parametrize("heard", ["Hey there, chick.", "You.", "For that.", "Thank you."])
def test_in_the_mode_a_phrase_without_russian_letters_is_not_tars(heard):
    got = route(node(WALL + 600), heard, 10.0, wall=WALL)
    assert got.command is None and "без русских букв" in got.line


UNDER_ROBOT = ["мира ашдамин", "собственной персоной год бегемота", "примусы для него", "создаётся"]


@pytest.mark.parametrize("heard", UNDER_ROBOT)
def test_in_the_mode_a_phrase_under_robot_speech_without_the_wake_is_not_tars(heard):
    got = route(node(WALL + 600), heard, 10.0, wall=WALL, during=SAID_BY_ROBOT)
    assert got.command is None and "звучала речь робота" in got.line


def test_in_the_mode_the_wake_passes_even_under_robot_speech():
    """Со словом вызова владелец слышен и поверх речи робота: «тарс, стоп» не должно теряться."""
    got = route(node(WALL + 600), "тарс останови личность", 10.0, wall=WALL, during=SAID_BY_ROBOT)
    assert got.command == "останови личность" and got.woke


def test_in_the_mode_the_owner_between_robot_lines_is_heard():
    """Робот молчал во время фразы (``during`` пуст) - фраза владельца идёт ТАРС, как и было."""
    got = route(node(WALL + 600), "пусть личность поедет в аудиторию сто два", 10.0, SAID_BY_ROBOT, wall=WALL)
    assert got.command == "пусть личность поедет в аудиторию сто два"


def test_without_the_mode_robot_speech_changes_nothing():
    """Вне режима правило прежнее: без слова вызова - «нет вейка», со словом - ТАРС."""
    assert route(node(), "мира ашдамин", 10.0, wall=WALL, during=SAID_BY_ROBOT).command is None
    assert route(node(), "тарс который час", 10.0, wall=WALL, during=SAID_BY_ROBOT).command == "который час"


class _Journal:
    def __init__(self):
        self.asked = []

    def sounded(self, seconds):
        self.asked.append(seconds)
        return SAID_BY_ROBOT


def test_robot_speech_is_looked_up_from_the_start_of_the_phrase():
    """Сегмент приходит, когда фраза кончилась: окно - длительность фразы плюс время распознавания."""
    journal = _Journal()
    assert heard_during(journal, started=100.0, duration=2.5, now=101.5) == SAID_BY_ROBOT
    assert journal.asked == [4.0]
    heard_during(journal, started=0, duration=2.5, now=101.5)
    assert journal.asked[-1] == FOLLOWUP_S

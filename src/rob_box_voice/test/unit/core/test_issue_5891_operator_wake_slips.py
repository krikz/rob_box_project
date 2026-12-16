"""Слово вызова ТАРС с искажениями распознавания из логов шлема (#5891).

Сеансы владельца в шлеме 13-15.12.2026: фраза «тарс …» приходила от STT с другим первым словом и терялась
(``stt_node``: «🔇 [wake] Нет operator-вейка … — не маршрутизирую»). Фразы ниже - дословно из журнала
``voice-assistant``; с профилем робота они доходят до ТАРС, а слово вызова срезается, как у «тарс».
"""

import pytest

from rob_box_dialog.words import has_wake_word, strip_wake_word
from voice_robot_wake import ROBOT_OPERATOR_WAKE, ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

LOGGED = [
    ("старс выведи текущие задачи", "выведи текущие задачи"),  # 15.12 15:51:15Z
    ("дарс покажи статистику по всем контейнерам", "покажи статистику по всем контейнерам"),  # 13.12 12:39:31Z
    ("тарас выведи какой нибудь красивый график", "выведи какой нибудь красивый график"),  # 15.12 14:31:04Z
    ("чарс выведи логи войс ассистент", "выведи логи войс ассистент"),  # 15.12 14:33:33Z
    ("торс выведи на экран логи", "выведи на экран логи"),  # 15.12 14:34:23Z
    ("тарс покажи текущие задачи", "покажи текущие задачи"),  # 15.12 15:52:38Z - как было
    # сеанс владельца 16.12.2026 (TG 15:03Z «на вейки некоторые не отзывался»)
    ("шарс мы с тобой одни", "мы с тобой одни"),  # 16.12 14:51:39Z
    ("ларс отлично давай теперь создадим задан", "отлично давай теперь создадим задан"),  # 16.12 14:51:08Z
    ("да раз попробую еще раз найти и про кота", "попробую еще раз найти и про кота"),  # 16.12 14:50:24Z
]


@pytest.mark.parametrize("heard, command", LOGGED)
def test_logged_slips_of_the_operator_wake_reach_tars(heard, command):
    assert has_wake_word(heard, ROBOT_OPERATOR_WAKE)
    assert strip_wake_word(heard, ROBOT_OPERATOR_WAKE) == command


@pytest.mark.parametrize("word", ["старс", "дарс", "тарас", "чарс", "торс", "шарс", "ларс", "да раз"])
def test_slips_wake_only_the_operator(word):
    """Таблица личности их не знает: «тарас» у робота в мастерской - не обращение к роботу."""
    assert word in ROBOT_OPERATOR_WAKE
    assert not has_wake_word(f"{word} покажи логи", ROBOT_WAKE)


def test_slip_inside_another_word_is_not_the_wake():
    """Слово вызова - отдельным словом: «старость», «торсион» ТАРС не будят."""
    assert not has_wake_word("старость не радость", ROBOT_OPERATOR_WAKE)
    assert not has_wake_word("торсион сломан", ROBOT_OPERATOR_WAKE)


@pytest.mark.parametrize("heard", ["да отправляй", "да поищи информацию про кота бегемота из", "да, запускаем"])
def test_lone_yes_is_not_the_wake(heard):
    """«да раз» - слово вызова, одно «да» - нет: «да, отправляй» - подтверждение, а не обращение к ТАРС."""
    assert not has_wake_word(heard, ROBOT_OPERATOR_WAKE)

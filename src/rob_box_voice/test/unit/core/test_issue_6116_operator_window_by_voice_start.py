"""#6116: окно ТАРС после одиночного слова вызова сверяется с началом голоса следующей фразы, а не с концом её
распознавания.

Стенд HIL 17.12.2026 (``voice-assistant``, ``stt_node``, UTC), находка ``bridgeqa``::

    10:48:59.807 🎤 Получена фраза: 0.50с
    10:49:00.115 ✅ ПРИНЯТО (wake): чарс
    10:49:00.116 🎯 [wake] 'чарс' без команды — следующая фраза шлема 8 с идёт ТАРС (#5891)
    10:49:09.504 🎤 Получена фраза: 8.78с                       ← голос с ≈10:49:00.72
    10:49:12.270 ✅ ПРИНЯТО (wake): выдай задание личности посетить аудиторию сто один …
    10:49:12.270 🔇 [wake] Нет operator-вейка в 'выдай задание личности посетить аудитори' — не маршрутизирую

Время сцены ниже — секунды от 10:49:00 (монотонные часы узла).
"""

from types import SimpleNamespace

import pytest

from rob_box_voice.core.echo_window import Spoken
from rob_box_voice.core.operator_wake import FOLLOWUP_S, phrase_began, route

WORDS = ["тарс", "tars", "старс", "чарс"]
TASK = (
    "выдай задание личности посетить аудиторию сто один и затем столовую и на каждой остановке назвать кого узнает "
    "и поздравить с новым годом"
)
WAKE_AT = 0.116  # 10:49:00.116 — «чарс» без команды, окно до 8,116
TASK_ARRIVED, TASK_SECONDS, TASK_ROUTED = 9.504, 8.78, 12.270


def node():
    return SimpleNamespace(operator_wake_words=WORDS)


def test_long_task_started_inside_the_window_goes_to_tars():
    """Голос задания начался через 0,6 с после открытия окна — задание ТАРС, хотя распознано через 12 с."""
    n = node()
    route(n, "чарс", WAKE_AT)
    began = phrase_began(TASK_ARRIVED, TASK_SECONDS)
    assert began == pytest.approx(0.724)
    got = route(n, TASK, TASK_ROUTED, began=began)
    assert got.command == TASK and not got.woke
    assert route(n, "разговор рядом", 13.0, began=12.5).command is None, "окно закрыто первой фразой, как раньше"


def test_without_the_voice_start_the_routing_moment_decides_as_before():
    n = node()
    route(n, "чарс", WAKE_AT)
    got = route(n, TASK, TASK_ROUTED)
    assert got.command is None and "Нет operator-вейка" in got.line


@pytest.mark.parametrize(
    "began, routed",
    [
        (WAKE_AT + FOLLOWUP_S - 0.01, True),
        (WAKE_AT + FOLLOWUP_S, True),
        (WAKE_AT + FOLLOWUP_S + 0.01, False),  # голос начался после окна — доступ не шире
    ],
)
def test_window_bounds_by_the_voice_start(began, routed):
    n = node()
    route(n, "чарс", WAKE_AT)
    got = route(n, "покажи задачи", began + 6.0, began=began)
    assert (got.command == "покажи задачи") is routed


def test_robot_speech_started_inside_the_window_is_still_not_a_command():
    """Эхо динамика робота, начатое в окне, — не команда, окно ждёт команду дальше (#5891), по началу голоса тоже."""
    said = "Понял, битбокс зачитаю прямо в аудитории, когда доедем. Еду дальше."
    heard = "понял битбокс сочетаю прямо в аудитории когда доедем"
    n = node()
    route(n, "чарс", WAKE_AT)
    echo = route(n, heard, 10.0, (Spoken("sp1", said),), began=3.0)
    assert echo.command is None and "речь робота" in echo.line
    assert route(n, "покажи логи", 11.0, (Spoken("sp1", said),), began=5.0).command == "покажи логи"


@pytest.mark.parametrize("started, duration, began", [(9.504, 8.78, 0.724), (0.0, 3.0, None), (5.0, 0.0, 5.0)])
def test_phrase_began(started, duration, began):
    assert phrase_began(started, duration) == (pytest.approx(began) if began is not None else None)

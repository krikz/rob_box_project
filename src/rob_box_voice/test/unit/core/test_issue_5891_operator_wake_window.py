"""core.operator_wake (#5891): фраза шлема → ТАРС - слово вызова, одиночное «тарс» и окно после него."""

from types import SimpleNamespace

import pytest

from rob_box_voice.core import operator_wake
from rob_box_voice.core.operator_wake import FOLLOWUP_S, route

WORDS = ["тарс", "tars", "старс"]


def node():
    return SimpleNamespace(operator_wake_words=WORDS)


def test_command_with_the_wake_goes_without_the_wake():
    got = route(node(), "старс выведи логи", 10.0)
    assert got.command == "выведи логи" and got.woke


def test_wake_alone_opens_the_window_and_sends_nothing():
    n = node()
    got = route(n, "Тарс.", 10.0)
    assert got.command is None and got.woke and "без команды" in got.line
    assert n._operator_followup_until == pytest.approx(10.0 + FOLLOWUP_S)


@pytest.mark.parametrize("later, routed", [(FOLLOWUP_S - 0.01, True), (FOLLOWUP_S, True), (FOLLOWUP_S + 0.01, False)])
def test_window_bounds(later, routed):
    n = node()
    route(n, "тарс", 10.0)
    got = route(n, "  покажи задачи ", 10.0 + later)
    assert (got.command == "покажи задачи") is routed
    assert not got.woke


def test_window_closes_after_one_phrase_and_after_a_full_command():
    n = node()
    route(n, "тарс", 10.0)
    assert route(n, "покажи задачи", 11.0).command == "покажи задачи"
    assert route(n, "разговор рядом", 12.0).command is None
    route(n, "тарс", 20.0)
    assert route(n, "тарс покажи логи", 21.0).command == "покажи логи"
    assert route(n, "разговор рядом", 22.0).command is None


def test_phrase_without_the_wake_and_without_the_window_is_dropped():
    got = route(node(), "робокс покажи логи", 10.0)
    assert got.command is None and not got.woke and "Нет operator-вейка" in got.line


def test_node_without_the_window_field_works():
    """Узел, собранный без __init__ (тесты stt_node), окна ещё не знает - решение то же."""
    assert route(node(), "покажи логи", 10.0).command is None
    assert operator_wake.__all__ == ["FOLLOWUP_S", "Routed", "route"]

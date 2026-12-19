"""Текстовая команда ТАРС без ведущего слова вызова (#5972, проверка после выкатки №17, 16.12.2026 11:35Z).

Текст от шлема «тарс, мы наедине» ушёл модели (два вызова, «В кадре Литвин…»), а «мы наедине» - в Tier-1 (0 вызовов,
кадр «наедине»). Фразы шлема голосом слово вызова теряют в stt_node, текст с консоли и проб - нет: Tier-1 разбирает
фразу целиком, и «тарс» в ней - лишнее слово.
"""

from __future__ import annotations

import time

import pytest

from rob_box_dialog import alone
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TurnEngine
from rob_box_supervisor import operator_turns as ot

WAKE = ("тарс", "tars", "старс")


@pytest.mark.parametrize("text, expected", [
    ("тарс, мы наедине", "мы наедине"),
    ("Тарс мы не одни", "мы не одни"),
    ("  tars:  стоп", "стоп"),
    ("тарс", "тарс"),                                           # голое слово - текст как был
    ("тарс!", "тарс!"),
    ("скажи личности, что тарс занят", "скажи личности, что тарс занят"),  # в середине - смысл фразы
    ("тарасик, привет", "тарасик, привет"),                     # другое слово
    ("мы наедине", "мы наедине"),
])
def test_only_the_leading_wake_word_is_cut(text, expected):
    assert ot.without_wake(text, WAKE) == expected


def test_no_wake_words_means_the_text_as_it_is():
    assert ot.without_wake("тарс, мы наедине", ()) == "тарс, мы наедине"


class Base:
    def __init__(self):
        self.llm_calls = 0
        self.executor = None

    async def ask(self, messages, tools, timeout_s):
        self.llm_calls += 1
        raise AssertionError("«мы наедине» - Tier-1, модель не зовётся")

    async def execute(self, actions, snapshot, turn_id):
        return []

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def intent(self, turn_id, epoch, kind):
        pass


def test_tars_alone_from_the_helmet_text_is_tier1_without_the_model():
    from rob_box_dialog.execute import Executor

    base = Base()
    base.executor = Executor(lambda request: None)
    ports = ot.OperatorPorts(base, log=lambda _line: None)
    session = Session(ot.OPERATOR, clock=time.time)
    engine = TurnEngine(session, ports, system_prompt="ТАРС")
    host = ot.OperatorHost(engine, ports, base.executor, log=lambda _line: None, wake_words=WAKE)
    try:
        reply = host.run_payload({"text": "тарс, мы наедине", "source": "quest", "request_id": "q:1"})
    finally:
        host.shutdown()
    assert reply["ok"] is True and base.llm_calls == 0
    assert alone.active(session.snapshot, time.time())

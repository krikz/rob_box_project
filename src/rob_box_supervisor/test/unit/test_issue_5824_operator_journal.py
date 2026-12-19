"""ТАРС: поздний итог действия - и журналу его хода, а не только оператору (#5824).

``say`` отвечает обещанием (``pending``), «Озвучил (N с)» приходит поздним итогом по ``SpeechEvent`` и уходил оператору
вторым ``command_result``. Запись хода при этом оставалась ``pending``. Журнал супервизора 03.11.2026 (запись
``tests/unit/dialog/fixtures/tars_supervisor_2026-11-03.log``): реплика «скажи вслух: проверка связи, двадцать команд»
и через пять минут, и через три хода стоит в окне так:

    [1] user: '[говорит: незнакомый голос] скажи вслух: проверка связи, двадцать команд'
    [2] assistant: '[ответ действием: say — идёт]'

Движок и исполнитель - настоящие, модель и владелец речи - заглушки (порты из ``test_operator_turns.py``).
"""

from __future__ import annotations

import ast
import asyncio
import pathlib
import threading
import time
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.execute import Executor, OwnerEvent
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine
from rob_box_supervisor import operator_turns as ot

OPERATOR_TURNS = pathlib.Path(ot.__file__)
FINISHED = 4
SAY = Command(actions=(ToolCall("say", {"text": "Проверка связи"}),))
MUSIC = Command(actions=(ToolCall("request_music", {"intent": "track"}),))
GOING, DONE = "[ответ действием: say — идёт]", "[ответ действием: say — сделано]"
MUSIC_DONE = "[ответ действием: request_music — сделано]"


class Base:
    """Общие порты v2 в тесте: модель зовёт ``command``. Владелец речи отвечает на ``say`` «началось» (``pending`` с
    ``event_ref``); владелец музыки отвечает ``done``, когда тест его отпустит (``music_plays``) - после срока класса.
    Исполнитель - как у ``V2Ports``: поздний итог в ``on_late``, итог без слов - в ``on_quiet``, эпоха - из сессии."""

    def __init__(self):
        self.on_late = self.on_quiet = None
        self.epoch = lambda: 0
        self.command = SAY
        self.music_plays = threading.Event()
        self.executor = Executor(self._send, on_late=lambda r: self.on_late and self.on_late(r),
                                 on_quiet=lambda r: self.on_quiet and self.on_quiet(r), epoch=lambda: self.epoch())

    async def ask(self, messages, tools, timeout_s):
        return Answer(self.command, "fake", 1, 10)

    async def execute(self, actions, snapshot, turn_id):
        return await self.executor.run(actions, snapshot, turn_id)

    async def _send(self, request):
        if request.tool == "say":
            self.executor.on_event(OwnerEvent(request.turn_id, "pending", None, {"text": request.args.get("text")},
                                              event_ref=f"speech-{request.turn_id}"))
            return
        while not self.music_plays.is_set():  # срок класса и ответ владельца наперегонки не гоняем
            await asyncio.sleep(0.005)
        self.executor.on_event(OwnerEvent(request.turn_id, "done", None, {"title": "x"}))

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def intent(self, turn_id, epoch, kind):
        pass


@pytest.fixture
def host():
    base = Base()
    ports = ot.OperatorPorts(base, log=lambda _line: None)
    session = Session(ot.OPERATOR, clock=time.time)
    base.epoch = lambda: session.snapshot.epoch
    engine = TurnEngine(session, ports, system_prompt="ТАРС")
    ot.wire_late(base, engine, ports)
    made = ot.OperatorHost(engine, ports, base.executor, log=lambda _line: None)
    made.base, made.told, made.seen_by_operator = base, [], []

    def told(request_id, result, text):
        made.seen_by_operator.append(_said(made))  # что в окне в момент, когда оператор получает итог
        made.told.append((request_id, result.status, text))

    ports.on_late = told
    yield made
    made.shutdown()


def _said(host):
    return [entry.text() for entry in host.engine.log.window() if entry.role == "assistant"]


def _say(host):
    out = host.run_payload({"text": "скажи вслух: проверка связи", "source": "quest", "request_id": "q:5824"})
    assert out["tool_calls"] == [{"name": "say", "status": "pending", "reason": ""}]
    return f"speech-{next(iter(host.ports._owners))}"


def _speech_finished(host, speech_id):
    host.on_speech(SimpleNamespace(kind=FINISHED, speech_id=speech_id, agent=ot.OPERATOR, reason="", seconds=3.2,
                                   duration_ms=0))


def _settle(done, timeout_s=2.0):
    until = time.monotonic() + timeout_s
    while not done() and time.monotonic() < until:
        time.sleep(0.01)


def test_say_that_finished_is_done_in_the_window_of_the_next_turn(host):
    speech_id = _say(host)
    assert _said(host) == [GOING], "пока речь идёт - как в журнале 03.11"
    _speech_finished(host, speech_id)
    _settle(lambda: host.told)
    assert _said(host) == [DONE]
    assert host.told == [("q:5824", "done", "Озвучил (3 с).")], "оператор получает итог, как раньше"


def test_window_is_fixed_before_the_operator_is_told(host):
    """Итог уходит оператору вторым ``command_result``: к этому моменту окно уже говорит правду."""
    _speech_finished(host, _say(host))
    _settle(lambda: host.told)
    assert host.seen_by_operator == [[DONE]]


def test_outcome_of_a_past_epoch_fixes_the_window_and_is_not_told(host):
    """«Стоп» оператора после ``say`` начал новую эпоху: «Озвучил…» вторым результатом не уходит, как и раньше, а
    запись в окне закрывается - исполнитель отдаёт такой итог журналу (``on_quiet``)."""
    speech_id = _say(host)
    host.engine.session.replace_epoch()
    _speech_finished(host, speech_id)
    _settle(lambda: _said(host) == [DONE])
    assert _said(host) == [DONE] and host.told == []


def test_outcome_after_the_class_deadline_replaces_the_timeout_and_its_phrase(host, monkeypatch):
    """Музыка заиграла позже срока класса: оператор получил «Ещё собираю.», итог пришёл поздним. В окне он заменяет и
    запись ``timeout``, и эту фразу (``TurnLog.late`` снимает ту фразу, которую сказал код) - иначе модель ТАРС на
    следующем ходу читает, что музыка так и не заиграла."""
    monkeypatch.setattr("rob_box_dialog.execute.deadline_s", lambda cls: 0.05)
    host.base.command = MUSIC
    waiting = phrases.text(kn.MEDIA_STILL_WORKING_PHRASE)
    out = host.run_payload({"text": "включи музыку", "source": "quest", "request_id": "q:music"})
    assert out["tool_calls"] == [{"name": "request_music", "status": "timeout", "reason": ""}]
    assert out["summary"] == waiting and _said(host) == [waiting]
    host.base.music_plays.set()
    _settle(lambda: host.told)
    assert _said(host) == [MUSIC_DONE]
    assert [(status, bool(text)) for _request_id, status, text in host.told] == [("done", True)]


def _build_host():
    tree = ast.parse(OPERATOR_TURNS.read_text(encoding="utf-8"))
    return next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == "build_host")


def test_build_host_wires_late_outcomes_through_the_journal():
    """``build_host`` собирает ТАРС на роботе (ему нужен ROS): проводка проверяется по его тексту."""
    build = _build_host()
    wired = [node for node in ast.walk(build) if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "wire_late"]
    assert len(wired) == 1 and [getattr(arg, "id", "") for arg in wired[0].args] == ["base", "engine", "ports"]
    direct = [node for node in ast.walk(build) if isinstance(node, ast.Assign)
              and any(getattr(target, "attr", "") == "on_late" and getattr(target.value, "id", "") == "base"
                      for target in node.targets)]
    assert direct == [], "мимо журнала поздний итог оператору больше не идёт"

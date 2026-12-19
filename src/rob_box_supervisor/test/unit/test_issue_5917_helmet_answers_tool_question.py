"""Ответ «да, отправляй» из шлема исполняет код (#5917, живой сеанс владельца 16.12.2026 07:50Z).

Шлем шлёт команды ТАРС с ``source=quest``. Движок принимал ответ на вопрос тула только от голоса с вейком, Telegram и
оператора (``tool_ask.ANSWER_SOURCES``) - с ``quest`` ответ уходил модели, модель звала ``personality_task`` с
``confirm``, ядро его снимало (подтверждает код, не модель) - и ТАРС спрашивал снова. Владелец шесть раз сказал «да,
отправляй», задание не ушло. Теперь шлем для движка - оператор (``operator_turns.address_source``).
"""

from __future__ import annotations

import time

import pytest

from rob_box_dialog.address import SOURCE_OPERATOR, SOURCE_TELEGRAM
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.execute import Executor, OwnerEvent
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine
from rob_box_supervisor import operator_turns as ot

TASK = "Поприветствуй людей рядом и покукарекай десять раз."
QUESTION = f"Отправляю личности задание: «{TASK}»? Скажи «да, отправляй»."


class TaskBase:
    """Порты v2 в тесте: модель отдаёт заданные команды, тул задания без ``confirm`` спрашивает, с ``confirm`` шлёт."""

    def __init__(self, commands):
        self._commands = list(commands)
        self.llm_calls = 0
        self.sent = []
        self.on_late = None
        self.executor = Executor(self._send, on_late=lambda r: self.on_late and self.on_late(r))

    async def ask(self, messages, tools, timeout_s):
        self.llm_calls += 1
        return Answer(self._commands.pop(0), "fake", 1, 10)

    async def execute(self, actions, snapshot, turn_id):
        return await self.executor.run(actions, snapshot, turn_id)

    async def _send(self, request):
        self.sent.append(dict(request.args))
        if request.args.get("confirm") is True:
            data = {"summary": f"Отправил личности задание ({len(TASK)} знаков).", "chars": len(TASK)}
            self.executor.on_event(OwnerEvent(request.turn_id, "done", None, data))
            return
        data = {"question": QUESTION, "task": TASK, "chars": len(TASK), "outcome": "asked", "summary": QUESTION}
        self.executor.on_event(OwnerEvent(request.turn_id, "rejected", "needs_task_confirmation", data))

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def intent(self, turn_id, epoch, kind):
        pass


@pytest.fixture
def host():
    base = TaskBase([Command(actions=(ToolCall("personality_task", {"task": TASK}),))])
    ports = ot.OperatorPorts(base, log=lambda _line: None)
    base.on_late = ports.late
    engine = TurnEngine(Session(ot.OPERATOR, clock=time.time), ports, system_prompt="ТАРС")
    made = ot.OperatorHost(engine, ports, base.executor, log=lambda _line: None)
    made.base = base
    yield made
    made.shutdown()


@pytest.mark.parametrize("transport, expected", [
    ("quest", SOURCE_OPERATOR), ("", SOURCE_OPERATOR), ("telegram", SOURCE_TELEGRAM),
])
def test_the_helmet_is_the_operator_for_the_engine(transport, expected):
    assert ot.address_source(transport) == expected


def test_yes_from_the_helmet_sends_the_task_without_the_model(host):
    asked = host.run_payload({"text": "тарс, выдай задание личности", "source": "quest", "request_id": "q:1"})
    assert asked["tool_calls"][0]["reason"] == "needs_task_confirmation"
    assert host.base.sent == [{"task": TASK}]

    sent = host.run_payload({"text": "да отправляй", "source": "quest", "request_id": "q:2"})

    assert host.base.llm_calls == 1, "ответ на вопрос тула решает код: модель второй раз не зовётся"
    assert host.base.sent[-1] == {"task": TASK, "confirm": True}
    assert sent["ok"] is True and sent["tool_calls"][0]["status"] == "done"

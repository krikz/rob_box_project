"""Порт «знает ли робот такую пьесу» (#3609): вопрос процесса диалога к процессу музыки, пока ход ждёт в потоке."""

from __future__ import annotations

import asyncio
import threading
from types import SimpleNamespace

import pytest
from rob_box_dialog.knowledge import KNOWN_INTENT
from rob_box_llm.provider import ToolResult

from rob_box_voice.core import known_piece_port as port


class _Tools:
    """Исполнитель тулов ноды: помнит вопросы, отвечает ``answer`` (исключение — бросает) через ``delay`` секунд."""

    def __init__(self, answer, delay=0.0):
        self.answer, self.delay = answer, delay
        self.calls, self.cancelled = [], threading.Event()

    async def execute_owned(self, call):
        self.calls.append((call.name, dict(call.arguments)))
        try:
            await asyncio.sleep(self.delay)
        except asyncio.CancelledError:
            self.cancelled.set()
            raise
        if isinstance(self.answer, Exception):
            raise self.answer
        return self.answer


@pytest.fixture
def loop():
    """Петля ноды — в своём потоке, как на роботе: порт ждёт ответа из потока исполнителя."""
    running = asyncio.new_event_loop()
    thread = threading.Thread(target=running.run_forever, daemon=True)
    thread.start()
    yield running
    running.call_soon_threadsafe(running.stop)
    thread.join(5)
    running.close()


def _node(loop, answer, delay=0.0):
    warnings = []
    node = SimpleNamespace(_tool_executor=_Tools(answer, delay), _loop=loop,
                           get_logger=lambda: SimpleNamespace(warning=warnings.append))
    return node, warnings


def _answer(data, is_error=False):
    return ToolResult(tool_call_id="known-piece", content="", data=data, is_error=is_error)


@pytest.mark.parametrize("known", [True, False])
def test_the_answer_of_the_music_process_is_the_answer(loop, known):
    node, warnings = _node(loop, _answer({"ok": True, "known": known}))
    assert port.robot_knows(node, "сыграй калинку") is known
    assert node._tool_executor.calls == [("request_music", {"intent": KNOWN_INTENT, "text": "сыграй калинку"})]
    assert warnings == []


def test_a_refused_question_is_no(loop):
    """Тул отказал или процесс музыки старый и такого вопроса не знает: пьесу выберет модель."""
    node, _warnings = _node(loop, _answer(None, is_error=True))
    assert port.robot_knows(node, "сыграй калинку") is False


def test_a_transport_failure_does_not_break_the_turn(loop):
    node, warnings = _node(loop, RuntimeError("шина молчит"))
    assert port.robot_knows(node, "сыграй калинку") is False
    assert len(warnings) == 1 and "[named]" in warnings[0] and "шина молчит" in warnings[0]


def test_the_turn_does_not_wait_longer_than_the_deadline(loop, monkeypatch):
    monkeypatch.setattr(port, "KNOWN_WAIT_S", 0.05)
    node, warnings = _node(loop, _answer({"ok": True, "known": True}), delay=30.0)
    assert port.robot_knows(node, "сыграй калинку") is False
    assert node._tool_executor.cancelled.wait(5), "опоздавший вопрос снят"
    assert len(warnings) == 1 and "TimeoutError" in warnings[0]

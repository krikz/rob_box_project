"""Дела на потом в ``dialog_node`` (ADR-0182): срок подошёл - ход робота или чата, а что запланировано, модель видит в снимке."""

from __future__ import annotations

import sys
import types

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub

M = install_dialog_msgs_stub()
try:  # настоящий rosidl-пакет (CI) или заглушка сервиса DialogControl (Windows)
    import rob_box_dialog_msgs.srv  # noqa: F401
except ImportError:

    class _Request:
        ACTION_HOLD, ACTION_RESUME, ACTION_RESET = 0, 1, 2

        def __init__(self, action=0, set_by="", ttl_s=0.0):
            self.action, self.set_by, self.ttl_s = action, set_by, ttl_s

    _srv = types.ModuleType("rob_box_dialog_msgs.srv")
    _srv.DialogControl = type("DialogControl", (), {"Request": _Request, "Response": lambda: types.SimpleNamespace()})
    sys.modules["rob_box_dialog_msgs.srv"] = _srv
    sys.modules["rob_box_dialog_msgs"].srv = _srv

import asyncio  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

from rob_box_dialog.command import parse  # noqa: E402
from rob_box_dialog.later import Due, Later  # noqa: E402
from rob_box_dialog_host.command_bridge import CommandResponse, for_turn  # noqa: E402
from rob_box_llm.provider import ToolResult  # noqa: E402
from rob_box_voice import dialog_node as dn  # noqa: E402
from rob_box_voice.core import registry_feeds  # noqa: E402

KETTLE = Due("remind", "выключить чайник", "Напоминаю: выключить чайник.")
JOKE = Due("act", "расскажи анекдот", asked_at="19:40")
MUSIC = Due("act", "включи музыку", chat="telegram:42", asked_at="19:40")


class _LLM:
    """Отвечает по очереди; ``hang`` - думает, пока ход не отменят."""

    answered_by = "deepseek"

    def __init__(self, *answers, hang=False):
        self.answers, self.hang, self.asked, self.started = list(answers), hang, [], threading.Event()

    async def complete(self, messages, tools=(), settings=None):
        self.asked.append(messages[-1].content if hasattr(messages[-1], "content") else messages[-1]["content"])
        self.started.set()
        if self.hang:
            await asyncio.sleep(60)
        return CommandResponse(command=for_turn(parse(self.answers.pop(0))))


class _Tools:
    """Что вызвали и в каком контексте хода: его скрытые аргументы получают тулы."""

    def __init__(self):
        self.calls = []

    async def execute(self, call):
        self.calls.append((call.name, {key: dn.tool_turn_context().get(key) for key in ("heard_text", "chat")}))
        return ToolResult(tool_call_id=call.id, content="ok", data={"status": "done"})


async def _no_wait(_seconds):
    await asyncio.sleep(0)


@pytest.fixture()
def robot(monkeypatch):
    """Нода с моделью: ``robot(voice=..., chat=...)``; напоминание повторяется сразу, а не через полминуты."""
    made = []

    def make(voice=None, chat=None):
        voice, chat, tools = voice or _LLM(), chat or _LLM(), _Tools()
        monkeypatch.setattr(dn, "build_llm", lambda node, counter, agent="personality": (chat, "Чат.") if agent == "telegram" else (voice, "Робот."))
        monkeypatch.setattr(dn, "build_tools", lambda node: tools)
        monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: tools)
        node = dn.DialogNode()
        stamp = type(M.TurnEvent().stamp)(sec=1, nanosec=0)
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))
        node._later._sleep, node.test_tools = _no_wait, tools
        made.append(node)
        return node

    yield make
    for node in made:
        node.shutdown()


def _due(node, due):
    dn.on_later(node, types.SimpleNamespace(data=due.wire()))


def _published(node, topic):
    return [call.args[0] for name, pub in node._publishers if name == topic for call in pub.publish.call_args_list]


def _until(condition, what):
    deadline = time.monotonic() + 10.0
    while not condition():
        assert time.monotonic() < deadline, f"не дождались: {what}"
        time.sleep(0.01)


def _said(node):
    return [message.text for message in _published(node, "/voice/speech/request")]


def _hear(node, text):
    message = M.Utterance()
    message.text, message.source, message.utterance_id = text, "respeaker", "u1"
    node._on_utterance(message)


def test_the_reminder_is_said_by_the_code_and_once_more_if_nobody_answered(robot):
    node = robot()
    _due(node, KETTLE)
    _until(lambda: len(_said(node)) == 2, "повтор напоминания")
    assert _said(node) == [KETTLE.say] * 2


def test_the_request_goes_to_the_model_and_its_tools_see_the_words(robot):
    llm = _LLM({"speech": "Лови.", "actions": [{"tool": "play_animation", "args": {"animation": "happy"}}]})
    node = robot(voice=llm)
    _due(node, JOKE)
    _until(lambda: node.test_tools.calls, "тул отложенной просьбы")
    assert node.test_tools.calls == [("play_animation", {"heard_text": "расскажи анекдот", "chat": None})]
    assert "расскажи анекдот" in llm.asked[0] and "19:40" in llm.asked[0]


def test_what_was_asked_in_the_chat_is_done_in_the_chat(robot):
    node = robot(chat=_LLM({"speech": "Включаю.", "actions": [{"tool": "play_animation", "args": {"animation": "happy"}}]}))
    _due(node, MUSIC)
    _until(lambda: node.test_tools.calls, "тул просьбы из чата")
    _until(lambda: [m for m in _published(node, "/dialog/output") if m.kind == "turn_end"], "конец хода: гаснет индикатор чата")
    assert "Включаю." in [m.text for m in _published(node, "/dialog/output")]
    assert node.test_tools.calls[0][1] == {"heard_text": "включи музыку", "chat": "telegram:42"} and _said(node) == []


def test_the_stop_breaks_the_turn_of_the_request(robot):
    """«Через пять минут поезжай в столовую», модель думает, а человек говорит «стой»: поездки не будет."""
    llm = _LLM(hang=True)
    node = robot(voice=llm)
    _due(node, JOKE)
    assert llm.started.wait(10)
    _hear(node, "Робот, стой")
    node.last_turn.result(timeout=10)
    assert len(llm.asked) == 1 and node.test_tools.calls == []


def test_the_button_stop_of_the_chat_breaks_it_too(robot):
    llm = _LLM(hang=True)
    node = robot(chat=llm)
    _due(node, MUSIC)
    assert llm.started.wait(10)
    dn.on_chat_stop(node, types.SimpleNamespace(data="telegram:42"))
    _until(lambda: [m for m in _published(node, "/dialog/output") if m.kind == "turn_end"], "конец отменённого хода")
    assert node.test_tools.calls == []


def test_the_model_knows_what_is_planned(robot):
    llm = _LLM({"speech": "Хорошо."})
    node = robot(voice=llm)
    book = Later("", tell=lambda deeds: registry_feeds.feeder(node._later_plan)(types.SimpleNamespace(data=deeds)))
    book.call({"do": "act", "when": "каждые 10 минут", "what": "объезжай этаж", "promise": "буду объезжать этаж"})
    _hear(node, "Робот, я передумал")
    node.last_turn.result(timeout=10)
    assert "каждые десять минут буду объезжать этаж" in llm.asked[0]


def test_the_request_of_the_checks_does_not_wait_for_the_battle_mode(robot):
    """Со стенда просили поехать, робот был занят, а стенд выключили: настоящий робот этого не сделает."""
    llm = _LLM({"speech": "Лови."})
    node = robot(voice=llm)
    node._later._moving = lambda: True
    _due(node, JOKE)
    _until(lambda: node._later._waiting, "просьба ждёт робота")
    node._apply_e2e_mode(False)
    _until(lambda: not node._later._waiting, "ждать перестали")
    assert llm.asked == [] and _said(node) == []


def test_a_broken_event_starts_nothing(robot):
    node = robot()
    dn.on_later(node, types.SimpleNamespace(data="не JSON"))
    assert _said(node) == []

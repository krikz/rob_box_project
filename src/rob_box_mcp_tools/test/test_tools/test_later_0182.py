"""Тул ``later`` (ADR-0182): дела на потом ставит ядро, а тул носит их диалогу - сам список и дело, чей срок подошёл.

Без ROS: темы - на записывающих издателях, часы - свои.
"""

import ast
import importlib.util
import inspect
import json
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_core.tool_catalog import get_tool
from rob_box_dialog.later import Later, heard
from rob_box_dialog.later_deed import LocalClock
from rob_box_dialog.later_wait import Seen
from rob_box_dialog_host import later_registry, later_turns, meet_watch, people_registry
from rob_box_nav_common import people_pose

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
KETTLE = {"do": "remind", "when": "через 10 минут", "what": "выключить чайник"}


class _String:
    data = ""


class _Topic:
    """Издатель: что ушло и слушает ли кто-нибудь."""

    def __init__(self):
        self.sent, self.listeners = [], 1

    def publish(self, message):
        self.sent.append(message.data)

    def get_subscription_count(self):
        return self.listeners


class _Node:
    """Узел ``mcp_server``: по издателю на тему; ``heard`` - колбэки подписок."""

    def __init__(self):
        self.topics, self.heard, self.published = {}, {}, set()

    def create_publisher(self, _type, topic, _qos):
        return self.topics.setdefault(topic, _Topic())

    def create_subscription(self, _type, topic, callback, _qos):
        self.heard[topic] = lambda data: callback(types.SimpleNamespace(data=data))
        return topic

    def destroy_subscription(self, topic):
        del self.heard[topic]

    def count_publishers(self, topic):
        return int(topic in self.published)

    def get_logger(self):
        return MagicMock()


@pytest.fixture
def module(monkeypatch):
    messages = types.ModuleType("std_msgs.msg")
    messages.String = _String
    for name, stub in (("std_msgs", MagicMock()), ("std_msgs.msg", messages), ("rclpy", MagicMock()), ("rclpy.qos", MagicMock())):
        monkeypatch.setitem(sys.modules, name, stub)
    package = types.ModuleType("rob_box_mcp_tools.tools")
    package.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", package)
    spec = importlib.util.spec_from_file_location("rob_box_mcp_tools.tools.later", _PKG / "tools" / "later.py")
    loaded = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, loaded)
    spec.loader.exec_module(loaded)
    return loaded


@pytest.fixture
def robot(module):
    """Узел с тулом: часы идут, только когда их толкнут."""
    node = _Node()
    tool = module.LaterTool(node)
    tool.now = 1_798_389_600.0
    tool.book = Later("", lambda: tool.now, steady=lambda: tool.now, tell=tool._tell, people=tool.people.names)
    tool.listen()
    return node, tool


@pytest.mark.unit
def test_the_dialog_gets_the_list_at_once_and_after_every_change(module, robot):
    node, tool = robot
    lists = node.topics[later_registry.TOPIC].sent
    assert lists[-1] == "[]", "перезапущенный диалог не должен помнить старое"
    reply = tool.execute(**KETTLE, chat="telegram:7", known_speaker_name="Маша")
    assert reply.success and reply.message == "Напомню через десять минут: выключить чайник."
    [deed] = json.loads(lists[-1])
    assert (deed["text"], deed["chat"], deed["who"]) == ("выключить чайник", "telegram:7", "Маша")
    tool.execute(do="cancel", heard_text="отмени напоминание", chat="telegram:7")
    assert lists[-1] == "[]"


@pytest.mark.unit
def test_the_deed_goes_to_the_dialog_in_time(robot):
    node, tool = robot
    assert tool.tick_s <= 1, "часы узла (_attach_later) смотрят на срок каждую секунду"
    tool.execute(**KETTLE)
    tool.tick()
    events = node.topics[later_turns.TOPIC]
    assert events.sent == []
    tool.now += 600
    tool.tick()
    assert [heard(line).say for line in events.sent] == ["Напоминаю: выключить чайник."]
    assert json.loads(node.topics[later_registry.TOPIC].sent[-1]) == []


@pytest.mark.unit
def test_the_deed_waits_for_the_dialog_that_restarts(robot):
    node, tool = robot
    tool.execute(**KETTLE)
    tool.tick()
    events = node.topics[later_turns.TOPIC]
    tool.now, events.listeners = tool.now + 600, 0
    tool.tick()
    assert events.sent == [] and tool.book.items
    events.listeners = 1
    tool.tick()
    assert len(events.sent) == 1


@pytest.mark.unit
def test_on_the_wire_the_robot_says_why_it_does_not_go(module):
    tool = module.LaterTool(_Node(), charging=lambda: True)
    reply = tool.execute(do="act", when="через 5 минут", what="поезжай в столовую", promise="поеду в столовую")
    assert reply.message == "Через пять минут поеду в столовую. Только отключи провод: я на зарядке."


@pytest.mark.unit
def test_the_deeds_of_the_checks_do_not_go_to_the_battle(robot):
    """Стенд и e2e на настоящем роботе: их «каждые десять минут объезжай этаж» кончается вместе с ними."""
    node, tool = robot
    tool.execute(**KETTLE)
    tool.trial(True)
    tool.execute(do="act", when="каждые 10 минут", what="объезжай этаж", promise="буду объезжать этаж")
    lists = node.topics[later_registry.TOPIC].sent
    assert [deed["text"] for deed in json.loads(lists[-1])] == ["объезжай этаж"], "диалог видит дела проверок"
    tool.trial(False)
    assert [deed["text"] for deed in json.loads(lists[-1])] == ["выключить чайник"]


PEOPLE = json.dumps({"version": 1, "people": [{"name": "Маша", "aliases": []}]}, ensure_ascii=False)
DINNER = {"do": "remind", "when": "когда придёт Маша", "what": "ужин в холодильнике"}


@pytest.mark.unit
def test_the_one_who_came_is_told_what_was_asked(robot):
    """Диалог увидел Машу - дело уходит ему же; второй раз о ней - уже нечего."""
    node, tool = robot
    node.heard[people_registry.TOPIC](PEOPLE)
    assert tool.execute(**DINNER).message == "Когда придёт Маша, передам: ужин в холодильнике."
    for _ in range(2):
        node.heard[meet_watch.TOPIC](Seen("Маша", (), 600.0, 1.0).wire())
    assert [heard(line).say for line in node.topics[later_turns.TOPIC].sent] == ["Маша, просили передать: ужин в холодильнике."]


@pytest.mark.unit
def test_the_word_is_kept_and_the_chat_is_told_that_it_was_said(robot):
    """Условное слово узнаёт диалог; тулу он говорит о нём, только если ответа ждут в чате."""
    node, tool = robot
    said = tool.execute(do="act", when="когда кто-нибудь скажет «пожар»", what="пришли фото", promise="пришлю фото", chat="telegram:7")
    assert said.message == "Когда услышу «пожар», пришлю фото. Помню, пока не отменишь."
    for _ in range(2):
        node.heard[meet_watch.TOPIC](Seen("*said пожар").wire())
    dues = [heard(line) for line in node.topics[later_turns.TOPIC].sent]
    assert [(due.chat, due.text, due.here) for due in dues] == [("telegram:7", "пришли фото", "Сказали «пожар».")] * 2


@pytest.mark.unit
def test_a_stranger_and_a_broken_line_are_not_masha(robot):
    node, tool = robot
    node.heard[people_registry.TOPIC](PEOPLE)
    assert "в лицо я этого человека пока не знаю" in tool.execute(**{**DINNER, "when": "когда встретишь Степаныча"}).message
    for line in (Seen("Маша", (), 600.0, 1.0).wire(), "", "не JSON", "{}"):
        node.heard[meet_watch.TOPIC](line)
    assert later_turns.TOPIC not in node.topics and len(tool.book.items) == 1


@pytest.mark.unit
def test_the_plug_is_watched_by_the_tool_itself(module):
    """«Когда отключу провод, поезжай в столовую»: диалог о проводе не знает, вольты - здесь, в ``mcp_server``."""
    node, on, now = _Node(), [None], [1_798_389_600.0]
    tool = module.LaterTool(node, charging=lambda: on[0], playing=lambda: None)
    tool.book._time, tool.book._own._clock = LocalClock(lambda: now[0], steady=lambda: now[0]), lambda: now[0]

    def wait(seconds):
        for _ in range(seconds):
            now[0] += 1
            tool.tick()

    wait(2)
    on[0] = True
    wait(2)
    reply = tool.execute(do="act", when="когда отключу провод", what="поезжай в столовую", promise="поеду в столовую")
    assert reply.message.startswith("Когда отключишь провод, поеду в столовую.")
    wait(10)
    events = node.topics[later_turns.TOPIC]
    assert events.sent == [], "провод на месте"
    on[0] = False
    wait(5)
    [due] = [heard(line) for line in events.sent]
    assert (due.text, due.met, due.here) == ("поезжай в столовую", "*unplugged", "Провод отключили.")


@pytest.mark.unit
def test_the_bark_is_waited_for_only_while_the_ear_is_on(module):
    """«Когда залает собака, скажи»: ухо выключено - честный отказ, а не обещание, которого робот не сдержит."""
    node, on = _Node(), [False]
    tool = module.LaterTool(node, hears=lambda: on[0])
    tool.listen()
    bark = {"do": "remind", "when": "когда залает собака", "what": "сказать", "chat": "telegram:7"}
    reply = tool.execute(**bark)
    assert (reply.success, reply.error) == (False, "later_deaf") and reply.message.startswith("Звуков я сейчас не различаю")
    on[0] = True
    assert tool.execute(**bark).message == "Когда залает собака, напишу сюда."
    node.heard[meet_watch.TOPIC](Seen("*bark", (), 600.0, 0.0).wire())
    [due] = [heard(line) for line in node.topics[later_turns.TOPIC].sent]
    assert (due.chat, due.say) == ("telegram:7", "Слышу лай. Сообщаю, как просили.")


@pytest.mark.unit
def test_the_raised_hand_is_waited_for_only_while_the_pose_is_on(module):
    """«Когда подниму руку, подъезжай» (#7602): на людей тул смотрит сам и только пока такое дело есть."""
    node = _Node()
    tool = module.LaterTool(node)
    tool.listen()
    come = {"do": "act", "when": "когда подниму руку", "what": "подъедь ко мне", "promise": "подъеду к тебе"}
    reply = tool.execute(**come)
    assert (reply.success, reply.error) == (False, "later_blind") and reply.message.startswith("Рук я сейчас не различаю")
    node.published.add(people_pose.TOPIC)
    assert tool.execute(**come).message.startswith("Когда поднимешь руку выше головы, подъеду к тебе.")
    tool.tick()
    assert people_pose.TOPIC in node.heard
    node.heard[meet_watch.TOPIC](Seen("*hand_up", (), 600.0, 0.0, place=0.4).wire())
    [due] = [heard(line) for line in node.topics[later_turns.TOPIC].sent]
    assert (due.text, due.here) == ("подъедь ко мне", "Вижу поднятую руку.")
    tool.tick()
    assert people_pose.TOPIC not in node.heard, "дождался - больше не смотрит"


@pytest.mark.unit
def test_a_refusal_is_a_phrase_not_an_error(robot):
    _, tool = robot
    reply = tool.execute(do="act", when="когда Маша уснёт", what="выключи музыку", promise="выключу музыку")
    assert (reply.success, reply.error) == (False, "later_event") and reply.data["summary"].startswith("Такого я не замечу")


@pytest.mark.unit
def test_the_words_for_the_model_are_the_same_in_the_core(module):
    """Каталог ядра без каталога робота - на стендах и у других продуктов: описание одно."""
    tool, core = module.LaterTool(), get_tool("later")
    assert tool.description == core.description
    assert [parameter.name for parameter in tool.parameters] == list(core.parameters["properties"])
    assert tool.parameters[0].enum == core.parameters["properties"]["do"]["enum"]


@pytest.mark.unit
def test_the_hidden_words_of_the_turn_reach_the_tool(module):
    """Чат, голос и слова человека даёт ход, а не модель: имена - те, что ждёт ``execute``."""
    adapter = ast.parse((_PKG / "llm_adapter.py").read_text(encoding="utf-8"))
    [table] = [node.value for node in adapter.body if isinstance(node, ast.AnnAssign) and node.target.id == "TURN_CONTEXT_ARGS"]
    hidden = set(ast.literal_eval(table)["later"])
    assert hidden == {"chat", "heard_text", "known_speaker_name"} <= set(inspect.signature(module.LaterTool.execute).parameters)

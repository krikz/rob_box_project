"""Тул ``personality_task`` (#5917): задание личности от ТАРС — вопрос без ``confirm``, отправка репликой оператора.

Слово владельца 15.12.2026: оператор далеко от робота и говорит только с ТАРС; ТАРС составляет подробное задание,
личность строит план. Без ``confirm`` тул ничего не шлёт (вопрос и черновик для экрана ТАРС 2), «да, отправляй»
исполняет код ядра тем же вызовом с ``confirm``.
"""

import ast
import sys
import types
from pathlib import Path

import pytest

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:  # пакет tools тянет rclpy (навигация): без ROS - заглушки только на время импорта
    from rob_box_mcp_tools.tools import personality_task as pt
    from rob_box_mcp_tools.tools.personality_task import PersonalityTaskTool
_ros_stubs = _ros.fixture()

PKG = Path(__file__).resolve().parents[1]
TASK = "Проедь кабинеты 101, 102 и 103.\n  В каждом пошути   свежей шуткой и спроси, понравилось ли."


class _Utterance:
    SOURCE_OPERATOR = "operator"

    def __init__(self):
        self.text, self.source, self.provider = "", "", ""


class _Publisher:
    def __init__(self, fail=False):
        self.sent, self.fail = [], fail

    def publish(self, msg):
        if self.fail:
            raise RuntimeError("нет транспорта")
        self.sent.append(msg)


@pytest.fixture
def tool(monkeypatch):
    msgs = types.ModuleType("rob_box_dialog_msgs.msg")
    msgs.Utterance = _Utterance
    monkeypatch.setitem(sys.modules, "rob_box_dialog_msgs", types.ModuleType("rob_box_dialog_msgs"))
    monkeypatch.setitem(sys.modules, "rob_box_dialog_msgs.msg", msgs)
    publisher = _Publisher()
    seen = {}

    def shared(node, msg_type, topic, qos):
        seen.update(topic=topic, msg_type=msg_type)
        return publisher

    monkeypatch.setattr(pt, "shared_publisher", shared)
    made = PersonalityTaskTool(node=None)
    made.publisher, made.seen = publisher, seen
    return made


def test_without_confirm_the_tool_asks_and_sends_nothing(tool):
    result = tool.execute(task=TASK)
    assert not result.success and result.data["reason"] == pt.NEEDS_CONFIRMATION == "needs_task_confirmation"
    assert result.data["question"].startswith("Отправляю личности задание: «Проедь кабинеты 101")
    assert result.data["question"].endswith("? Скажи «да, отправляй».")
    assert result.data["task"] == "Проедь кабинеты 101, 102 и 103.\nВ каждом пошути свежей шуткой и спроси, понравилось ли."
    assert tool.publisher.sent == []


def test_confirmed_task_goes_to_the_personality_as_an_operator_utterance(tool):
    result = tool.execute(task=TASK, confirm=True)
    assert result.success and result.data["status"] == "done"
    [msg] = tool.publisher.sent
    assert tool.seen["topic"] == "/voice/stt/utterance"
    assert msg.source == "operator" and msg.provider == "tars"
    assert msg.text.startswith(pt.PREFIX) and "свежей шуткой" in msg.text
    assert result.data["summary"] == pt.sent_text(result.data["task"])
    assert result.data["chars"] == len(result.data["task"])


@pytest.mark.parametrize("chars, said", [
    (71, "Отправил личности задание (71 знак)."),
    (72, "Отправил личности задание (72 знака)."),
    (75, "Отправил личности задание (75 знаков)."),
    (11, "Отправил личности задание (11 знаков)."),
    (112, "Отправил личности задание (112 знаков)."),
    (121, "Отправил личности задание (121 знак)."),
])
def test_the_sent_phrase_agrees_the_number(chars, said):
    """Живой ход 16.12.2026 08:40Z: в шлем прозвучало «Отправил личности задание (71 знаков).» - без согласования."""
    assert pt.sent_text("я" * chars) == said


def test_confirm_as_a_string_from_the_transport_counts(tool):
    assert tool.execute(task=TASK, confirm="true").success
    assert not tool.execute(task=TASK, confirm="yes").success, "только true - подтверждение"


def test_empty_task_is_refused(tool):
    result = tool.execute(task="   \n  ", confirm=True)
    assert not result.success and result.data["reason"] == pt.TASK_EMPTY and tool.publisher.sent == []


def test_a_long_task_is_cut_and_the_question_is_short(tool):
    result = tool.execute(task="а" * (pt.TASK_MAX + 500))
    assert len(result.data["task"]) == pt.TASK_MAX and result.data["task"].endswith("…")
    assert len(result.data["question"]) < pt.PREVIEW_MAX + 60


def test_a_transport_failure_is_an_honest_refusal(tool):
    tool.publisher.fail = True
    result = tool.execute(task=TASK, confirm=True)
    assert not result.success and result.data["reason"] == pt.PUBLISH_FAILED


def test_the_tool_is_the_operators_and_the_chats():
    """ТАРС и агент чата Telegram (17.12.2026 15:40-15:44Z: владелец восемь раз просил агента чата «передай это
    личности», канала не было); сама личность заданий себе не ставит."""
    made = PersonalityTaskTool(node=None)
    assert made.name == "personality_task" and made.slice == "operator.speech"
    assert made.operator_visible and made.telegram_visible and not made.llm_visible


def test_the_server_registers_the_tool_and_the_slice_lists_it():
    tree = ast.parse((PKG / "rob_box_mcp_tools" / "mcp_server.py").read_text(encoding="utf-8"))
    registered = {ast.unparse(n.args[0].func) for n in ast.walk(tree) if isinstance(n, ast.Call)
                  and getattr(n.func, "attr", "") == "register" and n.args and isinstance(n.args[0], ast.Call)}
    assert "PersonalityTaskTool" in registered
    policy = (PKG / "rob_box_mcp_tools" / "data" / "slice_policy.yaml").read_text(encoding="utf-8")
    speech = policy.split("  operator.speech:", 1)[1].split("\n\n", 1)[0]
    assert "- personality_task" in speech
    chat = policy.split("  telegram:", 1)[1].split("\n\n", 1)[0]
    assert "- personality_task" in chat, "агент чата вызывает тул своим срезом telegram, без operator.speech"


def test_the_description_says_the_personality_speaks_for_itself():
    """Ночная проверка 16.12.2026 00:40Z: ТАРС написал личности «поздоровайся: „Здравствуйте! Я ТАРС…“» - исполняет
    задание личность со своим именем и голосом (слово владельца в TG 06:04Z). Описание это говорит; имён продукта в
    нём нет - их знает профиль робота, не тул."""
    made = PersonalityTaskTool(node=None)
    task_param = next(param for param in made.parameters if param.name == "task")
    # «роль оператора» (16.12.2026): роль персонажа («стань котом Бегемотом») описание просит описать, а свою - нет
    assert "своим именем и голосом" in made.description
    assert "своё имя и свою роль оператора ей не вкладывай" in made.description
    assert "без твоего имени" in task_param.description
    for name in ("ТАРС", "РОББОКС"):
        assert name not in made.description and name not in task_param.description


# --- уточнение к отправленному заданию (amend): стенд 16.12.2026 - пять «да, отправляй» за сеанс -----------------------


class _Clock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


@pytest.fixture
def timed(tool):
    tool._clock = _Clock()
    return tool


def test_an_amendment_after_a_sent_task_goes_at_once_without_a_question(timed):
    assert timed.execute(task=TASK, confirm=True).success
    timed._clock.now += 600
    result = timed.execute(task="Пусть ещё похвастается хвостом в каждом кабинете.", amend=True)
    assert result.success and result.data["amend"] is True
    sent = timed.publisher.sent[-1]
    assert sent.text == pt.AMEND_PREFIX + "Пусть ещё похвастается хвостом в каждом кабинете." and sent.source == "operator"
    assert result.data["summary"] == "Отправил личности уточнение к заданию (49 знаков)."


@pytest.mark.parametrize("before", [None, "long ago"])
def test_without_a_recent_task_an_amendment_is_a_draft_with_the_question(timed, before):
    if before:
        timed.execute(task=TASK, confirm=True)
        timed._clock.now += pt.AMEND_WINDOW_S + 1
    sent_before = len(timed.publisher.sent)
    result = timed.execute(task="Пусть ещё споёт.", amend=True)
    assert not result.success and result.data["reason"] == pt.NEEDS_CONFIRMATION
    assert len(timed.publisher.sent) == sent_before


def test_a_long_amendment_is_a_new_task_draft(timed):
    timed.execute(task=TASK, confirm=True)
    result = timed.execute(task="я" * (pt.AMEND_MAX + 1), amend=True)
    assert not result.success and result.data["reason"] == pt.NEEDS_CONFIRMATION


def test_an_amendment_does_not_extend_its_own_window(timed):
    """Окно уточнений считается от задания целиком: цепочка уточнений не держит его вечно."""
    timed.execute(task=TASK, confirm=True)
    timed._clock.now += pt.AMEND_WINDOW_S - 10
    assert timed.execute(task="Добавь шутку.", amend=True).success
    timed._clock.now += 20
    assert not timed.execute(task="И ещё одну.", amend=True).success


def test_amend_as_a_string_from_the_transport_counts(timed):
    timed.execute(task=TASK, confirm=True)
    assert timed.execute(task="Добавь шутку.", amend="true").success

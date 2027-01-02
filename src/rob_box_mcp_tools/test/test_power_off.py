"""«Робот, выключайся» - тул ``power_off`` (#5396): вопрос, просьба агенту здоровья, прощание, отказы.

Агент подменён: тул отвечает за слова и за то, что робот встанет. Как гаснут платы - ``test_board_power.py``.
"""

from __future__ import annotations

import http.server
import json
import threading
from pathlib import Path

import pytest
import yaml

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.owners import owner_of
from rob_box_mcp_tools.slice_authority import load_default_authority

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:  # пакет tools тянет rclpy (навигация): без ROS - заглушки только на время импорта
    from rob_box_mcp_tools.tools import power
_ros_stubs = _ros.fixture()

REPO = Path(__file__).resolve().parents[3]
ALL_OFF = {"off": ["main", "sound", "vision"], "silent": [], "after_s": 12.0}


class Agent:
    """Агент здоровья: помнит просьбы, отвечает заданным кодом и телом."""

    def __init__(self, status=200, answer=ALL_OFF):
        self.status, self.answer, self.asked = status, answer, []

    def __call__(self, ask):
        self.asked.append(ask)
        return self.status, self.answer


def tool_with(agent):
    """Тул и событие «движение остановлено»."""
    stopped = threading.Event()
    return power.PowerOffTool(None, stop=stopped.set, ask=agent), stopped


def test_without_yes_the_tool_only_asks():
    agent = Agent()
    tool, stopped = tool_with(agent)
    for args in ({}, {"confirm": False}, {"confirm": "false"}, {"confirm": None}):
        result = tool.execute(**args)
        assert not result.success and result.data["reason"] == power.NEEDS_CONFIRMATION
        assert result.data["question"] == power.QUESTION and "только кнопка" in power.QUESTION
    assert agent.asked == [] and not stopped.is_set()


def test_yes_stops_the_robot_and_switches_the_boards_off():
    agent = Agent()
    tool, stopped = tool_with(agent)
    result = tool.execute(confirm=True)
    assert result.success and result.data["summary"] == power.BYE
    assert agent.asked == [{"reason": power.WHO_ASKED, "after_s": power.AFTER_S}]
    assert stopped.wait(2.0), "на ходу робот не гаснет: сначала встаёт"


def test_the_robot_with_a_power_board_says_how_to_switch_it_on_again():
    """Питание робот снял сам, а кнопка осталась нажатой: включать её надо в два нажатия."""
    tool, _ = tool_with(Agent(answer={**ALL_OFF, "cut": True}))
    data = tool.execute(confirm=True).data
    assert data["cut"] is True and data["summary"] == power.BYE_CUT
    assert "сниму сам" in power.BYE_CUT and "отожми" in power.BYE_CUT
    assert tool_with(Agent())[0].execute(confirm=True).data["cut"] is False, "агент старой сборки поля не знает"


@pytest.mark.parametrize("silent, words", [
    (["vision"], "плата зрения не отвечает, её погасит только кнопка питания"),
    (["main", "vision"], "главная плата и плата зрения не отвечают, их погасит только кнопка питания"),
])
def test_a_board_that_stays_on_is_named(silent, words):
    tool, _ = tool_with(Agent(answer={**ALL_OFF, "silent": silent}))
    assert words in tool.execute(confirm=True).data["summary"]


@pytest.mark.parametrize("status, answer, words", [
    (409, {"refuse": "hil"}, power.REFUSALS["hil"]),
    (409, {"refuse": "новая причина"}, power.AGENT_SILENT),
    (404, {"error": "not found"}, power.AGENT_SILENT),
    (0, {}, power.AGENT_SILENT),
])
def test_a_refusal_keeps_the_robot_on_and_says_why(status, answer, words):
    tool, stopped = tool_with(Agent(status, answer))
    result = tool.execute(confirm=True)
    assert not result.success and result.data["reason"] == power.POWER_OFF_FAILED
    assert result.data["summary"] == words and not stopped.is_set()


def test_the_request_goes_over_http_and_refusals_are_read():
    """Настоящий HTTP: код 200, отказ 409 с причиной и агент, которого нет."""
    answers = [(200, ALL_OFF), (409, {"refuse": "hil"})]
    seen = []

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_POST(self):  # noqa: N802 - имя задаёт http.server
            seen.append((self.path, json.loads(self.rfile.read(int(self.headers["Content-Length"])))))
            status, answer = answers.pop(0)
            body = json.dumps(answer).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{server.server_address[1]}/power_off"
    try:
        assert power.ask_agent({"after_s": 1}, url) == (200, ALL_OFF)
        assert power.ask_agent({"after_s": 1}, url) == (409, {"refuse": "hil"})
    finally:
        server.shutdown()
        server.server_close()
    assert seen == [("/power_off", {"after_s": 1})] * 2
    assert power.ask_agent({}, url) == (0, {}), "агента нет"


def test_the_core_knows_the_question_and_the_refusal():
    """Ключи тула и ядра - одни: иначе «да» некому исполнить, а отказ прозвучит как «Не вышло.»."""
    question = kn.TOOL_QUESTIONS[("power_off", power.NEEDS_CONFIRMATION)]
    assert dict(question.confirm) == {"confirm": True}
    summary = "Не выключаюсь."
    assert phrases.text(f"local.rejected.{power.POWER_OFF_FAILED}", summary=summary) == summary


def test_only_the_voice_beside_the_robot_may_switch_it_off():
    """Чат, ТАРС и скрипты стенда бывают далеко от робота, а включает его только кнопка на нём."""
    policy = load_default_authority()
    assert policy.is_allowed("dialogue_node", "power_off").allowed
    for sender in ("telegram_agent", "avatar_supervisor", "harness"):
        assert not policy.is_allowed(sender, "power_off").allowed, sender
    tool = power.PowerOffTool(None)
    assert tool.llm_visible and not tool.telegram_visible and not tool.operator_visible
    profile = yaml.safe_load((REPO / "docker/sound/config/assistant.yaml").read_text(encoding="utf-8"))
    assert owner_of("power_off") in profile["owners"], "без владельца модель тула не увидит"

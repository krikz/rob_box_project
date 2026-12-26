"""Регресс issue #2842: register_speaker через ros_mcp теряет utterance_id.

Прод-путь (``tool_provider: ros_mcp``)::

    dialog_node ── LLMToolCallAdapter ──/mcp/execute──▶ mcp_server
                                                           └─ RegisterSpeakerTool(node=mcp_server)
                                                              └─/voice/speaker/register──▶ speaker_id_node

Тул исполняется в ДРУГОМ процессе: ``self.node`` у него — mcp_server, а не
dialog_node, поэтому ``getattr(self.node, "_current_turn_utterance_id")``
всегда ``None`` и speaker_id_node честно отказывает (``no_utterance_context``).
На роботе это ломало регистрацию голоса целиком (#2833 → #2842).

Тест моделирует именно этот путь, а не in-process: настоящий
``LLMToolCallAdapter`` на узле dialog_node формирует и подписывает запрос,
«mcp_server» проверяет подпись и исполняет настоящий ``RegisterSpeakerTool``
через настоящий ``MCPToolRegistry`` на ОТДЕЛЬНОМ узле без атрибутов хода, и
проверяется JSON, опубликованный в ``/voice/speaker/register``.
"""

from __future__ import annotations

import importlib
import importlib.util
import json
import sys
import types
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

import pytest

_PKG_ROOT = Path(__file__).resolve().parents[1] / "rob_box_mcp_tools"
_TOKEN = "test-token-2842-not-real"
_TURN_UTTERANCE_ID = "c9b74f4044de"  # из лога issue #2842


# ---------------------------------------------------------------------------
# rclpy / std_msgs — заглушки, если ROS нет (dev-машина, CI без ROS).
# ---------------------------------------------------------------------------


def _ensure_ros_stubs() -> None:
    try:
        importlib.import_module("rclpy")
        # Issue: order-dependent test pollution — several unrelated test
        # files (test_arranger.py and friends) unconditionally do
        # ``sys.modules.setdefault("rclpy", MagicMock())`` at module scope
        # with no cleanup, so by the time this file collects, ``rclpy`` can
        # already be a bare MagicMock that doesn't carry the
        # ``callback_groups`` submodule those files never stub. A plain
        # ``import rclpy`` succeeds against that MagicMock, so the old
        # early-return here left ``rclpy.callback_groups`` missing from
        # ``sys.modules`` — and ``from rclpy.callback_groups import
        # ReentrantCallbackGroup`` (llm_adapter.py:128, used by this file's
        # own ``_production_adapter``) then fails with "'rclpy' is not a
        # package", because Python falls back to treating the MagicMock as
        # a real package once the submodule isn't already cached. Checking
        # for ``rclpy.callback_groups`` specifically (not just ``rclpy``)
        # catches that half-stubbed case and falls through to install the
        # real stub below instead of trusting someone else's leftovers.
        importlib.import_module("rclpy.callback_groups")
        importlib.import_module("std_msgs.msg")
        return
    except ImportError:
        pass

    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = object  # type: ignore[attr-defined]
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = lambda **kw: kw  # type: ignore[attr-defined]
    rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(  # type: ignore[attr-defined]
        RELIABLE="reliable", BEST_EFFORT="best_effort"
    )
    rclpy_qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST="keep_last")  # type: ignore[attr-defined]
    rclpy_cb = types.ModuleType("rclpy.callback_groups")
    rclpy_cb.ReentrantCallbackGroup = type("ReentrantCallbackGroup", (), {})  # type: ignore[attr-defined]

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")

    class String:
        def __init__(self, *a, **kw):
            self.data = ""

    std_msgs_msg.String = String  # type: ignore[attr-defined]
    std_msgs.msg = std_msgs_msg  # type: ignore[attr-defined]

    for mod in (rclpy, rclpy_node, rclpy_qos, rclpy_cb, std_msgs, std_msgs_msg):
        sys.modules.setdefault(mod.__name__, mod)


_ensure_ros_stubs()

from rob_box_mcp_tools.llm_adapter import LLMToolCallAdapter  # noqa: E402
from rob_box_mcp_tools.mcp_auth import RequestAuthenticator  # noqa: E402
from rob_box_mcp_tools.registry import MCPToolRegistry  # noqa: E402


def _load_register_speaker_tool():
    """Настоящий RegisterSpeakerTool без ``tools/__init__`` (тот тянет nav2/rclpy).

    Модуль грузится под своим именем внутри пакета ``rob_box_mcp_tools.tools``,
    чтобы относительные импорты ``..base`` / ``..voice_state`` резолвились в
    настоящие модули пакета.
    """
    name = "rob_box_mcp_tools.tools._dialogue_isolated_2842"
    spec = importlib.util.spec_from_file_location(
        name, _PKG_ROOT / "tools" / "dialogue.py"
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module.RegisterSpeakerTool


RegisterSpeakerTool = _load_register_speaker_tool()
_DIALOGUE = sys.modules[RegisterSpeakerTool.__module__]


# ---------------------------------------------------------------------------
# Фейковый ROS-граф: два узла в «разных процессах», общий только топик.
# ---------------------------------------------------------------------------


class _Logger:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def info(self, msg: str) -> None:
        self.lines.append(msg)

    warning = warn = error = debug = info


class _Publisher:
    def __init__(self, topic: str, bus: "_Bus") -> None:
        self.topic = topic
        self._bus = bus
        self.sent: List[str] = []

    def publish(self, msg: Any) -> None:
        self.sent.append(msg.data)
        self._bus.deliver(self.topic, msg)


class _Bus:
    def __init__(self) -> None:
        self.subscribers: Dict[str, List[Callable[[Any], None]]] = {}
        self.published: Dict[str, List[str]] = {}

    def deliver(self, topic: str, msg: Any) -> None:
        self.published.setdefault(topic, []).append(msg.data)
        for callback in self.subscribers.get(topic, []):
            callback(msg)


class _Node:
    """Минимальный rclpy.Node. Атрибутов хода у него НЕТ (как у mcp_server)."""

    def __init__(self, name: str, bus: _Bus) -> None:
        self._name = name
        self._bus = bus
        self._logger = _Logger()

    def get_name(self) -> str:
        return self._name

    def get_logger(self) -> _Logger:
        return self._logger

    def create_publisher(self, _msg_type, topic, _qos=10, **_kw):
        return _Publisher(topic, self._bus)

    def create_subscription(self, _msg_type, topic, callback, _qos=10, **_kw):
        self._bus.subscribers.setdefault(topic, []).append(callback)
        return object()


class _DialogueNode(_Node):
    """Узел dialog_node: знает utterance_id ТЕКУЩЕГО хода."""

    def __init__(self, bus: _Bus, utterance_id: Optional[str]) -> None:
        super().__init__("dialogue_node", bus)
        self._current_turn_utterance_id = utterance_id

    # Зеркало DialogueNode._mcp_turn_context (rob_box_voice/dialogue_node.py).
    def _mcp_turn_context(self) -> dict:
        return {"utterance_id": self._current_turn_utterance_id}


def _speaker_id_owner(bus: _Bus) -> None:
    """speaker_id_node (#3793): на запрос регистрации с фразой отвечает ``SpeakerResult registered`` с тем же
    ``utterance_id`` — тул ждёт именно его, а не публикацию."""
    from rob_box_dialog_msgs.msg import SpeakerResult

    def on_register(msg: Any) -> None:
        body = json.loads(msg.data)
        ack = SpeakerResult()
        ack.event, ack.utterance_id, ack.name = SpeakerResult.EVENT_REGISTERED, body["utterance_id"] or "", body["name"]
        for callback in bus.subscribers.get("/voice/speaker/result", []):
            callback(ack)

    bus.subscribers.setdefault("/voice/speaker/register", []).append(on_register)


class _MCPServer:
    """Сторона mcp_server: проверка подписи → registry.execute → /mcp/result.

    Повторяет существенное из ``MCPServer.on_execute_request``: HMAC-гард и
    ``self.registry.execute(tool_name, **parameters)``.
    """

    def __init__(self, bus: _Bus) -> None:
        self.node = _Node("mcp_server", bus)
        self.registry = MCPToolRegistry()
        self.registry.register(RegisterSpeakerTool(self.node))
        self.authenticator = RequestAuthenticator(_TOKEN, sender="mcp_server")
        self.requests: List[Dict[str, Any]] = []
        self._result_pub = self.node.create_publisher(None, "/mcp/result")
        self.node.create_subscription(None, "/mcp/execute", self.on_execute_request)
        _speaker_id_owner(bus)

    def on_execute_request(self, msg: Any) -> None:
        request = json.loads(msg.data)
        self.requests.append(request)
        ok, err = self.authenticator.verify(request)
        assert ok, f"mcp_server отклонил бы запрос: {err}"
        result = self.registry.execute(
            request["tool_name"], **request.get("parameters", {})
        )
        out = types.SimpleNamespace(
            data=json.dumps(
                {
                    "tool_name": request["tool_name"],
                    "request_id": request["request_id"],
                    "result": result.to_dict(),
                },
                ensure_ascii=False,
            )
        )
        self._result_pub.publish(out)


def _production_adapter(dialogue: _DialogueNode) -> LLMToolCallAdapter:
    """Адаптер так, как его строит DialogueNode._build_tool_provider.

    До #2842 у ``LLMToolCallAdapter`` не было ``turn_context`` и
    dialog_node строил его как ``LLMToolCallAdapter(self)``. Тогда
    строим так же, чтобы на старом коде тест показывал сам баг
    (``utterance_id=None`` в /voice/speaker/register), а не TypeError.
    """
    try:
        return LLMToolCallAdapter(dialogue, turn_context=dialogue._mcp_turn_context)
    except TypeError:
        return LLMToolCallAdapter(dialogue)


@pytest.fixture(autouse=True)
def _auth_token(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("ROB_BOX_MCP_TOKEN", _TOKEN)
    # #3793: тул ждёт исход владельца; молчащий владелец — timeout раньше таймаута адаптера (1 с)
    monkeypatch.setattr(_DIALOGUE, "register_deadline_s", lambda: 0.2)


def _register_via_ros_mcp(
    turn_utterance_id: Optional[str], llm_args: Dict[str, Any]
) -> tuple:
    bus = _Bus()
    server = _MCPServer(bus)
    dialogue = _DialogueNode(bus, turn_utterance_id)
    adapter = _production_adapter(dialogue)
    result = adapter.execute_tool_call_sync("register_speaker", llm_args, timeout=1.0)
    registered = [json.loads(d) for d in bus.published.get("/voice/speaker/register", [])]
    return result, registered, server


def test_mcp_server_node_has_no_turn_attribute() -> None:
    """Предпосылка бага: у узла, где исполняется тул, поля хода нет."""
    bus = _Bus()
    server = _MCPServer(bus)
    assert not hasattr(server.node, "_current_turn_utterance_id")


def test_register_via_ros_mcp_carries_turn_utterance_id() -> None:
    result, registered, server = _register_via_ros_mcp(
        _TURN_UTTERANCE_ID, {"name": "Саша"}
    )

    assert result.get("success") is True, result
    assert registered == [{"name": "Саша", "utterance_id": _TURN_UTTERANCE_ID}], (
        "в /voice/speaker/register должен уехать utterance_id ХОДА, "
        f"иначе speaker_id_node ответит no_utterance_context; получено: {registered}"
    )
    # utterance_id едет внутри подписанных parameters (HMAC покрывает их).
    assert server.requests[0]["parameters"]["utterance_id"] == _TURN_UTTERANCE_ID


def test_llm_supplied_utterance_id_is_overwritten_by_turn() -> None:
    """LLM не может подсунуть чужую фразу: значение хода побеждает."""
    _result, registered, _server = _register_via_ros_mcp(
        _TURN_UTTERANCE_ID, {"name": "Саша", "utterance_id": "forged000000"}
    )

    assert registered == [{"name": "Саша", "utterance_id": _TURN_UTTERANCE_ID}]


def test_llm_supplied_utterance_id_is_stripped_without_turn() -> None:
    """Хода нет (utterance_id=None) — подделка LLM вырезается, не уезжает."""
    _result, registered, server = _register_via_ros_mcp(
        None, {"name": "Саша", "utterance_id": "forged000000"}
    )

    assert "utterance_id" not in server.requests[0]["parameters"]
    # #3793: без фразы speaker_id_node откажет всегда — запрос не уходит, исход известен
    assert registered == []
    assert _result["data"]["reason"] == "no_utterance_context", _result


def test_utterance_id_is_hidden_from_llm_schema() -> None:
    """Скрытый аргумент не попадает в LLM-схему тула."""
    tool = RegisterSpeakerTool(_Node("mcp_server", _Bus()))
    schema = tool.to_openai_tool_format()["function"]["parameters"]
    assert "utterance_id" not in schema.get("properties", {})
    assert {p.name for p in tool.parameters} == {"name", "old_name"}


def test_other_tools_parameters_untouched() -> None:
    from rob_box_mcp_tools.llm_adapter import apply_turn_context

    args = {"text": "привет", "utterance_id": "x"}
    assert apply_turn_context(
        "speak_text", args, lambda: {"utterance_id": _TURN_UTTERANCE_ID}
    ) == args


def test_turn_id_rides_hidden_to_dj_set_and_request_music() -> None:
    """06.10 set98207: ``request_music`` не снимает сет своего хода — ход едет
    скрытым ``turn_id``; присланное LLM значение вырезается."""
    from rob_box_mcp_tools.llm_adapter import apply_turn_context

    llm = {"intent": "track", "text": "поставь", "turn_id": "forged"}
    assert apply_turn_context("request_music", llm, lambda: {"turn_id": "t9"}) == {
        "intent": "track", "text": "поставь", "turn_id": "t9"}
    assert "turn_id" not in apply_turn_context(
        "request_music", llm, lambda: {"turn_id": None}
    )
    assert apply_turn_context(
        "dj_set", {"action": "start"}, lambda: {"turn_id": "t9"}
    ) == {"action": "start", "turn_id": "t9"}


def test_heard_text_rides_hidden_to_dj_set() -> None:
    """06.10 18:04: тема dj_set сверяется с репликой хода (``theme_grounding``), а не с историей —
    реплика едет скрытым ``heard_text``; присланное LLM значение вырезается."""
    from rob_box_mcp_tools.llm_adapter import apply_turn_context

    llm = {"action": "start", "theme": "космос", "heard_text": "подделка"}
    assert apply_turn_context("dj_set", llm, lambda: {"heard_text": "ты диджей, космос"}) == {
        "action": "start", "theme": "космос", "heard_text": "ты диджей, космос"}
    assert apply_turn_context("dj_set", llm, lambda: {"heard_text": None}) == {
        "action": "start", "theme": "космос"}


@pytest.mark.parametrize(("tool", "asked"), [
    ("request_music", {"intent": "melody", "text": "калинку"}),  # «спой хором … и пришли сюда файл»
    ("music_library", {"action": "send"}),  # «пришли мне файл этой песни»
])
def test_the_chat_of_a_song_file_is_the_one_that_asked(tool, asked) -> None:
    """#5542: песня уходит файлом в чат хода; чат, присланный LLM, вырезается — и голосом его нет вовсе."""
    from rob_box_mcp_tools.llm_adapter import apply_turn_context

    llm = {**asked, "chat": "telegram:1"}
    assert apply_turn_context(tool, llm, lambda: {"chat": "telegram:42"}) == {**asked, "chat": "telegram:42"}
    assert apply_turn_context(tool, llm, lambda: {"chat": None}) == asked


def test_what_the_robot_has_read_comes_from_the_turn() -> None:
    """#5542: «хором спой эту песню» после рэпа — слова рэпа приносит ход; присланное LLM вырезается."""
    from rob_box_mcp_tools.llm_adapter import apply_turn_context

    asked = {"intent": "melody", "text": "эту песню хором"}
    llm = {**asked, "recited": "слова модели"}
    assert apply_turn_context("request_music", llm, lambda: {"recited": "Раз\nДва"}) == {**asked, "recited": "Раз\nДва"}
    assert apply_turn_context("request_music", llm, lambda: {}) == asked

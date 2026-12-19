"""
conftest.py — Mock всех ROS2/rclpy зависимостей для unit-тестов DialogueNode.

Должен быть загружен ДО импорта любого модуля с rclpy.
pytest автоматически применяет conftest.py к тестам в той же директории.
"""

import importlib
import sys
import sys as _sys
from pathlib import Path as _Path

# Shared ROS2 stubs — see test/ros_stubs.py. These per-directory stub sets
# are installed with ``sys.modules.setdefault``, so in a full run whichever
# directory pytest reaches first wins. Using the shared ``rclpy.qos`` here
# means the winner no longer matters: every directory publishes the same
# policy names and the same kwargs-recording ``QoSProfile``.
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2]))
import types
from unittest.mock import MagicMock

from ros_stubs import FakeNode as _FakeNode  # noqa: E402
from ros_stubs import qos_stub as _qos_stub


def _install_ros_mocks():
    """Регистрирует заглушки для всех ROS2 пакетов в sys.modules."""

    # ── rclpy ──────────────────────────────────────────────────────────────
    mock_rclpy = MagicMock()

    # Node — базовый класс DialogueNode
    # FakeNode is shared (test/ros_stubs.py). ``rclpy.node`` is installed
    # with ``sys.modules.setdefault``, so only the first conftest to load
    # supplies the base class for every directory — four private copies
    # meant the winner decided which assertions could pass.
    FakeNode = _FakeNode

    mock_rclpy_node = MagicMock()
    mock_rclpy_node.Node = FakeNode

    mock_callback_groups = types.SimpleNamespace(
        ReentrantCallbackGroup=type("ReentrantCallbackGroup", (), {}),
    )

    mock_qos = _qos_stub()

    # ── std_msgs, std_srvs ─────────────────────────────────────────────────
    mock_std_msgs = MagicMock()
    mock_std_msgs_msg = MagicMock()
    mock_std_msgs_msg.String = MagicMock
    mock_std_msgs_msg.Bool = MagicMock

    # nav_msgs — declared <depend>, imported top-of-file like std_msgs
    # (ADR-0021); the /odom position snapshot needs Odometry.
    mock_nav_msgs = MagicMock()
    mock_nav_msgs_msg = MagicMock()
    mock_nav_msgs_msg.Odometry = MagicMock

    mock_std_srvs = MagicMock()
    mock_std_srvs_srv = MagicMock()
    mock_std_srvs_srv.Empty = MagicMock

    # ── rob_box_mcp_tools (опциональный) ───────────────────────────────────
    mock_mcp = MagicMock()
    # Именно модуль, не MagicMock: pytest >= 9 (#10644) возвращает при ``monkeypatch.undo`` атрибут через
    # ``target.__dict__``; у MagicMock автосозданный потомок в __dict__ не лежит, undo делает delattr, и
    # следующий ``monkeypatch.setattr(adapter, "LLMToolCallAdapter", ...)`` падает «has no attribute».
    mock_mcp_adapter = types.ModuleType("rob_box_mcp_tools.llm_adapter")
    mock_mcp_adapter.LLMToolCallAdapter = MagicMock()

    # ── OpenAI Agents SDK / HTTP clients (опциональные для unit tests) ─────
    def _function_tool(func=None, **kwargs):
        if func is None:
            return lambda wrapped: wrapped
        return func

    class FakeRunner:
        @staticmethod
        async def run(*args, **kwargs):
            return MagicMock(final_output="")

    fake_agents = types.SimpleNamespace(
        Agent=MagicMock,
        Runner=FakeRunner,
        function_tool=_function_tool,
    )
    fake_agents_exceptions = types.SimpleNamespace(
        MaxTurnsExceeded=type("MaxTurnsExceeded", (Exception,), {}),
    )
    fake_agents_items = types.SimpleNamespace(
        ToolCallItem=type("ToolCallItem", (), {}),
    )
    fake_agents_model_settings = types.SimpleNamespace(
        ModelSettings=lambda *args, **kwargs: MagicMock(),
    )
    fake_agents_openai_model = types.SimpleNamespace(
        OpenAIChatCompletionsModel=MagicMock,
    )
    fake_httpx = types.SimpleNamespace(
        Timeout=lambda *args, **kwargs: MagicMock(),
    )
    fake_openai = types.SimpleNamespace(
        APIConnectionError=type("APIConnectionError", (Exception,), {}),
        APIStatusError=type("APIStatusError", (Exception,), {}),
        APITimeoutError=type("APITimeoutError", (Exception,), {}),
        AuthenticationError=type("AuthenticationError", (Exception,), {}),
        AsyncOpenAI=MagicMock,
        Timeout=lambda *args, **kwargs: MagicMock(),  # ядро >= 0.7.186 кладёт таймауты в тип SDK (openai.Timeout)
    )

    # ── rcl_interfaces (для issue #1601 / ADR-0027 §3.4 — SetParametersResult) ─
    mock_rcl_interfaces = MagicMock()
    mock_rcl_interfaces_msg = MagicMock()
    # SetParametersResult должен быть callable-классом (конструктор без
    # аргументов или с successful=True), чтобы ``return SetParametersResult(...)``
    # в dialogue_node.parameters_callback работал.
    mock_rcl_interfaces_msg.SetParametersResult = MagicMock

    mocks = {
        "rclpy": mock_rclpy,
        "rclpy.node": mock_rclpy_node,
        "rclpy.callback_groups": mock_callback_groups,
        "rclpy.qos": mock_qos,
        "rcl_interfaces": mock_rcl_interfaces,
        "rcl_interfaces.msg": mock_rcl_interfaces_msg,
        "std_msgs": mock_std_msgs,
        "std_msgs.msg": mock_std_msgs_msg,
        "nav_msgs": mock_nav_msgs,
        "nav_msgs.msg": mock_nav_msgs_msg,
        "std_srvs": mock_std_srvs,
        "std_srvs.srv": mock_std_srvs_srv,
        "rob_box_mcp_tools.llm_adapter": mock_mcp_adapter,
        "agents": fake_agents,
        "agents.exceptions": fake_agents_exceptions,
        "agents.items": fake_agents_items,
        "agents.model_settings": fake_agents_model_settings,
        "agents.models.openai_chatcompletions": fake_agents_openai_model,
        "httpx": fake_httpx,
        "openai": fake_openai,
    }
    # rob_box_mcp_tools — объявленная зависимость rob_box_voice (ADR-0150 PR-6: ModelChooser спорного стопа):
    # настоящий пакет, если он есть; заглушка-MagicMock (не пакет) ломала импорт его подмодулей в том же процессе.
    try:
        import rob_box_mcp_tools  # noqa: F401
    except ImportError:
        mocks["rob_box_mcp_tools"] = mock_mcp
    for name, mock in mocks.items():
        # httpx тесту стопа нужен настоящий (PR-9 #3703): заглушка без AsyncClient
        # молча подменяет клиент, если модуль ещё не загружен. Настоящий — оставляем.
        # openai — так же (#6302): в полном прогоне настоящий SDK уже загружен соседними каталогами, а при запуске
        # одного этого каталога заглушка вставала первой и ядро падало на ``from openai import Timeout``.
        if name in ("httpx", "openai"):
            try:
                importlib.import_module(name)
            except ImportError:
                sys.modules.setdefault(name, mock)
            continue
        sys.modules.setdefault(name, mock)


_install_ros_mocks()

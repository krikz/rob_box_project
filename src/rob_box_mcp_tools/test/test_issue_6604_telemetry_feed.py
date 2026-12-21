"""#6604: подача телеметрии - частые постоянные подписки тулов в своём узле и своём исполнителе.

Робот на Lyrical 20.12.2026: главный поток ``mcp_server`` (``MultiThreadedExecutor``) - 24,5 % ядра Sound Pi; ``/odom``
10 Гц будила его дважды на сообщение (след ``face_group`` и ``get_robot_status``). Контракт подачи:

  1. одна подписка узла подачи на топик, сообщение - всем слушателям по очереди; нода сервера сама не подписывается;
  2. упавший слушатель - строка в журнал с ограничением частоты, остальные сообщение получают;
  3. другой тип на тот же топик - ошибка, а не вторая подписка;
  4. подачи нет (подставная нода) - подписка самой ноды, как раньше;
  5. узел подачи - без глобальных аргументов (``__node:=mcp_server`` из launch его не переименует), без сервисов
     параметров, в контексте и пространстве имён сервера; поток исполнителя ``mcp_telemetry`` запущен; не завёлся -
     ``None``, тулы подпишут ноду сервера;
  6. закрытие - исполнитель остановлен, поток дождались, узел снят; повторное - ничего; ошибка исполнителя при живом
     контексте - в журнал, при закрытом - тихо (выход процесса);
  7. сервер заводит подачу до регистрации тулов и закрывает её до своего ``destroy_node``.
"""

import ast
import sys
import threading
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools import telemetry_feed as tf

_SERVER_SRC = Path(__file__).resolve().parents[1] / "rob_box_mcp_tools" / "mcp_server.py"

ODOM = type("Odometry", (), {})
BATTERY = type("BatteryState", (), {})


class _Logger:
    def __init__(self):
        self.records = []

    def info(self, message, **kwargs):
        self.records.append(("info", message, kwargs))

    def warning(self, message, **kwargs):
        self.records.append(("warning", message, kwargs))

    def error(self, message, **kwargs):
        self.records.append(("error", message, kwargs))

    def levels(self):
        return [level for level, _message, _kwargs in self.records]


class _Context:
    def __init__(self, ok=True):
        self._ok = ok

    def ok(self):
        return self._ok


class _Node:
    def __init__(self, context=None):
        self.subscriptions = []
        self.destroyed = False
        self.logger = _Logger()
        self.context = context if context is not None else _Context()

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions.append((msg_type, topic, callback, qos))
        return object()

    def get_logger(self):
        return self.logger

    def destroy_node(self):
        self.destroyed = True


class _Executor:
    def __init__(self, spin_error=None, context=None):
        self.nodes = []
        self.context = context
        self.spinning = threading.Event()
        self.stopped = threading.Event()
        self.shutdown_calls = []
        self.spin_thread = None
        self._spin_error = spin_error

    def add_node(self, node):
        self.nodes.append(node)

    def spin(self):
        self.spin_thread = threading.current_thread()
        self.spinning.set()
        if self._spin_error is not None:
            raise self._spin_error
        self.stopped.wait(5.0)

    def shutdown(self, timeout_sec=None):
        self.shutdown_calls.append(timeout_sec)
        self.stopped.set()
        return True


def _deliver(node, topic):
    return next(callback for _type, name, callback, _qos in node.subscriptions if name == topic)


@pytest.mark.unit
def test_one_subscription_per_topic_and_every_listener_gets_the_message():
    node, executor = _Node(), _Executor()
    feed = tf.TelemetryFeed(node, executor)
    got = []
    feed.subscribe(ODOM, "/odom", lambda message: got.append(("trail", message)))
    feed.subscribe(ODOM, "/odom", lambda message: got.append(("status", message)), 10)
    feed.subscribe(BATTERY, "/battery_state", lambda message: got.append(("battery", message)), 10)

    assert executor.nodes == [node]
    assert [(msg_type, topic, qos) for msg_type, topic, _callback, qos in node.subscriptions] == [
        (ODOM, "/odom", 10),
        (BATTERY, "/battery_state", 10),
    ]
    assert feed.topics() == {"/odom": 2, "/battery_state": 1}
    _deliver(node, "/odom")("m1")
    _deliver(node, "/battery_state")("b1")
    assert got == [("trail", "m1"), ("status", "m1"), ("battery", "b1")]


@pytest.mark.unit
def test_a_failing_listener_does_not_starve_the_others():
    node = _Node()
    feed = tf.TelemetryFeed(node, _Executor())
    got = []

    def broken(_message):
        raise RuntimeError("boom")

    feed.subscribe(ODOM, "/odom", broken)
    feed.subscribe(ODOM, "/odom", got.append)
    _deliver(node, "/odom")("m1")

    assert got == ["m1"]
    level, message, kwargs = node.logger.records[-1]
    assert level == "warning" and "/odom" in message and "boom" in message and "broken" in message
    assert kwargs == {"throttle_duration_sec": tf.LISTENER_ERROR_THROTTLE_S}


@pytest.mark.unit
def test_another_type_on_the_same_topic_is_an_error_not_a_second_subscription():
    node = _Node()
    feed = tf.TelemetryFeed(node, _Executor())
    feed.subscribe(ODOM, "/odom", print)
    with pytest.raises(ValueError, match="/odom"):
        feed.subscribe(BATTERY, "/odom", print)
    assert len(node.subscriptions) == 1
    assert feed.topics() == {"/odom": 1}


@pytest.mark.unit
@pytest.mark.parametrize("server", [MagicMock(), types.SimpleNamespace(telemetry_feed=None)], ids=["mock", "no-feed"])
def test_without_a_feed_the_node_subscribes_itself(server):
    if isinstance(server, types.SimpleNamespace):
        server.create_subscription = MagicMock()
    callback = print
    tf.subscribe(server, ODOM, "/odom", callback, 10)
    server.create_subscription.assert_called_once_with(ODOM, "/odom", callback, 10)


@pytest.mark.unit
def test_with_a_feed_the_server_node_does_not_subscribe():
    node = _Node()
    server = MagicMock()
    server.telemetry_feed = tf.TelemetryFeed(node, _Executor())
    tf.subscribe(server, ODOM, "/odom", print, 10)
    server.create_subscription.assert_not_called()
    assert server.telemetry_feed.topics() == {"/odom": 1}
    assert tf.ATTRIBUTE == "telemetry_feed"


@pytest.mark.unit
def test_the_feed_spins_in_its_named_thread_and_close_stops_it_once():
    node, executor = _Node(), _Executor()
    feed = tf.TelemetryFeed(node, executor)
    feed.start()
    assert executor.spinning.wait(2.0)
    assert executor.spin_thread.name == tf.THREAD_NAME and executor.spin_thread.daemon

    feed.close()
    assert executor.shutdown_calls == [tf.CLOSE_TIMEOUT_S]
    assert not executor.spin_thread.is_alive()
    assert node.destroyed
    feed.close()
    feed.start()
    assert executor.shutdown_calls == [tf.CLOSE_TIMEOUT_S]
    assert node.logger.levels() == []


def _spin_to_the_end(node, error):
    executor = _Executor(spin_error=error)
    feed = tf.TelemetryFeed(node, executor)
    feed.start()
    assert executor.spinning.wait(2.0)
    executor.spin_thread.join(2.0)
    feed.close()


@pytest.mark.unit
def test_an_executor_error_is_logged_while_the_context_lives_and_quiet_on_exit():
    node = _Node()
    _spin_to_the_end(node, RuntimeError("wait set"))
    assert node.logger.levels() == ["error"] and "wait set" in node.logger.records[0][1]

    exiting = _Node(context=_Context(ok=False))
    _spin_to_the_end(exiting, RuntimeError("external shutdown"))
    assert exiting.logger.levels() == []


class _FakeRclpyNode(_Node):
    created = []
    fail = False

    def __init__(self, name, **kwargs):
        if self.fail:
            raise RuntimeError("rcl node init")
        super().__init__(context=kwargs.get("context"))
        self.name = name
        self.kwargs = kwargs
        self.created.append(self)

    def get_fully_qualified_name(self):
        return f"{self.kwargs['namespace'].rstrip('/')}/{self.name}"


@pytest.fixture
def fake_rclpy(monkeypatch):
    executors = []
    node_module = types.ModuleType("rclpy.node")
    node_module.Node = type("Node", (_FakeRclpyNode,), {"created": [], "fail": False})
    executor_module = types.ModuleType("rclpy.executors")

    def single_threaded_executor(context=None):
        executors.append(_Executor(context=context))
        return executors[-1]

    executor_module.SingleThreadedExecutor = single_threaded_executor
    monkeypatch.setitem(sys.modules, "rclpy.node", node_module)
    monkeypatch.setitem(sys.modules, "rclpy.executors", executor_module)
    return types.SimpleNamespace(Node=node_module.Node, executors=executors)


def _server(context):
    server = MagicMock()
    server.get_name.return_value = "mcp_server"
    server.get_namespace.return_value = "/robots/R1"
    server.context = context
    return server


@pytest.mark.unit
def test_attach_builds_a_bare_node_in_the_server_context_and_starts_the_thread(fake_rclpy):
    context = _Context()
    server = _server(context)
    feed = tf.attach(server)

    (node,) = fake_rclpy.Node.created
    assert node.name == "mcp_server_telemetry"
    assert node.kwargs == {
        "namespace": "/robots/R1",
        "context": context,
        "use_global_arguments": False,
        "start_parameter_services": False,
    }
    (executor,) = fake_rclpy.executors
    assert executor.context is context and executor.nodes == [node]
    assert executor.spinning.wait(2.0) and executor.spin_thread.name == tf.THREAD_NAME
    server.get_logger.return_value.info.assert_called_once()
    assert "/robots/R1/mcp_server_telemetry" in server.get_logger.return_value.info.call_args.args[0]
    feed.close()
    assert node.destroyed


@pytest.mark.unit
def test_attach_failure_leaves_the_tools_on_the_server_node(fake_rclpy):
    fake_rclpy.Node.fail = True
    server = _server(_Context())
    assert tf.attach(server) is None
    server.get_logger.return_value.error.assert_called_once()
    assert "rcl node init" in server.get_logger.return_value.error.call_args.args[0]
    server.telemetry_feed = None
    tf.subscribe(server, ODOM, "/odom", print, 10)
    server.create_subscription.assert_called_once_with(ODOM, "/odom", print, 10)


def _function_source(name, owner=None):
    source = _SERVER_SRC.read_text(encoding="utf-8")
    tree = ast.parse(source)
    scope = tree.body
    if owner is not None:
        scope = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == owner).body
    function = next(node for node in scope if isinstance(node, ast.FunctionDef) and node.name == name)
    return ast.get_source_segment(source, function)


@pytest.mark.unit
def test_the_server_attaches_the_feed_before_its_tools_and_closes_it_before_destroy_node():
    init = _function_source("__init__", owner="MCPServer")
    attach_at = init.index("self.telemetry_feed = telemetry_feed.attach(self)")
    assert attach_at < init.index("self._register_tools()"), "тулы подписываются при создании - подача нужна раньше"
    assert init.count("telemetry_feed.attach(") == 1
    main = _function_source("main")
    assert main.index("telemetry_feed.close(node)") < main.index("node.destroy_node()")

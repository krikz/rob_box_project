"""Тема ``/navigation/waypoints``: точки активной карты для карты мостика (#5694).

Слово владельца 13.12.2026: «выводить на карте эти точки как-то визуально, чтобы можно было говорить, куда ехать».
Контракт согласован с мостиком: JSON ``{version, map, frame_id, stamp, waypoints: [{name, x, y, yaw}]}``, сообщение при
изменении списка и не реже раза в 5 с, без активной карты - пустой список.
"""

from __future__ import annotations

import ast
import json
import sys
import types
import uuid
from pathlib import Path

import pytest

from rob_box_mcp_tools import waypoints_topic
from rob_box_mcp_tools.waypoint_adapter import WaypointAdapter
from rob_box_mcp_tools.waypoint_store import WaypointStore


@pytest.fixture
def adapter(tmp_path):
    store = WaypointStore(db_path=str(tmp_path / f"wp-{uuid.uuid4().hex[:8]}.db"))
    yield WaypointAdapter(store=store)
    store.close()


class Clock:
    def __init__(self) -> None:
        self.now = 1_797_000_000.0

    def __call__(self) -> float:
        return self.now


def _topic(adapter, clock=None, log=None):
    sent: list = []
    topic = waypoints_topic.WaypointsTopic(sent.append, adapter, clock=clock or Clock(), log=log)
    return topic, sent


def _floor(adapter) -> None:
    """Три точки этажа симулятора, как в HIL-реестре: имена - подписи с плана."""
    adapter.set_active_map(adapter.create_map("этаж полный"))
    adapter.save_waypoint("столовая", 5.9612, -2.3801, -1.4999)
    adapter.save_waypoint("аудитория 101", 5.58, 2.36, 1.48)
    adapter.save_waypoint("холл", 0.21, 0.02, -0.02)


def test_message_follows_the_contract(adapter) -> None:
    _floor(adapter)
    clock = Clock()
    topic, sent = _topic(adapter, clock)

    assert topic.tick() is True
    message = json.loads(sent[0])
    assert set(message) == {"version", "map", "frame_id", "stamp", "waypoints"}
    assert (message["version"], message["map"], message["frame_id"]) == (1, "этаж полный", "map")
    assert message["stamp"] == clock.now
    assert message["waypoints"] == [
        {"name": "аудитория 101", "x": 5.58, "y": 2.36, "yaw": 1.48},
        {"name": "столовая", "x": 5.961, "y": -2.38, "yaw": -1.5},
        {"name": "холл", "x": 0.21, "y": 0.02, "yaw": -0.02},
    ]
    assert "столовая" in sent[0], "имена идут как есть, не \\u-кодами: тему читают глазами"


def test_unchanged_list_repeats_every_five_seconds_not_every_check(adapter) -> None:
    _floor(adapter)
    clock = Clock()
    topic, sent = _topic(adapter, clock)
    topic.tick()

    for _ in range(4):
        clock.now += waypoints_topic.CHECK_EVERY_S
        assert topic.tick() is False
    assert len(sent) == 1

    clock.now += waypoints_topic.CHECK_EVERY_S
    assert topic.tick() is True and len(sent) == 2
    assert json.loads(sent[1])["waypoints"] == json.loads(sent[0])["waypoints"]
    assert json.loads(sent[1])["stamp"] == clock.now


def test_saved_and_deleted_point_goes_out_at_the_next_check(adapter) -> None:
    _floor(adapter)
    clock = Clock()
    topic, sent = _topic(adapter, clock)
    topic.tick()

    adapter.save_waypoint("деканат", 15.06, -2.37, -1.46)
    clock.now += waypoints_topic.CHECK_EVERY_S
    assert topic.tick() is True
    assert [p["name"] for p in json.loads(sent[-1])["waypoints"]] == ["аудитория 101", "деканат", "столовая", "холл"]

    adapter.delete_waypoint("холл")
    clock.now += waypoints_topic.CHECK_EVERY_S
    assert topic.tick() is True
    assert [p["name"] for p in json.loads(sent[-1])["waypoints"]] == ["аудитория 101", "деканат", "столовая"]


def test_switching_the_active_map_switches_the_points(adapter) -> None:
    _floor(adapter)
    topic, sent = _topic(adapter)
    topic.tick()

    adapter.set_active_map(adapter.create_map("мастерская"))
    assert topic.tick() is True
    message = json.loads(sent[-1])
    assert message["map"] == "мастерская" and message["waypoints"] == []


def test_no_active_map_is_an_empty_list_not_silence() -> None:
    class Empty:
        def get_active_map(self):
            return None

        def list_waypoints(self):
            raise AssertionError("без активной карты точки не читаются")

    topic, sent = _topic(Empty())
    assert topic.tick() is True
    message = json.loads(sent[0])
    assert message["map"] == "" and message["waypoints"] == []


def test_map_without_a_name_is_an_empty_name(adapter) -> None:
    adapter.set_active_map(adapter.create_map(None))
    topic, sent = _topic(adapter)
    topic.tick()
    assert json.loads(sent[0])["map"] == ""


def test_broken_registry_is_logged_once_and_does_not_raise() -> None:
    class Broken:
        def get_active_map(self):
            raise RuntimeError("database is locked")

    lines: list = []
    topic, sent = _topic(Broken(), log=lines.append)
    assert topic.tick() is False and topic.tick() is False
    assert sent == []
    assert len(lines) == 1 and "database is locked" in lines[0]


def test_change_is_logged_and_the_repeat_is_not(adapter) -> None:
    _floor(adapter)
    clock = Clock()
    lines: list = []
    topic, _sent = _topic(adapter, clock, log=lines.append)
    topic.tick()
    clock.now += waypoints_topic.PUBLISH_EVERY_S
    topic.tick()
    assert len(lines) == 1 and "этаж полный" in lines[0] and "точек 3" in lines[0]


def _fake_ros(monkeypatch):
    """Модули ROS, которых в unit-CI нет: ровно то, что берёт ``attach``. Под настоящим ROS подменяются на время теста."""
    qos = types.ModuleType("rclpy.qos")

    class QoSProfile:
        def __init__(self, **fields) -> None:
            self.__dict__.update(fields)

    qos.QoSProfile = QoSProfile
    qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE="reliable", BEST_EFFORT="best_effort")
    qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL="transient_local", VOLATILE="volatile")
    qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST="keep_last", KEEP_ALL="keep_all")
    messages = types.ModuleType("std_msgs.msg")

    class String:
        def __init__(self) -> None:
            self.data = ""

    messages.String = String
    for name, module in (("rclpy", types.ModuleType("rclpy")), ("rclpy.qos", qos),
                         ("std_msgs", types.ModuleType("std_msgs")), ("std_msgs.msg", messages)):
        monkeypatch.setitem(sys.modules, name, module)
    return qos


def test_attach_declares_a_latched_reliable_topic_and_publishes_at_once(adapter, monkeypatch) -> None:
    qos_module = _fake_ros(monkeypatch)
    _floor(adapter)
    published: list = []
    timers: list = []

    class Publisher:
        def publish(self, message) -> None:
            published.append(message.data)

    class Logger:
        def info(self, _text: str) -> None:
            pass

    class Node:
        def create_publisher(self, msg_type, topic, qos):
            self.declared = (msg_type.__name__, topic, qos)
            return Publisher()

        def create_timer(self, period, callback):
            timers.append((period, callback))

        def get_logger(self):
            return Logger()

    node = Node()
    topic = waypoints_topic.attach(node, adapter)

    msg_type, name, qos = node.declared
    assert (msg_type, name) == ("String", "/navigation/waypoints")
    assert qos.reliability == qos_module.ReliabilityPolicy.RELIABLE
    assert qos.durability == qos_module.DurabilityPolicy.TRANSIENT_LOCAL
    assert (qos.history, qos.depth) == (qos_module.HistoryPolicy.KEEP_LAST, 1)
    assert len(published) == 1 and json.loads(published[0])["map"] == "этаж полный"
    assert timers == [(waypoints_topic.CHECK_EVERY_S, topic.tick)]


def test_mcp_server_attaches_the_topic_after_its_registry_exists() -> None:
    """Проводка: издателя заводит узел, что держит реестр, - и после того, как реестр создан."""
    server_source = Path(waypoints_topic.__file__).with_name("mcp_server.py").read_text(encoding="utf-8")
    init = next(
        member
        for cls in ast.walk(ast.parse(server_source))
        if isinstance(cls, ast.ClassDef) and cls.name == "MCPServer"
        for member in cls.body
        if isinstance(member, ast.FunctionDef) and member.name == "__init__"
    )
    attach_lines = [
        node.lineno
        for node in ast.walk(init)
        if isinstance(node, ast.Call) and ast.unparse(node) == "waypoints_topic.attach(self, self.waypoint_store)"
    ]
    registry_lines = [
        node.lineno
        for node in ast.walk(init)
        if isinstance(node, ast.Assign) and ast.unparse(node.targets[0]) == "self.waypoint_store"
    ]

    assert len(attach_lines) == 1, "издатель темы заводится в MCPServer.__init__ ровно один раз"
    assert registry_lines and max(registry_lines) < attach_lines[0], "реестр создан раньше издателя"

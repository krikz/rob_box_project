"""Реестр точек карты для хода Личности (rob_box_project#6159): ``dialog_node`` читает тему ``/navigation/waypoints``
и отдаёт имена ядру портом ``V2Ports(waypoints=...)`` - ход сверяет точки поездок (ядро 0.7.138).

Стенд HIL 18.12.2026 00:22Z: «Поехать: санузел, потом кабинет начальника?» - точки нет, вереница встала вторым шагом.
"""

from __future__ import annotations

import ast
import json
from pathlib import Path
from types import SimpleNamespace

from rob_box_dialog_host import waypoint_registry
from rob_box_dialog_host.waypoint_registry import WaypointRegistry
from rob_box_voice.core import waypoints_feed

NODE = Path(waypoints_feed.__file__).resolve().parents[1] / "dialog_node.py"
MESSAGE = json.dumps({"version": 1, "map": "этаж полный", "frame_id": "map", "stamp": 1.0,
                      "waypoints": [{"name": "холл", "x": 0.2, "y": 0.0, "yaw": 0.0},
                                    {"name": "санузел", "x": 3.1, "y": -1.0, "yaw": 1.5}]}, ensure_ascii=False)


def test_the_topic_is_the_one_the_tool_publishes_and_the_core_reads():
    assert waypoints_feed.TOPIC == waypoint_registry.TOPIC == "/navigation/waypoints"


def test_a_message_of_the_topic_reaches_the_registry_of_the_turn():
    registry = WaypointRegistry()
    waypoints_feed.feeder(registry)(SimpleNamespace(data=MESSAGE))
    assert registry.names() == ("холл", "санузел")


def test_the_node_subscribes_and_gives_the_names_to_the_ports_of_the_personality():
    tree = ast.parse(NODE.read_text(encoding="utf-8"))
    calls = [ast.unparse(node) for node in ast.walk(tree) if isinstance(node, ast.Call)]
    assert ("self.create_subscription(String, waypoints_feed.TOPIC, waypoints_feed.feeder(self._waypoints), "
            "waypoints_feed.latched_qos())") in calls
    ports = [node for node in ast.walk(tree) if isinstance(node, ast.Call) and ast.unparse(node.func) == "V2Ports"
             and any(kw.arg == "performer" for kw in node.keywords)]
    assert len(ports) == 1, "порты Личности (с исполнителем выступлений) - одни"
    assert {kw.arg: ast.unparse(kw.value) for kw in ports[0].keywords}["waypoints"] == "self._waypoints.names"

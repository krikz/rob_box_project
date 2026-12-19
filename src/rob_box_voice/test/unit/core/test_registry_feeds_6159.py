"""Реестры хода Личности (rob_box_project#6159): ``dialog_node`` читает темы точек карты и имён знакомых лиц и отдаёт
их ядру портами ``V2Ports(waypoints=..., people=...)`` - ход сверяет поездки (ядро 0.7.138) и поиск человека (0.7.140)
до вопроса «Поехать: …?» и до выезда.

Стенд HIL 18.12.2026: 00:22Z - «Поехать: санузел, потом кабинет начальника?» (точки нет); 01:40Z -
``find_person(начальник)`` (имени нет). Оба раза вереница встала вторым шагом, поручение «доложи» пропало.
"""

from __future__ import annotations

import ast
import json
from pathlib import Path
from types import SimpleNamespace

from rob_box_dialog_host import people_registry, waypoint_registry
from rob_box_dialog_host.people_registry import PeopleRegistry
from rob_box_dialog_host.waypoint_registry import WaypointRegistry
from rob_box_voice.core import registry_feeds

NODE = Path(registry_feeds.__file__).resolve().parents[1] / "dialog_node.py"
WAYPOINTS = json.dumps({"version": 1, "map": "этаж полный", "frame_id": "map", "stamp": 1.0,
                        "waypoints": [{"name": "холл", "x": 0.2, "y": 0.0, "yaw": 0.0},
                                      {"name": "санузел", "x": 3.1, "y": -1.0, "yaw": 1.5}]}, ensure_ascii=False)
PEOPLE = json.dumps({"version": 1, "stamp": 1.0, "people": [{"name": "Пётр Сергеевич", "aliases": ["Седой усач"]}]},
                    ensure_ascii=False)


def test_the_topics_are_the_ones_the_owners_publish_and_the_core_reads():
    assert registry_feeds.WAYPOINTS_TOPIC == waypoint_registry.TOPIC == "/navigation/waypoints"
    assert registry_feeds.PEOPLE_TOPIC == people_registry.TOPIC == "/perception/people/names"


def test_messages_of_the_topics_reach_the_registries_of_the_turn():
    points, people = WaypointRegistry(), PeopleRegistry()
    registry_feeds.feeder(points)(SimpleNamespace(data=WAYPOINTS))
    registry_feeds.feeder(people)(SimpleNamespace(data=PEOPLE))
    assert points.names() == ("холл", "санузел")
    assert people.names() == ("Пётр Сергеевич", "Седой усач")


def test_the_node_subscribes_and_gives_the_names_to_the_ports_of_the_personality():
    tree = ast.parse(NODE.read_text(encoding="utf-8"))
    calls = [ast.unparse(node) for node in ast.walk(tree) if isinstance(node, ast.Call)]
    for topic, registry in (("WAYPOINTS_TOPIC", "_waypoints"), ("PEOPLE_TOPIC", "_people")):
        assert (f"self.create_subscription(String, registry_feeds.{topic}, registry_feeds.feeder(self.{registry}), "
                "registry_feeds.latched_qos())") in calls
    ports = [node for node in ast.walk(tree) if isinstance(node, ast.Call) and ast.unparse(node.func) == "V2Ports"
             and any(kw.arg == "performer" for kw in node.keywords)]
    assert len(ports) == 1, "порты Личности (с исполнителем выступлений) - одни"
    keywords = {kw.arg: ast.unparse(kw.value) for kw in ports[0].keywords}
    assert keywords["waypoints"] == "self._waypoints.names" and keywords["people"] == "self._people.names"

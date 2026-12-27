"""Реестры хода Личности (rob_box_project#6159): ``dialog_node`` читает темы точек карты и имён знакомых лиц и отдаёт
их ядру портами ``V2Ports(waypoints=..., people=...)`` - ход сверяет поездки (ядро 0.7.138) и поиск человека (0.7.140)
до вопроса «Поехать: …?» и до выезда.

Стенд HIL 18.12.2026: 00:22Z - «Поехать: санузел, потом кабинет начальника?» (точки нет); 01:40Z -
``find_person(начальник)`` (имени нет). Оба раза вереница встала вторым шагом, поручение «доложи» пропало.

Третий порт - ``map_items`` (#4369): клички предметов карты, без них «поезжай к Барсику» не открыло бы ходу тулы
предметов - слова «диван» в просьбе нет. Этот же порт у чата Telegram: «покажи Барсика».
"""

from __future__ import annotations

import ast
import json
import math
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace

import pytest
from rob_box_dialog.later import Later
from rob_box_dialog_host import later_registry, later_turns, map_item_registry, people_registry, trip_left, waypoint_registry
from rob_box_dialog_host.map_item_registry import MapItemRegistry
from rob_box_dialog_host.people_registry import PeopleRegistry
from rob_box_dialog_host.robot_pose import RobotPose
from rob_box_dialog_host.trip_left import TripLeft
from rob_box_dialog_host.waypoint_registry import WaypointRegistry
from rob_box_nav_common import map_layer_status
from rob_box_voice.core import registry_feeds

NODE = Path(registry_feeds.__file__).resolve().parents[1] / "dialog_node.py"
WAYPOINTS = json.dumps({"version": 1, "map": "этаж полный", "frame_id": "map", "stamp": 1.0,
                        "waypoints": [{"name": "холл", "x": 0.2, "y": 0.0, "yaw": 0.0},
                                      {"name": "санузел", "x": 3.1, "y": -1.0, "yaw": 1.5}]}, ensure_ascii=False)
PEOPLE = json.dumps({"version": 1, "stamp": 1.0, "people": [{"name": "Пётр Сергеевич", "aliases": ["Седой усач"]}]},
                    ensure_ascii=False)
COUCH = {"item_id": "couch-1", "class_name": "couch", "state": map_layer_status.CONFIRMED,
         "portrait": {"features": ["рыжая обивка"], "nickname": "Барсик", "former": ["Рыжик"]}}
MAP_ITEMS = map_layer_status.payload(1.0, "place-home", True, "", [COUCH])


def test_the_topics_are_the_ones_the_owners_publish_and_the_core_reads():
    assert registry_feeds.WAYPOINTS_TOPIC == waypoint_registry.TOPIC == "/navigation/waypoints"
    assert registry_feeds.PEOPLE_TOPIC == people_registry.TOPIC == "/perception/people/names"
    assert registry_feeds.MAP_ITEMS_TOPIC == map_item_registry.TOPIC == map_layer_status.TOPIC == "/map_layer/items"
    assert registry_feeds.TRIP_LEFT_TOPIC == trip_left.TOPIC == "/navigation/trip_left"
    assert registry_feeds.LATER_TOPIC == later_turns.TOPIC == "/dialog/later"
    assert registry_feeds.LATER_PLAN_TOPIC == later_registry.TOPIC == "/dialog/later/list"
    assert registry_feeds.POSE_TOPIC == "/rtabmap/localization_pose", "издатель - rtabmap, кадр map"


def test_messages_of_the_topics_reach_the_registries_of_the_turn():
    points, people, items = WaypointRegistry(), PeopleRegistry(), MapItemRegistry()
    registry_feeds.feeder(points)(SimpleNamespace(data=WAYPOINTS))
    registry_feeds.feeder(people)(SimpleNamespace(data=PEOPLE))
    registry_feeds.feeder(items)(SimpleNamespace(data=MAP_ITEMS))
    assert points.names() == ("холл", "санузел")
    assert people.names() == ("Пётр Сергеевич", "Седой усач")
    assert items.names() == ("Барсик", "Рыжик"), "нынешняя кличка и прежняя"


def test_nicknames_are_read_from_the_item_as_the_layer_writes_it():
    """Предмет собран из ``MapItem`` ноды слоя: переименуют в нём поле - упадёт здесь, а не на роботе."""
    model = pytest.importorskip("rob_box_perception.map_layer.model", reason="rob_box_perception не в PYTHONPATH")
    portrait = model.Portrait(("рыжая обивка",), "Барсик", model.HUMAN, ("Рыжик",))
    couch = model.MapItem("a1", "couch", model.CONFIRMED, 6.0, 0.0, 1.8, 5, 1.0, 2.0, portrait=portrait)
    items = MapItemRegistry()
    registry_feeds.feeder(items)(SimpleNamespace(data=map_layer_status.payload(2.0, "home", True, "", [asdict(couch)])))
    assert items.names() == ("Барсик", "Рыжик")


def test_way_left_of_the_trip_reaches_the_turn():
    left = TripLeft()
    registry_feeds.feeder(left)(SimpleNamespace(data=trip_left.payload(None, started=True)))
    assert left.starts == 1 and left.meters() is None
    registry_feeds.feeder(left)(SimpleNamespace(data=trip_left.payload(12.5)))
    assert left.meters() == 12.5
    registry_feeds.feeder(left)(SimpleNamespace(data=trip_left.payload(None)))
    assert left.meters() is None, "поездка кончилась"


def test_what_is_planned_reaches_the_turn():
    """«Хватит, больше не объезжай, отмени» (ADR-0182): без списка робот останавливался, а через десять минут ехал снова."""
    plan = later_registry.LaterRegistry()
    book = Later("", tell=lambda deeds: registry_feeds.feeder(plan)(SimpleNamespace(data=deeds)))
    book.call({"do": "act", "when": "каждые 10 минут", "what": "объезжай этаж", "promise": "буду объезжать этаж"})
    assert [deed.again for deed in plan.planned()] == ["каждые десять минут"]


def pose_message(variance=0.01):
    """``geometry_msgs/PoseWithCovarianceStamped``: робот в (4.5, 1.5), повёрнут на 90° влево."""
    half = math.sqrt(0.5)
    pose = SimpleNamespace(position=SimpleNamespace(x=4.5, y=1.5, z=0.0),
                           orientation=SimpleNamespace(x=0.0, y=0.0, z=half, w=half))
    return SimpleNamespace(pose=SimpleNamespace(pose=pose, covariance=[variance] + [0.0] * 35))


def test_the_place_of_the_robot_reaches_the_turn():
    """По нему робот возвращается, откуда послали (ADR-0165 §9.7); rtabmap ещё не нашёл себя (9999) - места нет."""
    pose = RobotPose()
    registry_feeds.pose_feeder(pose)(pose_message())
    assert pose.spot() == pytest.approx((4.5, 1.5, math.pi / 2))
    registry_feeds.pose_feeder(pose)(pose_message(variance=9999.0))
    assert pose.spot() is None


def ports_of(tree, marker):
    """Аргументы того ``V2Ports(...)``, у которого есть ``marker``: портов в узле двое, Личности и чата."""
    found = [node for node in ast.walk(tree) if isinstance(node, ast.Call) and ast.unparse(node.func) == "V2Ports"
             and any(kw.arg == marker for kw in node.keywords)]
    assert len(found) == 1
    return {kw.arg: ast.unparse(kw.value) for kw in found[0].keywords}


def test_the_node_subscribes_and_gives_the_names_to_the_ports_of_the_personality():
    tree = ast.parse(NODE.read_text(encoding="utf-8"))
    calls = [ast.unparse(node) for node in ast.walk(tree) if isinstance(node, ast.Call)]
    for topic, registry in (("WAYPOINTS_TOPIC", "_waypoints"), ("PEOPLE_TOPIC", "_people"),
                            ("MAP_ITEMS_TOPIC", "_map_items")):
        assert (f"self.create_subscription(String, registry_feeds.{topic}, registry_feeds.feeder(self.{registry}), "
                "registry_feeds.latched_qos())") in calls
    assert ("self.create_subscription(String, registry_feeds.TRIP_LEFT_TOPIC, "
            "registry_feeds.feeder(self._trip_left), 5)") in calls, "«поехал» и конец прежней поездки приходят разом"
    ports = ports_of(tree, "performer")  # исполнитель выступлений есть только у Личности
    assert ports["trip_left"] == "self._trip_left.meters"
    assert ports["trip_starts"] == "lambda: self._trip_left.starts"
    assert ports["waypoints"] == "self._waypoints.names" and ports["people"] == "self._people.names"
    assert ports["map_items"] == "self._map_items.names"


def test_chat_knows_the_same_nicknames():
    """«Покажи Барсика» в чате: без клички ядро не дало бы ходу тулы предметов - слова «диван» в просьбе нет."""
    ports = ports_of(ast.parse(NODE.read_text(encoding="utf-8")), "agent")
    assert (ports["agent"], ports["map_items"]) == ("kn.TEXT_CHANNEL_AGENT", "node._map_items.names")


def test_voice_and_chat_return_to_one_place():
    """«Съезди в холл» сказали голосом, «вернись обратно» написали в чат: место старта одно (ADR-0165 §9.7)."""
    tree = ast.parse(NODE.read_text(encoding="utf-8"))
    calls = [ast.unparse(node) for node in ast.walk(tree) if isinstance(node, ast.Call)]
    assert ("self.create_subscription(PoseWithCovarianceStamped, registry_feeds.POSE_TOPIC, "
            "registry_feeds.pose_feeder(pose), 1)") in calls
    assert ports_of(tree, "performer")["way_back"] == "self._way_back"
    chat = ports_of(tree, "agent")
    assert (chat["way_back"], chat["waypoints"]) == ("node._way_back", "node._waypoints.names")


def test_voice_and_chat_ask_before_a_trip_by_one_mode():
    """«Не переспрашивай», сказанное голосом, - и для чата (ADR-0165 §9.3): режим у портов один."""
    tree = ast.parse(NODE.read_text(encoding="utf-8"))
    assert ports_of(tree, "performer")["trip_confirm"] == "self._trip_confirm"
    assert ports_of(tree, "agent")["trip_confirm"] == "node._trip_confirm"


def test_voice_and_chat_know_what_is_planned_each_with_its_own_reminders():
    tree = ast.parse(NODE.read_text(encoding="utf-8"))
    calls = [ast.unparse(node) for node in ast.walk(tree) if isinstance(node, ast.Call)]
    assert ("self.create_subscription(String, registry_feeds.LATER_PLAN_TOPIC, registry_feeds.feeder(self._later_plan), "
            "registry_feeds.latched_qos())") in calls
    assert "self.create_subscription(String, registry_feeds.LATER_TOPIC, functools.partial(on_later, self), 10)" in calls
    assert ports_of(tree, "performer")["planned"] == "self._later_plan.planned"
    assert ports_of(tree, "agent")["planned"] == "functools.partial(node._later_plan.planned, channel_ref(chat_id))"

"""``look_where_pointed``: «посмотри туда» - посмотрел на руку, повернулся и сказал, что там (#7602).

Контракт:
  1. Поворачивается к тому, на что показали, а не туда, куда смотрит рука: человек стоит не там, где робот.
  2. Знакомый предмет или точку называет - словами и полем ``target``; пустой пол - «Смотрю туда…».
  3. Уже смотрит туда - не крутится. Тесно - говорит, но что там, всё равно назовёт.
  4. Где стоит, не знает - повернётся по одной руке.
  5. Не поняли руку, руль занят, «стой» - не поворачивается.
"""

from __future__ import annotations

import math
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import motion_calls
from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_mcp_tools.waypoint_store import WaypointStore

from .._ros_stubs import RosStubs
from ..unit.core.test_pointing import on_floor, person
from .test_go_where_pointed import MAN, ROBOT, SOFA, Room, by_robot, shows

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import look_where_pointed as tool_module
    from rob_box_mcp_tools.tools import shown_hand
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit


class Wheels:
    """``behavior_server``: на сколько повернули и чем это кончилось."""

    def __init__(self):
        self.turns, self.outcome = [], MCPToolResult(success=True, data={"behavior": "spin"})

    def spin(self, angle):
        self.turns.append(round(math.degrees(angle)))
        return self.outcome


@pytest.fixture
def robot(monkeypatch):
    store = WaypointStore(db_path=":memory:")
    store.set_active_map(store.create_map("дом", db_path="/maps/place-home.db"))
    store.save_waypoint("кухня", 4.0, 1.5, 0.5, frame_id="map")
    monkeypatch.setattr(shown_hand, "LOOK_S", 1.5)
    monkeypatch.setattr(shown_hand, "ASK_S", 0.3)

    def build(room, pose=MapPose("ok", x=ROBOT[0], y=ROBOT[1], theta=ROBOT[2])):
        node = MagicMock()
        for name in ("count_publishers", "create_subscription", "destroy_subscription"):
            setattr(node, name, getattr(room, name))
        layer = {"map": "place-home", "items": [SOFA], "walls": []}
        tool = tool_module.LookWherePointedTool(node, store, lambda: pose, lambda: layer, room.say)
        tool.behaviors, tool.nav_cancel_client = Wheels(), None
        tool.twist_locks = SimpleNamespace(block=lambda: None)
        return tool

    yield build
    store.close()


def toward(x, y):
    """Сколько градусов от курса робота до места карты."""
    forward, left = by_robot(x, y)
    return round(math.degrees(math.atan2(left, forward)))


def test_turns_to_the_sofa_and_names_it(robot):
    """Рука показывает от человека, а поворачиваться надо от себя."""
    room = Room(shows(SOFA["x"], SOFA["y"]))
    tool = robot(room)
    result = tool.execute()
    assert result.success and result.data["summary"] == "Там диван." == result.message
    assert tool.behaviors.turns == [toward(SOFA["x"], SOFA["y"])] and room.listening == 0
    assert result.data["target"] == "диван" and result.data["kind"] == "turn" and room.said == []


def test_the_place_with_a_name(robot):
    tool = robot(Room(shows(4.0, 1.5)))
    result = tool.execute()
    assert result.data["summary"] == "Там точка «кухня»." and tool.behaviors.turns == [toward(4.0, 1.5)]


def test_nothing_known_is_there(robot):
    tool = robot(Room(shows(2.6, 1.2)))
    result = tool.execute()
    assert result.data["summary"] == "Смотрю туда, куда ты показал." and result.data["target"] == ""
    assert abs(tool.behaviors.turns[0] - toward(2.6, 1.2)) <= 6


def test_already_looks_there(robot):
    """За спиной у человека, прямо перед роботом: крутиться незачем."""
    tool = robot(Room(shows(1.0, 4.6)))
    result = tool.execute()
    assert result.success and tool.behaviors.turns == [] and result.data["turned_deg"] == 0


def test_there_is_no_room_to_turn(robot):
    tool = robot(Room(shows(SOFA["x"], SOFA["y"])))
    tool.behaviors.outcome = MCPToolResult(success=False, error=ao.NAV_ABORTED, data={"blocked": True})
    result = tool.execute()
    assert not result.success and result.data["summary"] == (
        "Не повернулся туда: тесно, в развороте препятствие. А там диван.")


def test_lost_robot_turns_by_the_hand_alone(robot):
    """Карты нет: предмета не назовёт, а посмотреть - посмотрит."""
    tool = robot(Room(shows(SOFA["x"], SOFA["y"])), pose=MapPose("no_tf"))
    result = tool.execute()
    assert result.success and result.data["target"] == ""
    assert abs(tool.behaviors.turns[0] - toward(SOFA["x"], SOFA["y"])) <= 25, "дивана не знает - смотрит на три метра по руке"


@pytest.mark.parametrize("scene, reason", [
    (lambda room, number: (), "nobody"),
    (lambda room, number: (person(MAN, on_floor(3.0, 2.0), hang=True),), "no_hand"),
    (lambda room, number: (person((1.0, 0.0), on_floor(3.0, 2.0), hang=True),), "too_close"),
])
def test_the_hand_is_not_understood(robot, scene, reason):
    tool = robot(Room(scene))
    result = tool.execute()
    assert (result.success, result.error, tool.behaviors.turns) == (False, reason, [])
    assert result.data["summary"] == f"{shown_hand.WHY[reason]}.", "места словом не просит: ехать никуда не надо"


def test_the_hands_on_the_wheel_are_heard_first(robot):
    room = Room(shows(4.0, 1.5))
    tool = robot(room)
    tool.twist_locks = SimpleNamespace(block=lambda: ao.NAV_LOCK_HELD)
    assert not tool.execute().success and tool.behaviors.turns == [] and room.listening == 0


def test_stop_ends_the_waiting_for_the_hand(robot, monkeypatch):
    monkeypatch.setattr(shown_hand, "LOOK_S", 30.0)
    tool = robot(Room(lambda room, number: (person(MAN, on_floor(3.0, 2.0), hang=True),)))
    threading.Timer(0.5, motion_calls.CALLS.stop).start()
    result = motion_calls.run("look_where_pointed", tool.execute)
    assert result.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED and tool.behaviors.turns == []

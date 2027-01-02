"""``go_where_pointed``: «поезжай туда» - посмотрел на руку, сказал куда и поехал (#7602).

Контракт:
  1. Показали на диван - едет к дивану, на точку - к точке, в пустое место - туда, а занято - рядом.
  2. Говорит, куда едет, до поездки.
  3. Не показывают - один раз просит показать и ждёт; дождался - едет.
  4. Отказ - до поездки и своей причиной: поза выключена, никого нет, глубины нет, руки не видно, не заехать.
  5. «Стой» кончает и ожидание руки.
"""

from __future__ import annotations

import math
import threading
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import motion_calls
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_mcp_tools.waypoint_store import WaypointStore
from rob_box_nav_common import map_layer_status, people_pose

from .._ros_stubs import RosStubs
from ..unit.core.test_pointing import frame, on_floor, person
from ..unit.core.test_sound_floor import BODY

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import go_where_pointed as tool_module
    from rob_box_mcp_tools.tools import shown_hand
    from rob_box_mcp_tools.tools.approach import PathVerdict
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

#: Робот на карте, в метре от её начала, и смотрит на север; человек - в трёх метрах перед ним.
ROBOT = (1.0, 0.0, math.pi / 2)
MAN = (3.0, 0.0)
SOFA = {
    "item_id": "couch@-1.0,4.0", "class_name": "couch", "state": map_layer_status.CONFIRMED, "x": -1.0, "y": 4.0, "extent_m": 1.6,
    "last_seen": 0.0, "seen_from": [{"x": 1.0, "y": 2.0, "yaw": 0.0}],
}


def by_robot(x, y):
    """Место карты - в осях робота: вперёд и влево."""
    dx, dy = x - ROBOT[0], y - ROBOT[1]
    return dy, -dx


class Room:
    """Комната: человек и его рука, а ещё Nav2, костмап и планировщик."""

    def __init__(self, scene):
        self.scene, self.goals, self.said, self.listening = scene, [], [], 0
        self.pose_on, self.taken, self.reachable = True, lambda x, y: False, True

    # поза людей: узел зрения шлёт кадры, пока их слушают
    def count_publishers(self, topic):
        return int(self.pose_on and topic == people_pose.TOPIC)

    def create_subscription(self, _type, topic, callback, _qos, **_):
        if topic == people_pose.TOPIC:  # замки руля и сторожа слушают своё
            self.listening += 1
            threading.Thread(target=self._film, args=(callback,), daemon=True).start()
        return topic

    def destroy_subscription(self, topic):
        self.listening -= topic == people_pose.TOPIC

    def _film(self, callback):
        for number in range(200):
            if not self.listening:
                return
            people = self.scene(self, number)
            if people is not None:
                callback(SimpleNamespace(data=people_pose.payload(frame(number * 0.2, *people))))
            threading.Event().wait(0.01)

    def say(self, words):
        self.said.append(words)

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        position, way = goal.pose.pose.position, goal.pose.pose.orientation
        self.goals.append((position.x, position.y, 2.0 * math.atan2(way.z, way.w)))
        return Done(SimpleNamespace(
            accepted=True, get_result_async=lambda: Done(SimpleNamespace(status=ao.GOAL_STATUS_SUCCEEDED)),
            cancel_goal_async=lambda: None,
        ))

    def body(self):
        return BODY

    def costs(self, points, frame_id):
        return [254.0 if self.taken(x, y) else 0.0 for x, y in points]

    @contextmanager
    def session(self):
        yield lambda goal, heading, frame_id: PathVerdict(self.reachable, math.dist(ROBOT[:2], goal), (ROBOT[:2], goal))


class Done:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


def shows(x, y):
    """Человек показывает на место карты с первого кадра."""
    someone = person(MAN, on_floor(*by_robot(x, y)))
    return lambda room, number: (someone,)


@pytest.fixture
def robot(monkeypatch):
    store = WaypointStore(db_path=":memory:")
    store.set_active_map(store.create_map("дом", db_path="/maps/place-home.db"))
    store.save_waypoint("кухня", 4.0, 1.5, 0.5, frame_id="map")
    monkeypatch.setattr(ao, "NAV_INSTANT_S", 0.0)
    monkeypatch.setattr(shown_hand, "LOOK_S", 1.5)
    monkeypatch.setattr(shown_hand, "ASK_S", 0.3)

    def build(room, layer=None):
        node = MagicMock()
        for name in ("count_publishers", "create_subscription", "destroy_subscription"):
            setattr(node, name, getattr(room, name))
        layer = {"map": "place-home", "items": [SOFA], "walls": []} if layer is None else layer
        tool = tool_module.GoWherePointedTool(
            node, store, lambda: MapPose("ok", x=ROBOT[0], y=ROBOT[1], theta=ROBOT[2]), lambda: layer, room.say, costmap=room, path_check=room
        )
        tool.nav_client = room
        tool.controller_halt = lambda reason, rounds=1: ao.CANCEL_NO_ACTIVE_GOAL
        tool.twist_locks = SimpleNamespace(block=lambda: None)
        tool.localization_watch = tool.goal_watch = None
        return tool

    yield build
    store.close()


def test_pointed_at_the_sofa_and_drives_to_it(robot):
    room = Room(shows(SOFA["x"], SOFA["y"]))
    result = robot(room).execute()
    assert result.success and room.said == ["Еду к предмету «диван»."]
    assert result.data["summary"] == "Подъехал к предмету «диван»."
    [(x, y, _heading)] = room.goals
    assert math.dist((x, y), (SOFA["x"], SOFA["y"])) < 1.9 and room.listening == 0, "встал у дивана, за людьми больше не смотрит"


def test_pointed_at_the_place_with_a_name(robot):
    room = Room(shows(4.0, 1.5))
    result = robot(room).execute()
    assert room.said == ["Еду к точке «кухня»."] and result.data["summary"] == "Подъехал к точке «кухня»."
    assert room.goals == [pytest.approx((4.0, 1.5, 0.5))]


def test_pointed_at_the_bare_floor(robot):
    room = Room(shows(2.6, 1.2))
    result = robot(room, layer={"map": "place-home", "items": [], "walls": []}).execute()
    assert result.success and room.said == ["Еду туда."] and result.data["summary"] == "Подъехал к месту, куда ты показал."
    assert math.dist(room.goals[0][:2], (2.6, 1.2)) < 0.3


def test_the_shown_place_is_taken_then_beside_it(robot):
    room = Room(shows(2.6, 1.2))
    room.taken = lambda x, y: math.dist((x, y), (2.6, 1.2)) < 0.45
    assert robot(room).execute().success
    assert 0.3 < math.dist(room.goals[0][:2], (2.6, 1.2)) < 1.1


def test_nobody_points_then_he_is_asked_once(robot):
    """Просит показать один раз; показал - едет."""
    idle, there = person(MAN, on_floor(3.0, 2.0), hang=True), person(MAN, on_floor(*by_robot(SOFA["x"], SOFA["y"])))
    room = Room(lambda room, number: (there,) if room.said else (idle,))
    assert robot(room).execute().success
    assert room.said == [shown_hand.ASK, "Еду к предмету «диван»."]


@pytest.mark.parametrize(
    "scene, reason, said",
    [
        (lambda room, number: (), "nobody", shown_hand.ASK),
        (lambda room, number: None, "nobody", shown_hand.ASK),
        (lambda room, number: (person(MAN, on_floor(3.0, 2.0), deep=False),), "no_depth", shown_hand.ASK),
        (lambda room, number: (person(MAN, on_floor(3.0, 2.0), hang=True),), "no_hand", shown_hand.ASK),
        (lambda room, number: (person((1.0, 0.0), on_floor(3.0, 2.0), hang=True),), "too_close", shown_hand.STEP_BACK),
    ],
    ids=["никого", "камера молчит", "без глубины", "рука опущена", "стоит вплотную"],
)
def test_why_it_did_not_go(robot, scene, reason, said):
    room = Room(scene)
    result = robot(room).execute()
    assert (result.success, result.error, room.goals, room.listening) == (False, reason, [], 0)
    assert result.data["summary"].startswith(shown_hand.WHY[reason]) and "азови место" in result.data["summary"]
    assert room.said == [said]


def test_the_pose_is_off(robot):
    room = Room(shows(4.0, 1.5))
    room.pose_on = False
    result = robot(room).execute()
    assert (result.error, room.said, room.goals) == ("pose_off", [], []) and "Назови место" in result.message


@pytest.mark.parametrize("taken, reachable, reason", [(True, True, "no_room"), (False, False, "no_path")])
def test_there_is_no_way_there(robot, taken, reachable, reason):
    room = Room(shows(2.6, 1.2))
    room.taken, room.reachable = lambda x, y: taken, reachable
    result = robot(room).execute()
    assert (result.success, result.error, room.goals, room.said) == (False, reason, [], [])


def test_the_hands_on_the_wheel_are_heard_first(robot):
    room = Room(shows(4.0, 1.5))
    tool = robot(room)
    tool.twist_locks = SimpleNamespace(block=lambda: ao.NAV_LOCK_HELD)
    result = tool.execute()
    assert not result.success and room.goals == [] and room.said == []


def test_stop_ends_the_waiting_for_the_hand(robot, monkeypatch):
    monkeypatch.setattr(shown_hand, "LOOK_S", 30.0)
    room = Room(lambda room, number: (person(MAN, on_floor(3.0, 2.0), hang=True),))
    tool = robot(room)
    threading.Timer(0.5, motion_calls.CALLS.stop).start()
    result = motion_calls.run("go_where_pointed", tool.execute)
    assert result.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED and room.goals == [] and room.listening == 0


def test_the_layer_of_another_map_is_not_believed(robot):
    """Предметы отмечены на другой карте: едем к точке или на пол, а не к чужому дивану."""
    room = Room(shows(SOFA["x"], SOFA["y"]))
    assert robot(room, layer={"map": "place-dacha", "items": [SOFA], "walls": []}).execute().success
    assert room.said == ["Еду туда."]

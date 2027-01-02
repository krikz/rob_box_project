"""``find_sound``: послушал, отъехал, послушал - нашёл, подъехал и сказал где (#7608).

Контракт:
  1. Источник в соседней комнате слышно от двери: робот едет за дверь и находит его, а не дверь.
  2. Ищет то, что просили: чужой звук не сбивает. Не узнал за всё время - верит тому, что слышно.
  3. Отказ - до первой поездки и своей причиной: слух выключен, поворот платы не узнан, поза или костмап молчат, руль занят.
  4. Тихо на двух местах подряд - поиск кончен. «Стой» кончает поиск и тогда, когда робот стоит и слушает.
  5. Не подъехать - всё равно говорит, где слышал.
"""

from __future__ import annotations

import math
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import motion_calls
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import sound_search
from rob_box_mcp_tools.core.board_turn import Turn
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_mcp_tools.waypoint_store import WaypointStore
from rob_box_nav_common import map_layer_status
from rob_box_nav_common.heard_status import HeardStatus
from rob_box_nav_common.sound_words import WORDS

from .._ros_stubs import RosStubs
from ..test_board_turn import beam
from ..unit.core.test_sound_floor import BODY, grid_of

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import find_sound as tool_module
    from rob_box_mcp_tools.tools.approach import PathVerdict
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

NOW = 1_798_800_000.0
TURN = Turn(math.radians(73.0))
EVERYWHERE = (1.0 / 180,) * 180
#: Стена между комнатами и дверь в ней (``HOME``), м.
WALL_X, DOOR_Y = (4.5, 5.0), (2.0, 3.0)
GRID = grid_of()
FRIDGE = {
    "item_id": "refrigerator@8.6,4.2", "class_name": "refrigerator", "state": map_layer_status.CONFIRMED,
    "x": 8.6, "y": 4.2, "extent_m": 0.7, "last_seen": NOW - 600.0, "seen_from": [{"x": 7.0, "y": 3.0, "yaw": 0.0}],
}


class Flat:
    """Квартира ``HOME`` и робот в ней: он и Nav2, и костмап, и планировщик, и ухо."""

    def __init__(self, source, at=(1.5, 1.5), sounds=("alarm",), seed=1):
        self.source, self.at, self.sounds = source, (*at, 0.0), sounds
        self.goals, self.stops = [], 0
        self.statuses, self.works, self.fits = [None], lambda: True, True
        self._luck = np.random.default_rng(seed)

    def pose(self):
        x, y, theta = self.at
        return MapPose("ok", x=x, y=y, theta=theta)

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        position, way = goal.pose.pose.position, goal.pose.pose.orientation
        self.at = (position.x, position.y, 2.0 * math.atan2(way.z, way.w))
        self.goals.append(self.at)
        return Done(SimpleNamespace(
            accepted=True, get_result_async=lambda: Done(SimpleNamespace(status=ao.GOAL_STATUS_SUCCEEDED)),
            cancel_goal_async=lambda: None,
        ))

    def body(self):
        return BODY

    def whole(self, frame_id):
        return GRID

    def costs(self, points, frame_id):
        return [float(GRID.costs[int(x / GRID.cell_m), int(y / GRID.cell_m)]) if self.fits else 254.0 for x, y in points]

    @contextmanager
    def session(self):
        yield lambda goal, heading, frame_id: PathVerdict(True, math.dist(self.at[:2], goal), (self.at[:2], goal))

    def heard_from(self, x, y):
        """Откуда звук слышен в этой точке: от источника, а из-за стены - из двери."""
        if (x < WALL_X[0]) == (self.source[0] < WALL_X[0]):
            return self.source
        near = WALL_X[0] if x < WALL_X[0] else WALL_X[1]
        crossing = y + (self.source[1] - y) * (near - x) / (self.source[0] - x)
        return self.source if DOOR_Y[0] < crossing < DOOR_Y[1] else (near, min(max(crossing, DOOR_Y[0]), DOOR_Y[1]))

    def heard(self):
        x, y, theta = self.at
        forward, left = sound_search.MICROPHONES
        ear_x = x + math.cos(theta) * forward - math.sin(theta) * left
        ear_y = y + math.sin(theta) * forward + math.cos(theta) * left
        from_x, from_y = self.heard_from(ear_x, ear_y)
        side = math.atan2(from_y - ear_y, from_x - ear_x) - theta - TURN.yaw + math.radians(self._luck.normal(0.0, 3.0))
        return HeardStatus(NOW, 4.0, -60.0, True, beam(side), self.sounds)

    def after(self, moment, wait_s, good):
        """Отрезки этой остановки по очереди: ``None`` - правда, остальные - как заданы."""
        self.stops += 1
        return next((status for status in map(self._status, self.statuses) if good(status)), None)

    def _status(self, status):
        return self.heard() if status is None else status


class Done:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


@pytest.fixture
def robot(monkeypatch):
    """Собирает тул над квартирой: на карте точка «кухня», в слое предметов - холодильник."""
    store = WaypointStore(db_path=":memory:")
    store.set_active_map(store.create_map("дом", db_path="/maps/place-home.db"))
    store.save_waypoint("кухня", 7.5, 3.0, 0.0, frame_id="map")
    monkeypatch.setattr(ao, "NAV_INSTANT_S", 0.0)  # заглушка Nav2 отвечает сразу, а робот «ехал»

    def build(flat, turn=TURN, pose=None):
        tool = tool_module.FindSoundTool(
            MagicMock(), store, pose or flat.pose, lambda: {"items": [FRIDGE]}, flat,
            turn=lambda: turn, clock=lambda: NOW, costmap=flat, path_check=flat,
        )
        tool.nav_client = flat
        tool.controller_halt = lambda reason, rounds=1: ao.CANCEL_NO_ACTIVE_GOAL
        tool.twist_locks = SimpleNamespace(block=lambda: None)
        tool.localization_watch = tool.goal_watch = None
        return tool

    yield build
    store.close()


@pytest.mark.parametrize("seed", range(4))
def test_finds_the_sound_in_the_next_room_and_drives_up_to_it(robot, seed):
    flat = Flat(source=(8.5, 4.2), seed=seed)
    result = robot(flat).execute(sound="писк")
    assert result.success and result.message == "Нашёл: писк - рядом холодильник, у точки «кухня»"
    assert result.data["summary"] == f"{result.message}." and result.data["found"]
    assert math.dist((result.data["x"], result.data["y"]), flat.source) < 0.5
    assert result.data["stops"] <= sound_search.STOPS and len(flat.goals) == result.data["stops"]
    x, y, theta = flat.at
    assert math.dist((x, y), flat.source) < 1.6, "подъехал"
    assert abs(math.remainder(theta - math.atan2(flat.source[1] - y, flat.source[0] - x), math.tau)) < 0.6, "и смотрит туда"


def test_an_echo_that_looked_like_the_place_is_checked_from_near(robot):
    """С двух первых мест слышно отражение от стены: точка сошлась не там. Подъехал, прислушался - не здесь, нашёл дальше."""
    flat = Flat(source=(3.8, 4.0))
    flat.at = (3.5, 2.5, 0.0)
    truth = flat.heard_from
    flat.heard_from = lambda x, y: (0.6, 1.0) if flat.stops <= 2 else truth(x, y)
    result = robot(flat).execute(sound="писк")
    assert result.success and result.data["found"] and result.data["stops"] > 3
    assert math.dist((result.data["x"], result.data["y"]), flat.source) < 0.5


def test_another_sound_does_not_lead_astray(robot):
    """Пока ищет писк, в той же комнате лает собака: слушает дальше, пока не услышит писк."""
    flat = Flat(source=(3.8, 4.0))
    flat.statuses = [HeardStatus(NOW, 4.0, -40.0, True, beam(0.3), ("bark",)), None]
    result = robot(flat).execute(sound="писк")
    assert result.success and math.dist((result.data["x"], result.data["y"]), flat.source) < 0.5


def test_a_battery_running_out_is_a_beep_too(robot):
    """Датчик пикает раз в сорок секунд: у уха этому своё имя, а человек говорит «пищит»."""
    flat = Flat(source=(3.8, 4.0), sounds=("chirp",))
    flat.statuses = [HeardStatus(NOW, 4.0, -40.0, True, beam(0.3), ("bark",)), None]
    result = robot(flat).execute(sound="писк")
    assert result.success and math.dist((result.data["x"], result.data["y"]), flat.source) < 0.5


def test_a_sound_it_cannot_name_is_found_too(robot):
    """Имени ухо не узнало, а потом и вовсе затихло: годится то, что было слышно."""
    flat = Flat(source=(3.8, 4.0), sounds=())
    flat.statuses = [None, HeardStatus(NOW, 4.0, -85.0, True, EVERYWHERE)]
    result = robot(flat).execute(sound="писк")
    assert result.success and result.data["sound"] == "писк"
    assert math.dist((result.data["x"], result.data["y"]), flat.source) < 0.5


def test_nobody_said_what_it_is(robot):
    assert robot(Flat(source=(3.8, 4.0), sounds=("water",))).execute().message.startswith("Нашёл: вода")


def test_silence_ends_the_search(robot):
    flat = Flat(source=(3.8, 4.0))
    flat.statuses = [HeardStatus(NOW, 4.0, -85.0, True, EVERYWHERE)]
    result = robot(flat).execute(sound="писк")
    assert (result.success, result.data["reason"]) == (False, tool_module.SILENT)
    assert result.data["summary"] == "Прислушался и ничего отдельного не услышал: искать нечего."
    assert flat.stops == tool_module.SILENT_STOPS and len(flat.goals) == 1, "послушал ещё с одного места"


def test_no_time_to_go_on_is_told_as_it_is(robot, monkeypatch):
    monkeypatch.setattr(tool_module, "trip_ceiling_s", lambda: 1.0)
    flat = Flat(source=(3.8, 4.0))
    result = robot(flat).execute(sound="писк")
    assert (result.data["reason"], flat.goals) == (tool_module.NOT_FOUND, [])
    assert result.message == "Слышу писк, а откуда - не разобрал"


def test_behind_a_shut_door_it_names_the_room(robot):
    """В соседнюю комнату дороги нет: нашёл не точно, но какая это комната - понятно."""
    flat = Flat(source=(7.5, 3.4))
    way = flat.session

    @contextmanager
    def session():
        with way() as ask:
            yield lambda goal, heading, frame_id: PathVerdict(False) if goal[0] > 4.6 else ask(goal, heading, frame_id)

    flat.session = session
    result = robot(flat).execute(sound="писк")
    assert max(x for x, _, _ in flat.goals) < 4.6
    assert "кухня" in result.data["summary"] and not result.data["found"]


def test_it_says_where_even_if_it_cannot_come_close(robot):
    flat = Flat(source=(3.8, 4.0))
    flat.fits = False
    result = robot(flat).execute(sound="писк")
    assert result.success and result.message == "Нашёл: писк. Ближе не подъехать"


def test_stop_ends_the_search_while_it_listens(robot):
    flat = Flat(source=(8.5, 4.2))
    hear = flat.heard

    def stop_at_second_place():
        if flat.stops == 2:
            motion_calls.CALLS.stop()
        return hear()

    flat.heard = stop_at_second_place
    result = motion_calls.run("find_sound", lambda: robot(flat).execute(sound="писк"))
    assert (result.success, result.data[kn.NAV_OUTCOME_FIELD]) == (False, ao.NAV_CANCELED)
    assert len(flat.goals) == 1, "после «стой» никуда не едет"


@pytest.mark.parametrize(("spoil", "options", "reason"), [
    ({"works": lambda: False}, {}, tool_module.NO_EAR),
    ({}, {"turn": None}, tool_module.NO_TURN),
    ({}, {"pose": lambda: MapPose("no_transform")}, None),
    ({"whole": lambda frame_id: None}, {}, ao.NAV_SERVER_UNAVAILABLE),
])
def test_what_it_cannot_do_it_says_before_the_first_trip(robot, spoil, options, reason):
    flat = Flat(source=(3.8, 4.0))
    for name, value in spoil.items():
        setattr(flat, name, value)
    result = robot(flat, **options).execute(sound="писк")
    assert not result.success and result.data.get("reason") == reason and flat.goals == []


def test_the_model_is_offered_every_sound_worth_a_trip(robot):
    """Редкий писк - тоже «писк», людей ищет find_person, а птицы и гудки - за окном."""
    (sound,) = robot(Flat(source=(3.8, 4.0))).parameters
    not_sought = {"chirp", "speech", "laugh", "sneeze", "typing", "bird", "crow", "horn", "bell"}
    assert set(sound.enum) - set(WORDS.values()) == {"гул"}
    assert set(WORDS.values()) - set(sound.enum) == {WORDS[name] for name in not_sought}


def test_busy_wheel_is_a_refusal(robot):
    flat = Flat(source=(3.8, 4.0))
    tool = robot(flat)
    tool.twist_locks = SimpleNamespace(block=lambda: ao.NAV_LOCK_HELD)
    assert tool.execute().data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD and flat.stops == 0

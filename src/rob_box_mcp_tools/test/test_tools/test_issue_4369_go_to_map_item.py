"""``go_to_map_item``: подъехать к предмету карты и встать к нему лицом (#4369, ADR-0169 §2.5).

Контракт:
  1. Цель Nav2 - свободное место перед предметом, не за стеной от него, курсом на него; данные говорят, к чему поехал
     и куда. Там, где Nav2 остановит робота, он может повернуться.
  2. Подходят несколько - не едет и возвращает их: какой, решает человек. Назвал место рядом, «ближайший» или
     кличку - едет.
  3. Уже у предмета - только повернуться, планировщик не нужен.
  4. Отказ - до цели Nav2, своим видом исхода: руль занят, слой молчит, другая карта, позы нет, такого не отмечено,
     негде встать, не проехать, Nav2 молчит.
"""

from __future__ import annotations

import math
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools.base import ToolExecutionType
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import map_items
from rob_box_mcp_tools.core.map_item_approach import GAPS_M, Body
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_mcp_tools.waypoint_store import WaypointStore
from rob_box_nav_common import map_layer_status

from .._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import map_item_trip as trip
    from rob_box_mcp_tools.tools.approach import PathVerdict
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

NOW = 1_797_984_000.0
HERE = MapPose("ok", x=0.0, y=0.0, theta=0.0)
LOST = MapPose("no_transform")
BODY = Body(radius_m=0.5, cost_limit=150)
#: Самое близкое место у дивана: он в четырёх метрах впереди.
AT_COUCH_M = 4.0 - BODY.radius_m - GAPS_M[0]
FREE, TIGHT, TAKEN, UNKNOWN = 0, 200, 254, 255


def an_item(class_name, x, y, state=map_layer_status.CONFIRMED, seen_from=(0.0, 0.0)):
    """Предмет слоя - только поля, которые читает тул. Видели его от старта робота."""
    return {
        "item_id": f"{class_name}@{x},{y}",
        "class_name": class_name,
        "state": state,
        "x": x,
        "y": y,
        "extent_m": 1.0,
        "last_seen": NOW - 600.0,
        "seen_from": [{"x": seen_from[0], "y": seen_from[1], "yaw": 0.0}],
    }


COUCH = an_item("couch", 4.0, 0.0)
BARSIK = {**COUCH, "portrait": {"nickname": "Барсик", "features": ["рыжая обивка"]}}
OTHER_COUCH = an_item("couch", 0.0, 2.0)
CHAIR = an_item("chair", 0.0, 3.0)
FAR_CHAIR = an_item("chair", 0.0, -5.0)


def the_layer(*items, map_name="place-home", walls=()):
    """Последнее слово слоя карты - тем же путём, что на роботе."""
    return map_layer_status.parse(map_layer_status.payload(NOW, map_name, True, "", items, walls=walls))


class Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


class Nav2:
    """Nav2: принимает цель и тут же отвечает ``status``."""

    def __init__(self, status=ao.GOAL_STATUS_SUCCEEDED):
        self.goals = []
        answer = Future(SimpleNamespace(status=status))
        self._handle = SimpleNamespace(accepted=True, get_result_async=lambda: answer, cancel_goal_async=lambda: None)

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        position, turn = goal.pose.pose.position, goal.pose.pose.orientation
        heading = 2.0 * math.atan2(turn.z, turn.w)
        self.goals.append((goal.pose.header.frame_id, position.x, position.y, heading))
        return Future(self._handle)


class Costmap:
    """Глобальный костмап: ``cost`` - цена точки; ``body`` пуст - о корпусе молчит, ``answers`` - сколько раз назовёт
    цены, прежде чем замолчать."""

    def __init__(self, cost=lambda x, y: FREE, body=BODY, answers=math.inf):
        self._cost = cost
        self._body = body
        self._answers = answers

    def body(self):
        return self._body

    def costs(self, points, frame_id):
        assert frame_id == "map"
        self._answers -= 1
        return None if self._answers < 0 else [self._cost(x, y) for x, y in points]


def road(goal, start=(HERE.x, HERE.y)):
    """Дорога по прямой, точки через 5 см."""
    count = math.ceil(math.dist(start, goal) / 0.05)
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    path = tuple((start[0] + dx * number / count, start[1] + dy * number / count) for number in range(count + 1))
    return PathVerdict(True, math.dist(start, goal), path)


class Planner:
    """Планировщик Nav2: ``answer`` - ответ о точке, без него - дорога по прямой."""

    def __init__(self, answer=road):
        self._answer = answer
        self.asked = []

    @contextmanager
    def session(self):
        yield self._ask

    def _ask(self, goal, heading, frame_id):
        self.asked.append((frame_id, *goal, heading))
        return self._answer(goal)


@pytest.fixture
def store():
    """Реестр: карта «дом», на ней точка «кухня»."""
    registry = WaypointStore(db_path=":memory:")
    registry.set_active_map(registry.create_map("дом", db_path="/maps/place-home.db"))
    registry.save_waypoint("кухня", 0.0, -5.5, 0.0, frame_id="map")
    yield registry
    registry.close()


@pytest.fixture
def robot(store, monkeypatch):
    """Собирает тул: ``robot(слой, …)``; что получил Nav2 - в ``tool.nav_client.goals``."""

    def build(layer, pose=HERE, costmap=None, planner=None, nav2=None, lock=None):
        node = MagicMock()
        node.get_clock.return_value.now.return_value.nanoseconds = int(NOW * 1e9)
        tool = trip.GoToMapItemTool(
            node, store, lambda: pose, lambda: layer, costmap=costmap or Costmap(), path_check=planner or Planner()
        )
        tool.nav_client = nav2 or Nav2()
        tool.twist_locks = SimpleNamespace(block=lambda: lock)
        tool.controller_halt = lambda reason, rounds=1: ao.CANCEL_NO_ACTIVE_GOAL
        tool.localization_watch = None
        tool.goal_watch = None
        return tool

    monkeypatch.setattr(ao, "NAV_INSTANT_S", 0.0)  # заглушка Nav2 отвечает сразу, а робот «ехал»
    return build


# --- Поездка ---------------------------------------------------------------------------------------------------------


def test_drives_to_the_place_in_front_of_the_item_and_faces_it(robot):
    tool = robot(the_layer(COUCH, CHAIR))
    result = tool.execute(target="к дивану")
    assert result.success is True
    assert result.message == "Подъехал к предмету «диван»"
    ((frame_id, x, y, heading),) = tool.nav_client.goals
    assert frame_id == "map"
    assert (x, y) == pytest.approx((AT_COUCH_M, 0.0))
    assert heading == pytest.approx(0.0)


def test_data_say_what_it_drove_to_and_where(robot):
    data = robot(the_layer(COUCH, CHAIR)).execute(target="диван").data
    assert data[kn.NAV_OUTCOME_FIELD] == ao.NAV_SUCCEEDED
    assert data[kn.NAV_TARGET_FIELD] == "диван"
    assert data["item"] == {
        "name": "диван",
        "x": 4.0,
        "y": 0.0,
        "on_place": True,
        "last_seen": "10 минут назад",
        "distance_m": 4.0,
    }
    assert data["goal"] == {"x": AT_COUCH_M, "y": 0.0, "theta": pytest.approx(0.0)}
    assert (data["frame_id"], data["gap_m"], data["path_m"]) == ("map", GAPS_M[0], AT_COUCH_M)
    assert data["goal_checks"] == 1
    assert data["summary"] == "Подъехал к предмету «диван»."


def test_taken_place_gives_way_to_the_next_free_one(robot):
    """Перед диваном столик: место в стороне от него, лицом к дивану."""
    table = Costmap(cost=lambda x, y: TAKEN if 2.9 < x < 3.5 and abs(y) < 0.2 else FREE)
    planner = Planner()
    tool = robot(the_layer(COUCH), costmap=table, planner=planner)
    assert tool.execute(target="диван").success is True
    ((_frame, x, y, heading),) = tool.nav_client.goals
    assert abs(y) >= 0.2
    assert heading == pytest.approx(math.atan2(-y, 4.0 - x))
    assert planner.asked == [("map", x, y, pytest.approx(heading))]


def test_item_is_approached_from_the_side_the_robot_is_on(robot):
    """Диван посреди комнаты видели с двух сторон: объезжать его незачем."""
    couch = {**COUCH, "seen_from": [*COUCH["seen_from"], {"x": 8.0, "y": 0.0, "yaw": 0.0}]}
    pose = MapPose("ok", x=8.0, y=0.0, theta=0.0)
    planner = Planner(lambda goal: road(goal, start=(pose.x, pose.y)))
    tool = robot(the_layer(couch), pose=pose, planner=planner)
    assert tool.execute(target="диван").success is True
    ((_frame, x, _y, heading),) = tool.nav_client.goals
    assert x > 4.0
    assert abs(heading) == pytest.approx(math.pi)


def test_way_around_is_chosen_by_the_planner(robot):
    """Слева от дивана по прямой ближе не всегда: стена там, где планировщик говорит, что дороги нет."""
    planner = Planner(lambda goal: road(goal) if goal[1] < -0.1 else PathVerdict(False))
    tool = robot(the_layer(COUCH), planner=planner)
    result = tool.execute(target="диван")
    ((_frame, x, y, _heading),) = tool.nav_client.goals
    assert y < -0.1
    assert result.data["path_m"] == round(math.hypot(x, y), 2)
    assert result.data["goal_checks"] == len(planner.asked) > 1


@pytest.mark.parametrize("pose", [HERE, MapPose("ok", x=3.45, y=-0.6, theta=0.0)], ids=["far", "right behind the wall"])
def test_place_behind_a_wall_is_not_a_place_at_the_item(robot, pose):
    """Диван у стены, робот за ней: ближе всего к дивану - за стеной, но он от такого места не виден."""
    couch = an_item("couch", 4.0, 0.0, seen_from=(4.0, -3.0))
    wall = Costmap(cost=lambda x, y: TAKEN if 3.6 < x < 3.7 else FREE)
    planner = Planner(lambda goal: road(goal, start=(pose.x, pose.y)))
    tool = robot(the_layer(couch), pose=pose, costmap=wall, planner=planner)
    assert tool.execute(target="диван").success is True
    ((_frame, x, _y, _heading),) = tool.nav_client.goals
    assert x > 3.7


def test_place_where_the_robot_stops_must_let_it_turn(robot):
    """Nav2 до цели не доезжает 0.25 м: на самом месте просторно, а встанет робот в тесноте и не повернётся."""
    legs = Costmap(cost=lambda x, y: TIGHT if 3.07 < x < 3.3 else FREE)
    tool = robot(the_layer(COUCH), costmap=legs)
    result = tool.execute(target="диван")
    ((_frame, x, y, _heading),) = tool.nav_client.goals
    assert (x, y) == pytest.approx((4.0 - BODY.radius_m - GAPS_M[2], 0.0))
    assert result.data["goal_checks"] > 1


def test_silent_planner_does_not_hold_the_trip(robot):
    """Длина пути неизвестна, а дорогу решит Nav2: он и скажет, если не проехать."""
    tool = robot(the_layer(COUCH), planner=Planner(lambda goal: PathVerdict(None)))
    result = tool.execute(target="диван")
    assert result.success is True
    assert len(tool.nav_client.goals) == 1
    assert result.data["path_m"] is None


def test_robot_already_there_only_turns(robot):
    pose = MapPose("ok", x=3.3, y=0.0, theta=math.pi / 2.0)
    planner = Planner()
    tool = robot(the_layer(COUCH), pose=pose, planner=planner)
    result = tool.execute(target="диван")
    assert tool.nav_client.goals == [("map", 3.3, 0.0, pytest.approx(0.0))]
    assert planner.asked == []
    assert (result.data["path_m"], result.data["goal_checks"]) == (0.0, 0)


def test_robot_squeezed_against_the_item_steps_back_to_turn(robot):
    """Вплотную к дивану не повернуться. Отъехать - столько, чтобы Nav2 не счёл цель уже достигнутой."""
    pose = MapPose("ok", x=3.45, y=0.0, theta=math.pi / 2.0)
    couch_side = Costmap(cost=lambda x, y: TIGHT if x > 3.42 else FREE)
    planner = Planner(lambda goal: road(goal, start=(pose.x, pose.y)))
    tool = robot(the_layer(COUCH), pose=pose, costmap=couch_side, planner=planner)
    assert tool.execute(target="диван").success is True
    ((_frame, x, y, _heading),) = tool.nav_client.goals
    assert x <= 3.42
    assert math.dist((x, y), (pose.x, pose.y)) > ao.NAV_XY_TOLERANCE_M


def test_already_standing_is_said_so(robot, monkeypatch):
    monkeypatch.setattr(ao, "NAV_INSTANT_S", 1.0)
    pose = MapPose("ok", x=3.3, y=0.0, theta=0.0)
    result = robot(the_layer(COUCH), pose=pose).execute(target="диван")
    assert result.message == "Уже стою у предмета «диван», смотрю на него"


def test_doubtful_item_is_visited_with_a_doubt(robot):
    """Предмет не нашёлся на месте при последнем взгляде: съездить можно, но сказать об этом надо."""
    couch = an_item("couch", 4.0, 0.0, state=map_layer_status.STALE)
    result = robot(the_layer(couch)).execute(target="диван")
    assert result.success is True
    assert result.message == "Подъехал к предмету «диван». В последний раз я его здесь не нашёл"
    assert result.data["item"]["on_place"] is False


def test_failed_trip_keeps_the_words_of_the_navigation(robot):
    """Исход поездки - Nav2, фраза - та же, что у поездки к точке."""
    result = robot(the_layer(COUCH), nav2=Nav2(ao.GOAL_STATUS_ABORTED)).execute(target="диван")
    outcome = ao.nav_outcome(ao.NAV_ABORTED, ao.GOAL_STATUS_ABORTED)
    assert result.success is False
    assert (result.error, result.message) == (outcome.error, outcome.message)
    assert result.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_ABORTED
    assert result.data["item"]["name"] == "диван"
    assert "summary" not in result.data


@pytest.fixture
def sent(monkeypatch):
    """С чем зовут саму поездку (``tools.navigation``)."""
    calls = []

    def drive(*_args, **kwargs):
        calls.append(kwargs)
        return trip.MCPToolResult(success=True, data=ao.nav_data(ao.NAV_SUCCEEDED, 5.0))

    monkeypatch.setattr(trip, "_send_nav_goal", drive)
    return calls


def test_trip_is_guarded_like_a_trip_to_a_waypoint(robot, sent):
    tool = robot(the_layer(COUCH))
    tool.controller_halt, tool.localization_watch, tool.goal_watch = object(), object(), object()
    tool.execute(target="диван")
    (call,) = sent
    assert call["frame_id"] == "map"
    assert call["halt"] is tool.controller_halt
    assert call["localization"] is tool.localization_watch
    assert call["watch"] is tool.goal_watch


def test_time_spent_on_choosing_is_taken_from_the_trip(robot, sent, monkeypatch):
    """Ядро ждёт тул потолок поездки с запасом. Планировщик ответил через 20 с, и дорога кружная: о других местах уже
    не спрашиваем, а на саму поездку остаётся на 20 с меньше."""
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(trip, "time", SimpleNamespace(monotonic=lambda: clock.now))

    def slow(goal):
        clock.now += 20.0
        return road(goal)._replace(length_m=30.0)

    robot(the_layer(COUCH), planner=Planner(slow)).execute(target="диван")
    assert [call["ceiling"] for call in sent] == [ao.trip_ceiling_s() - 20.0]


# --- К какому из них -------------------------------------------------------------------------------------------------


def test_several_items_are_named_and_the_robot_stays(robot):
    tool = robot(the_layer(CHAIR, FAR_CHAIR))
    result = tool.execute(target="стул")
    assert result.success is False
    assert tool.nav_client.goals == []
    assert result.data[kn.NAV_OUTCOME_FIELD] == map_items.SEVERAL
    assert [option["distance_m"] for option in result.data["options"]] == [3.0, 5.0]
    assert result.message == (
        "На карте «дом» несколько: стул — от меня 3.0 м слева; "
        "стул — 0.5 м от точки «кухня», от меня 5.0 м справа. К какому ехать?"
    )
    assert result.data["summary"] == result.message


@pytest.mark.parametrize("said, y", [({"near": "кухни"}, -5.0), ({"near": "стены"}, 3.0), ({"nearest": True}, 3.0)])
def test_the_place_or_the_nearest_settles_which_one(robot, said, y):
    tool = robot(the_layer(CHAIR, FAR_CHAIR, walls=[{"x1": -2.0, "y1": 3.5, "x2": 2.0, "y2": 3.5}]))
    result = tool.execute(target="стулу", **said)
    assert result.success is True
    assert result.data["item"]["y"] == y
    assert len(tool.nav_client.goals) == 1


def test_nickname_settles_which_one(robot):
    """Диванов два, и другой ближе: Барсик - один."""
    tool = robot(the_layer(OTHER_COUCH, BARSIK))
    result = tool.execute(target="к Барсику")
    assert result.message == "Подъехал к предмету «диван Барсик»"
    assert result.data[kn.NAV_TARGET_FIELD] == "диван Барсик"
    assert result.data["item"]["nickname"] == "Барсик"
    ((_frame, x, _y, _heading),) = tool.nav_client.goals
    assert x == pytest.approx(AT_COUCH_M)


def test_nearest_is_the_nearest_to_the_robot_beside_a_landmark_too(robot):
    """«К ближайшему стулу на кухне»: там их два, и к роботу ближе не тот, что ближе к кухне."""
    tool = robot(the_layer(CHAIR, FAR_CHAIR, an_item("chair", 0.0, -3.5)))
    result = tool.execute(target="стул", near="кухня", nearest=True)
    assert result.data["item"]["y"] == -3.5


# --- Не поехал -------------------------------------------------------------------------------------------------------


def refusal(tool, **said):
    """Отказ тула; цель Nav2 при нём не уходит."""
    result = tool.execute(**{"target": "диван", **said})
    assert result.success is False
    assert tool.nav_client.goals == []
    assert result.data[kn.NAV_TARGET_FIELD]
    assert result.message
    return result


def kind_of(result):
    assert result.data["reason"] == result.data[kn.NAV_OUTCOME_FIELD]
    return result.data[kn.NAV_OUTCOME_FIELD]


@pytest.mark.parametrize("lock", [ao.NAV_LOCK_HELD, ao.NAV_LOCK_UNKNOWN])
def test_held_wheel_refuses_first(robot, lock):
    assert kind_of(refusal(robot(None, lock=lock))) == lock


def test_silent_layer(robot):
    result = refusal(robot(None))
    assert (kind_of(result), result.message) == (
        map_items.LAYER_SILENT,
        "Не поехал: слой карты молчит, не знаю, что где стоит",
    )


def test_core_gets_the_words_of_the_tool_but_not_of_the_navigation(robot):
    """``summary`` ядро диалога говорит как есть; про замок руля у него есть своя фраза, та же, что у точек."""
    assert refusal(robot(None)).data["summary"] == "Не поехал: слой карты молчит, не знаю, что где стоит."
    assert "summary" not in refusal(robot(the_layer(COUCH), lock=ao.NAV_LOCK_HELD)).data


def test_items_of_another_map_are_not_a_goal(robot):
    """Реестр и слой говорят о разных картах: координаты предмета могут быть чужими - ехать по ним нельзя."""
    result = refusal(robot(the_layer(COUCH, map_name="place-garage")))
    assert (kind_of(result), result.data["map_name"]) == (trip.MAP_MISMATCH, "place-garage")


def test_robot_that_does_not_know_where_it_is(robot):
    result = refusal(robot(the_layer(COUCH), pose=LOST))
    assert result.data["pose_status"] == LOST.status
    assert result.message == "Не поехал: не знаю, где стою на карте"


@pytest.mark.parametrize(
    "target, message",
    [
        ("пылесос", "«пылесос» на карте не отмечаю. Отмечаю: "),
        ("кровать", "На карте «дом» не отмечено: кровать. Есть: диван"),
        ("", "К чему ехать, не сказано"),
    ],
)
def test_item_that_is_not_on_the_map(robot, target, message):
    tool = robot(the_layer(COUCH))
    result = tool.execute(target=target)
    assert tool.nav_client.goals == []
    assert kind_of(result) == kn.NAV_UNKNOWN_TARGET
    assert result.message.startswith(message)
    assert result.data[kn.NAV_TARGET_FIELD] == target


def test_lost_item_is_not_replaced_by_another_one(robot):
    """Барсика с места унесли. Второй диван - не он: ехать к нему вместо Барсика незачем."""
    lost = {**BARSIK, "state": map_layer_status.GONE}
    result = refusal(robot(the_layer(lost, OTHER_COUCH)), target="диван Барсик")
    assert kind_of(result) == kn.NAV_UNKNOWN_TARGET
    assert result.message == "На карте «дом» больше нет: диван Барсик. Видел 10 минут назад, потом на месте не нашёл"
    assert result.data[kn.NAV_TARGET_FIELD] == "диван Барсик"


def test_held_wheel_names_the_item_the_person_meant(robot):
    result = refusal(robot(the_layer(BARSIK), lock=ao.NAV_LOCK_HELD), target="Барсику")
    assert result.data[kn.NAV_TARGET_FIELD] == "диван Барсик"


def test_nothing_of_the_kind_at_that_place(robot):
    result = refusal(robot(the_layer(COUCH)), near="кухня")
    assert kind_of(result) == kn.NAV_UNKNOWN_TARGET
    assert result.message == "На карте «дом»: ближе 3 м от точки «кухня» не отмечено: диван"


@pytest.mark.parametrize(
    "silence",
    [{"body": None}, {"answers": 0}, {"answers": 1}, {"answers": 2}, {"cost": lambda x, y: UNKNOWN}],
    ids=["body", "places", "walls", "stop", "no map yet"],
)
def test_silent_costmap_is_a_silent_nav2(robot, silence):
    """Свободно ли у предмета, неизвестно; костмап держит сам Nav2 - значит, и ехать не с кем. Неизвестно даже место
    под роботом - Nav2 только поднялся, карты у него ещё нет."""
    assert kind_of(refusal(robot(the_layer(COUCH), costmap=Costmap(**silence)))) == ao.NAV_SERVER_UNAVAILABLE


@pytest.mark.parametrize(
    "around, why",
    [(TAKEN, "рядом нет свободного места"), (UNKNOWN, "место вокруг него на карте не обследовано")],
)
def test_no_free_place_at_the_item(robot, around, why):
    planner = Planner()
    costmap = Costmap(cost=lambda x, y: around if x > 2.0 else FREE)
    result = refusal(robot(the_layer(COUCH), costmap=costmap, planner=planner))
    assert (kind_of(result), result.message) == (trip.NO_ROOM, f"К предмету «диван» не подъехать: {why}")
    assert planner.asked == []


def test_no_way_to_the_item(robot):
    planner = Planner(lambda goal: PathVerdict(False))
    result = refusal(robot(the_layer(COUCH), planner=planner))
    assert (kind_of(result), result.message) == (trip.NO_PATH, "Не нашёл, как проехать к предмету «диван»")
    assert result.data["goal_checks"] == len(planner.asked) > 1


# --- Тул -------------------------------------------------------------------------------------------------------------


def test_tool_is_a_trip_the_personality_orders(robot):
    """Срез - Личности, как у остальных поездок; владельца движения и учёт целей тул получает по ``event_source``."""
    tool = robot(None)
    assert tool.name == "go_to_map_item"
    assert tool.event_source == "action:/navigate_to_pose"
    assert tool.execution_type is ToolExecutionType.LONG
    assert tool.slice == "personality"
    assert tool.read_only is False
    assert [(parameter.name, parameter.required) for parameter in tool.parameters] == [
        ("target", True),
        ("near", False),
        ("nearest", False),
    ]


def test_personality_sees_the_tool(robot):
    """Ядро знает и поездку, и вопрос «К какому ехать?»: ждёт ответа, а не прощается."""
    tool = robot(None)
    assert tool.llm_visible is True
    assert kn.TOOL_CLASSES[tool.name] == "action.motion"
    assert (tool.name, map_items.SEVERAL) in kn.CHOICE_QUESTIONS


def test_item_written_by_the_layer_node_has_every_field_the_trip_reads(robot):
    """Предмет собран из ``MapItem`` ноды слоя: переименуют в нём поле - упадёт здесь, а не на роботе."""
    model = pytest.importorskip("rob_box_perception.map_layer.model", reason="rob_box_perception не в PYTHONPATH")
    from dataclasses import asdict

    seen = (model.Pose(0.0, 0.0, 0.0),)
    couch = model.MapItem("a1", "couch", model.CONFIRMED, 4.0, 0.0, 1.0, 5, NOW - 600.0, NOW - 600.0, seen)
    tool = robot(the_layer(asdict(couch)))
    assert tool.execute(target="диван").success is True
    ((_frame, x, _y, _heading),) = tool.nav_client.goals
    assert x == pytest.approx(AT_COUCH_M)

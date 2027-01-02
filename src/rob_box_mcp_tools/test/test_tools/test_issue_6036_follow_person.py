"""#6036: тул ``follow_person`` - ехать за человеком, пока не скажут «стой» или он не пропадёт.

Контракт:
  1. Кто из увиденных - он: ``test_issue_7023_follow_who.py``. Не видели дольше ``LOST_S`` по часам тула - потерян.
  2. Тул: одна цель ``NavigateToPose`` с деревом ``follow_person.xml``, дальше цели - в тему ``goal_update`` с новым
     штампом (``GoalUpdater`` берёт только цель новее текущей), точка за дистанцию до человека, курсом на него.
  3. Конец: «стой» (CANCELED) - успех ``stopped``; человек пропал - цель снята, контроллер погашен, ``follow_lost``;
     срок - ``timeout``; Nav2 отказал - его исход с гашением; пути к цели нет, и робот стоит - так же (``aborted``);
     цель сняла следующая команда - ``preempted`` без гашения.
  4. До старта - те же отказы, что у подъезда (руль, имя, никого в кадре).
  5. Скрылся за углом (#7023) - тул ищет его по лидару: цели погони - в ту же тему, сколько каких - в данных исхода.
     Первая цель - тоже по лидару: не в стену и не в стол перед человеком.
  6. Зрение говорит, во что люди одеты (#7610), - тул слушает это ещё до поисков человека и узнаёт его и по одежде.
"""

import importlib.util
import math
import sys
import threading
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl
from rob_box_mcp_tools.core.person_look import Look
from rob_box_nav_common import people_looks
from rob_box_nav_common.tf_lookup import RigidTransform

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_TREES = Path(__file__).resolve().parents[4] / "docker" / "main" / "config" / "nav2" / "behavior_trees"
_TREE = _TREES / "follow_person.xml"


# ---------------------------------------------------------------- core.follow


@pytest.mark.unit
def test_lost_after_the_limit_by_the_tool_clock():
    track = fl.Track((0.0, 0.0), 10.0, seen_at=100.0)
    assert not fl.lost(track, 100.0 + fl.LOST_S)
    assert fl.lost(track, 100.0 + fl.LOST_S + 0.01)


# ---------------------------------------------------------------- дерево Nav2


@pytest.mark.unit
def test_follow_tree_updates_the_goal_and_never_ends_by_itself():
    import xml.etree.ElementTree as ET

    root = ET.parse(_TREE).getroot()
    tags = [node.tag for node in root.iter()]
    assert "GoalUpdater" in tags and "TruncatePath" not in tags
    force = next(root.iter("ForceSuccess"))
    assert [child.tag for child in force] == ["Sequence"], "путь не построился - едем по прежнему"
    keep = next(root.iter("KeepRunningUntilFailure"))
    assert [child.tag for child in keep] == ["FollowPath"]
    assert next(root.iter("FollowPath")).get("controller_id") == "FollowPerson"  # своя скорость (#6080)
    assert next(root.iter("ComputePathToPose")).get("goal") == "{updated_goal}"


@pytest.mark.unit
def test_a_refused_path_does_not_replace_the_one_being_driven():
    """#7023: при отказе ``ComputePathToPose`` кладёт в свой ключ пустой путь. ``FollowPath``, начатый с ним стоя,
    обрывал слежение («Path is empty»): новый путь переписывает прежний только после удачи."""
    import xml.etree.ElementTree as ET

    replanning = next(ET.parse(_TREE).getroot().iter("Sequence"))
    assert [child.tag for child in replanning] == ["GoalUpdater", "SetBlackboard"]
    fresh, taken = next(replanning.iter("ComputePathToPose")).get("path"), replanning.find("SetBlackboard")
    assert taken.get("value") == fresh == "{new_path}"
    driven = next(ET.parse(_TREE).getroot().iter("FollowPath")).get("path")
    assert driven == "{" + taken.get("output_key") + "}" == "{path}"


# ---------------------------------------------------------------- тул


@pytest.fixture
def follow(monkeypatch):
    for name in (
        "rclpy", "rclpy.action", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "action_msgs", "action_msgs.srv", "action_msgs.msg", "std_msgs", "std_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("navigation", "people", "approach", "follow"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        modules[short] = module
    return types.SimpleNamespace(**modules)


class _Future:
    def __init__(self, result=None, done=True):
        self._result = result
        self._done = done

    def done(self):
        return self._done

    def add_done_callback(self, callback):
        if self._done:
            callback(self)

    def result(self):
        return self._result


class _Goal:
    """Цель слежения в фейке Nav2: итог появляется, когда тест его задаст."""

    def __init__(self):
        self.accepted = True
        self.canceled = 0
        self.result_future = _Future(done=False)

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.canceled += 1
        return _Future(types.SimpleNamespace(return_code=0))

    def finish(self, status):
        self.result_future._result = types.SimpleNamespace(status=status)
        self.result_future._done = True


class _NavClient:
    def __init__(self):
        self.goals = []
        self.handle = _Goal()

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        # Копия полей на момент отправки: подставной PoseStamped() отдаёт один и тот же объект на каждый вызов.
        pose = goal.pose.pose
        self.goals.append(types.SimpleNamespace(
            behavior_tree=goal.behavior_tree, x=pose.position.x, y=pose.position.y, frame_id=goal.pose.header.frame_id,
        ))
        return _Future(self.handle)


class _Clock:
    def __init__(self, start=1000.0):
        self.now = start

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def _scan(*points):
    """Скан лидара в центре базы: луч через градус, до каждой точки - один, остальные - в пустоту."""
    ranges = [math.inf] * 360
    for x, y in points:
        ranges[round(math.degrees(math.atan2(y, x))) % 360] = math.hypot(x, y)
    return ap.Scan("laser", 0.0, math.radians(1.0), 0.05, 12.0, ranges)


#: Стена поперёк в 1.5 м перед роботом - точка на каждый градус.
_WALL = [(1.5, 1.5 * math.tan(math.radians(angle))) for angle in range(-30, 31)]


class _Feed:
    """Кадры по шагам: ``frames[i]`` - то, что отдаст i-й ``drain``; поза робота - неподвижна, лидара нет."""

    lidar = None

    def __init__(self, frames, pose=None, on_drain=None):
        self.frames = list(frames)
        self.pose = pose or mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=0.0)
        self.on_drain = on_drain
        self.drains = 0
        self.closed = False

    def drain(self):
        self.drains += 1
        if self.on_drain is not None:
            self.on_drain(self.drains)
        return self.frames.pop(0) if self.frames else []

    def scan(self):
        return self.lidar

    def scan_at(self, stamp):
        return self.scan()

    def robot_pose(self):
        return self.pose

    def pose_at(self, stamp):
        return self.pose

    def static(self, source):
        return RigidTransform((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) if source == "laser" else None

    def close(self):
        self.closed = True


class _Publisher:
    def __init__(self):
        self.goals = []

    def publish(self, message):
        self.goals.append((message.pose.position.x, message.pose.position.y))


class _Sensors:
    def __init__(self, sightings):
        self.sightings = list(sightings)

    def observations(self, seconds):
        return list(self.sightings), True

    def camera(self, seconds):
        return None

    def scan(self, seconds):
        return None

    def transforms(self, target, sources):
        return {}


def _sighting(x, y, stamp=100.0, **overrides):
    values = dict(class_name="person", source="oak_d", stamp=stamp, frame_id="cam", bbox=(640.0, 360.0, 120.0, 400.0),
                  image=(1280, 720), confidence=0.9, base=(x, y, 0.5))
    values.update(overrides)
    return ap.Sighting(**values)


def _tool(module, feed, first=(2.5, 0.0), locks=None, monkeypatch=None):
    clock = _Clock()
    tool = module.follow.FollowPersonTool.__new__(module.follow.FollowPersonTool)
    tool.node = MagicMock()
    tool.nav_client = _NavClient()
    tool.halts = []
    tool.controller_halt = lambda reason, rounds=2: tool.halts.append(reason) or ao.CANCEL_NO_ACTIVE_GOAL
    tool.twist_locks = locks or types.SimpleNamespace(block=lambda: None)
    tool.goal_watch = None
    tool.localization_watch = None
    tool._pose_source = lambda: mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=0.0)
    tool._people = lambda op, flt, person_id, name: (True, "", {"people": []})
    tool._sensors = _Sensors([_sighting(*first)])
    tool._open_feed = lambda: feed
    tool._clock = clock
    tool._sleep = clock.sleep
    tool._camera = None
    publisher = _Publisher()
    monkeypatch.setattr(module.follow, "shared_publisher", lambda node, kind, topic, depth: publisher)
    return tool, publisher, clock


@pytest.mark.unit
def test_follows_the_walking_person_until_stop(follow, monkeypatch):
    frames = [[_sighting(2.5 + 0.1 * i, 0.0, stamp=100.0 + 0.25 * (i + 1))] for i in range(8)]
    feed = _Feed(frames)
    tool, publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED) if n == 6 else None
    res = tool.execute()
    goal = tool.nav_client.goals[0]
    assert goal.behavior_tree == follow.follow.FOLLOW_TREE and goal.frame_id == "map"
    assert (goal.x, goal.y) == pytest.approx((2.5 - 1.2, 0.0))
    assert res.success is True and res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_STOPPED
    assert res.data["goal_updates"] == len(publisher.goals) == 6
    assert res.data["follow_counts"]["matched"] == 6 and res.data["follow_counts"]["pose_failures"] == 0
    xs = [x for x, _y in publisher.goals]
    assert xs == sorted(xs) and xs[-1] == pytest.approx(2.5 + 0.5 - 1.2)
    assert tool.halts == [] and feed.closed and res.data[kn.NAV_TARGET_FIELD] == "человек"


@pytest.mark.unit
def test_lost_person_stops_the_robot(follow, monkeypatch):
    feed = _Feed([[_sighting(2.6, 0.0, stamp=100.25)]])
    tool, publisher, clock = _tool(follow, feed, monkeypatch=monkeypatch)
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_LOST
    assert tool.nav_client.handle.canceled == 1 and tool.halts == [ao.NAV_CANCELED]
    assert res.message == "Потерял из виду: человек"
    assert res.data["followed_s"] == pytest.approx(fl.LOST_S + follow.follow.UPDATE_PERIOD_S, abs=0.3)


@pytest.mark.unit
@pytest.mark.parametrize("row, name, about", [
    ({"name": "Маша", "epithet": "Дама в синем"}, "Маша", {}),
    ({"name": None, "epithet": "Дама в синем"}, None, {"about_only": {"nickname": "Дама в синем"}}),
])
def test_the_one_followed_by_nickname_is_not_called_by_it(follow, monkeypatch, row, name, about):
    """#3781: «потерял из виду» робот говорит вслед тому, за кем ехал: по имени - имя, по кличке - без неё."""
    tool, _publisher, _clock = _tool(follow, _Feed([]), monkeypatch=monkeypatch)
    tool._people = lambda op, flt, person_id, label: (True, "", {"people": [{"id": "dddd4444", **row}], "total": 1})
    tool._sensors = _Sensors([_sighting(2.5, 0.0, class_name="face", candidate_id="dddd4444ffff")])
    res = tool.execute(name=row["name"] or row["epithet"])
    assert res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_LOST
    assert kn.APPROACH_NAME_FIELD in res.data and res.data[kn.APPROACH_NAME_FIELD] == name
    assert {key: value for key, value in res.data.items() if key == "about_only"} == about


@pytest.mark.unit
def test_hidden_person_is_looked_for_before_he_is_lost(follow, monkeypatch):
    """#7023, #7059: шёл и скрылся - цели погони идут туда, куда он успел дойти, потом робот осматривается, проезжает
    по его ходу дальше и осматривается снова."""
    feed = _Feed([[_sighting(2.5 + 0.1 * i, 0.0, stamp=100.0 + 0.25 * i)] for i in range(1, 9)])
    feed.on_drain = lambda n: setattr(feed, "lidar", _scan((2.4 + 0.1 * n, 0.0)) if n <= 8 else _scan())
    tool, publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    res = tool.execute()
    counts = res.data["follow_counts"]
    assert res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_LOST
    assert counts["matched"] == counts["goal_direct"] == 8 and counts["goal_hidden"] > 0 and counts["goal_look"] > 0
    assert res.data["goal_updates"] == len(publisher.goals)
    assert publisher.goals[8] == pytest.approx((4.0, 0.0)) and publisher.goals[-1] == (0.0, 0.0)
    said = [call.args[0] for call in tool.node.get_logger().info.call_args_list]
    assert sum("скрылся у (3.30, 0.00), шёл на 0° - ищу у (4.00, 0.00)" in line for line in said) == 1
    assert sum("осматриваюсь" in line for line in said) == 3 * (1 + fl.ROUNDS)


@pytest.mark.unit
def test_the_first_goal_is_not_in_the_wall_in_front_of_him(follow, monkeypatch):
    """#7023: точка за дистанцию до него - у самой стены: пути туда Nav2 не построит и оборвёт слежение сразу."""
    for lidar, x in ((_scan(*_WALL), 1.5 - fl.WALL_M), (_scan(), 1.3), (None, 1.3)):
        feed = _Feed([])
        feed.lidar = lidar
        tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
        tool.execute()
        first = tool.nav_client.goals[0]
        assert (first.x, first.y) == pytest.approx((x, 0.0), abs=0.01)


@pytest.mark.unit
def test_the_first_scan_is_waited_for(follow, monkeypatch):
    """Подписка на лидар появляется вместе со слежением: в первый миг скана ещё нет."""
    feed = _Feed([])
    tool, _publisher, clock = _tool(follow, feed, monkeypatch=monkeypatch)
    came, sent, start = clock.now + 0.5, [], tool._start
    feed.scan = lambda: _scan(*_WALL) if clock.now >= came else None
    tool._start = lambda *args: sent.append(clock.now) or start(*args)
    tool.execute()
    assert tool.nav_client.goals[0].x == pytest.approx(1.5 - fl.WALL_M, abs=0.01)
    assert sent == [pytest.approx(came, abs=0.1)], "скан пришёл - дальше ждать нечего"


@pytest.mark.unit
def test_no_way_to_the_person_is_said_and_not_waited_out(follow, monkeypatch):
    """#7023: он виден, а Nav2 пути к нему не даёт - робот не стоит молча до срока слежения."""
    frames = [[_sighting(4.0, 0.0, stamp=100.0 + 0.25 * (i + 1))] for i in range(200)]
    tool, publisher, _clock = _tool(follow, _Feed(frames), first=(4.0, 0.0), monkeypatch=monkeypatch)
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_ABORTED
    assert tool.nav_client.handle.canceled == 1 and tool.halts == [ao.NAV_ABORTED]
    assert res.data["followed_s"] == pytest.approx(fl.NO_WAY_S, abs=0.6)
    assert res.data["goal_updates"] == len(publisher.goals)
    warned = [call.args[0] for call in tool.node.get_logger().warning.call_args_list]
    assert sum("пути к ней нет" in line for line in warned) == 1


@pytest.mark.unit
def test_an_old_scan_is_no_scan(follow, monkeypatch):
    """Лидар замолчал: по старому скану робот поехал бы в то, чего на нём ещё нет."""
    feed = follow.follow.FollowFeed.__new__(follow.follow.FollowFeed)
    feed._lock, feed._scans, feed._scan_came = threading.Lock(), [_scan((2.0, 0.0))], 50.0
    for now, fresh in ((50.0 + follow.follow.SCAN_MAX_AGE_S, True), (50.1 + follow.follow.SCAN_MAX_AGE_S, False)):
        monkeypatch.setattr(follow.follow, "time", types.SimpleNamespace(monotonic=lambda: now))
        assert (feed.scan() is not None) is fresh


@pytest.fixture
def feed_of(follow, monkeypatch):
    """Настоящий ``FollowFeed`` на узле, который запоминает подписки: ``тема -> обратный вызов``."""
    for name in ("rclpy.qos", "rob_box_perception_msgs", "sensor_msgs"):
        monkeypatch.setitem(sys.modules, name, MagicMock())
        monkeypatch.setitem(sys.modules, f"{name}.msg", MagicMock())
    monkeypatch.setattr(follow.follow, "OnDemandTf", MagicMock())

    def make(**options):
        heard, node = {}, MagicMock()
        node.create_subscription = lambda _kind, topic, callback, _qos: heard.setdefault(topic, callback)
        return follow.follow.FollowFeed(node, **options), heard

    return make


@pytest.mark.unit
def test_the_feed_dresses_the_person_it_has_seen(follow, feed_of):
    """#7610: вид человека - из своей темы, к наблюдению того же кадра и той же рамки."""
    feed, heard = feed_of()
    seen = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=100, nanosec=250_000_000), frame_id="cam"),
        class_name="person", source="oak_d", confidence=0.9, candidate_id="",
        bbox_cx_px=640.0, bbox_cy_px=360.0, bbox_w_px=120.0, bbox_h_px=400.0, image_width=1280, image_height=720,
        position_base_link=None, base_link_status="no_position", position_map=None, map_status="no_position",
    )
    look = people_looks.payload(100.25, [people_looks.PersonLook((640.0, 360.0, 120.0, 400.0), (3.0, 4.0))])
    heard[people_looks.TOPIC](types.SimpleNamespace(data=look))
    heard[people_looks.TOPIC](types.SimpleNamespace(data="не то"))
    heard[follow.approach.OBSERVATIONS_TOPIC](seen)
    (sighting,) = feed.drain()
    assert sighting.look.numbers == pytest.approx((0.6, 0.8), abs=0.01)
    assert (feed.counts["observations"], feed.counts["looks"], feed.counts["callback_errors"]) == (1, 1, 1)


@pytest.mark.unit
def test_whoever_does_not_follow_a_person_does_not_ask_how_people_are_dressed(feed_of):
    _feed, heard = feed_of(looks=False)
    assert people_looks.TOPIC not in heard and len(heard) == 2


@pytest.mark.unit
def test_the_robot_listens_before_it_looks_for_the_person(follow, monkeypatch):
    """#7610: первый вид человека зрение посчитает не сразу - слушать надо, пока робот его ещё ищет."""
    order, feed = [], _Feed([])
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    tool._open_feed = lambda: order.append("слушает") or feed
    look_for = tool._sensors.observations
    tool._sensors.observations = lambda seconds: order.append("ищет") or look_for(seconds)
    tool.execute()
    assert order == ["слушает", "ищет"] and feed.closed

    empty = _Feed([])
    tool, _publisher, _clock = _tool(follow, empty, monkeypatch=monkeypatch)
    tool._sensors = _Sensors([])
    res = tool.execute()
    assert res.data[kn.NAV_OUTCOME_FIELD] == kn.APPROACH_NO_PERSON and empty.closed, "никого - и слушать незачем"


@pytest.mark.unit
@pytest.mark.parametrize(
    "his, others, aside",
    [(Look((1.0, 0.0)), Look((0.2, 0.98)), True), (None, None, False)],
    ids=["dressed", "nobody_knows"],
)
def test_of_two_people_the_robot_follows_the_one_dressed_as_he_was(follow, monkeypatch, his, others, aside):
    """#7610: он отошёл в сторону, а на его дорогу встал чужой. Без одежды робот поехал бы к чужому."""
    frames = [[_sighting(2.5, 0.0, stamp=100.0 + i, look=his)] for i in range(4)] + [
        [_sighting(3.0, 0.0, stamp=106.0 + i, look=others), _sighting(3.0, 2.0, stamp=106.0 + i, look=his)]
        for i in range(4)
    ]
    feed = _Feed(frames)
    tool, publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED) if n == len(frames) else None
    res = tool.execute()
    assert res.success and (publisher.goals[-1][1] > 0.5) is aside
    assert res.data["follow_counts"]["dressed"] == (12 if aside else 0)


@pytest.mark.unit
def test_stranger_far_away_does_not_keep_the_follow_alive(follow, monkeypatch):
    stranger = [[_sighting(2.5, 4.0, stamp=100.0 + 0.25 * (i + 1))] for i in range(40)]
    tool, publisher, _clock = _tool(follow, _Feed(stranger), monkeypatch=monkeypatch)
    res = tool.execute()
    assert res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_LOST and publisher.goals == []


@pytest.mark.unit
def test_follow_has_a_time_limit(follow, monkeypatch):
    monkeypatch.setattr(follow.follow, "FOLLOW_MAX_S", 1.0)
    frames = [[_sighting(2.5, 0.0, stamp=100.0 + 0.25 * (i + 1))] for i in range(20)]
    tool, _publisher, _clock = _tool(follow, _Feed(frames), monkeypatch=monkeypatch)
    res = tool.execute()
    assert res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_TIMEOUT
    assert tool.nav_client.handle.canceled == 1 and tool.halts == [ao.NAV_TIMEOUT]


@pytest.mark.unit
def test_nav2_abort_is_a_failure_with_halt(follow, monkeypatch):
    feed = _Feed([[_sighting(2.6, 0.0, stamp=100.25)]] * 3)
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_ABORTED) if n == 2 else None
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_ABORTED
    assert tool.halts == [ao.NAV_ABORTED]


@pytest.mark.unit
def test_goal_taken_down_by_the_localization_guard_is_not_a_stop(follow, monkeypatch):
    """Сторож снимает цель так же, как «стой» (CANCELED), но причина - он; контроллер он гасит сам."""
    feed = _Feed([[_sighting(2.6, 0.0, stamp=100.25)]] * 3)
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    lost = types.SimpleNamespace(guard_lost_reason=lambda: "/odom молчит")
    tool.localization_watch = types.SimpleNamespace(start=lambda: lost, stop=lambda watch: None)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED) if n == 2 else None
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCALIZATION_GUARD and tool.halts == []


@pytest.mark.unit
def test_next_command_preempts_silently(follow, monkeypatch):
    feed = _Feed([[_sighting(2.6, 0.0, stamp=100.25)]] * 3)
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)

    def next_command(n):
        if n == 2:
            follow.navigation._GOAL_LEDGER.sent()  # следующая цель другого тула этого процесса
            tool.nav_client.handle.finish(ao.GOAL_STATUS_ABORTED)

    feed.on_drain = next_command
    res = tool.execute()
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_PREEMPTED and tool.halts == []


class _TreeWatch:
    """Сторож целей Nav2 для смены дерева (#6302, C5): занят ли сервер и отмена всех целей."""

    def __init__(self, tool, busy=True, cancel_ok=True):
        self.tool, self._busy, self.cancel_ok = tool, busy, cancel_ok
        self.goals_at_cancel = []

    def other_active(self, own, wait_sec=0.0):
        return False

    def busy(self):
        return self._busy

    def cancel_all(self):
        self.goals_at_cancel.append(len(self.tool.nav_client.goals))
        if not self.cancel_ok:
            return ao.Outcome(ao.SVC_UNAVAILABLE, False, "Nav2 cancel_goal: сервис недоступен"), None
        self._busy = False
        return ao.Outcome(ao.SVC_OK, True), types.SimpleNamespace(return_code=0, goals_canceling=[object()])

    def wait_idle(self, wait_sec, goals=()):
        return not self._busy


@pytest.mark.unit
def test_follow_over_a_trip_takes_the_trip_down_first(follow, monkeypatch):
    """#6302 C5: «иди за мной» во время поездки. С другим деревом Nav2 цель слежения не принял бы (ABORTED, код 0), а
    поездка ехала бы дальше: сначала поездка снята, потом цель слежения."""
    ledger = follow.navigation._GOAL_LEDGER
    driving = ledger.sent()  # поездка другого тула этого процесса, дерево по умолчанию
    feed = _Feed([[_sighting(2.6, 0.0, stamp=100.25)]] * 3)
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    tool.goal_watch = watch = _TreeWatch(tool)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED) if n == 2 else None
    try:
        res = tool.execute()
        assert watch.goals_at_cancel == [0], "цель слежения ушла только после снятия поездки"
        assert [goal.behavior_tree for goal in tool.nav_client.goals] == [follow.follow.FOLLOW_TREE]
        assert ledger.superseded(driving) is True  # вызов поездки увидит вытеснение и промолчит
        assert res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_STOPPED  # потом «стой» - как раньше
    finally:
        ledger.closed(driving)


@pytest.mark.unit
def test_follow_is_not_started_while_the_trip_stays(follow, monkeypatch):
    ledger = follow.navigation._GOAL_LEDGER
    driving = ledger.sent()
    feed = _Feed([])
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    tool.goal_watch = _TreeWatch(tool, cancel_ok=False)
    try:
        res = tool.execute()
        assert tool.nav_client.goals == [] and tool.halts == [] and feed.closed
        assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_NO_RESPONSE
        assert res.data["tree_switch"] == ao.SVC_UNAVAILABLE
        assert ledger.superseded(driving) is False
    finally:
        ledger.closed(driving)


@pytest.mark.unit
def test_follow_taken_down_by_the_next_trip_is_preempted_not_stopped(follow, monkeypatch):
    """#6302 C5: «езжай в холл» во время слежения - поездка снимает слежение (CANCELED). Это не «стой»: молча, без
    гашения контроллера (он уже ведёт поездку)."""
    feed = _Feed([[_sighting(2.6, 0.0, stamp=100.25)]] * 3)
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)

    def next_trip(n):
        if n == 2:
            follow.navigation._GOAL_LEDGER.sent()  # цель поездки другого тула этого процесса
            tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED)

    feed.on_drain = next_trip
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_PREEMPTED and tool.halts == []


@pytest.mark.unit
def test_close_person_turns_in_place_instead_of_backing_up(follow, monkeypatch):
    frames = [[_sighting(0.8, 0.0, stamp=100.25)]]
    feed = _Feed(frames)
    tool, publisher, _clock = _tool(follow, feed, first=(1.0, 0.0), monkeypatch=monkeypatch)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED) if n == 2 else None
    tool.execute()
    assert publisher.goals == [(0.0, 0.0)], "человек ближе дистанции - цель в точке робота"


@pytest.mark.unit
def test_held_wheel_refuses_before_looking(follow, monkeypatch):
    locks = types.SimpleNamespace(block=lambda: ao.NAV_LOCK_HELD)
    feed = _Feed([])
    tool, _publisher, _clock = _tool(follow, feed, locks=locks, monkeypatch=monkeypatch)
    res = tool.execute()
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD and tool.nav_client.goals == [] and not feed.closed


@pytest.mark.unit
def test_nobody_in_view_is_the_approach_refusal(follow, monkeypatch):
    tool, _publisher, _clock = _tool(follow, _Feed([]), monkeypatch=monkeypatch)
    tool._sensors = _Sensors([])
    res = tool.execute()
    assert res.data[kn.NAV_OUTCOME_FIELD] == kn.APPROACH_NO_PERSON and tool.nav_client.goals == []


@pytest.mark.unit
def test_tool_contract(follow, monkeypatch):
    tool, _publisher, _clock = _tool(follow, _Feed([]), monkeypatch=monkeypatch)
    assert tool.name == "follow_person" and tool.slice == "personality"
    assert tool.llm_visible is True, "ядро 0.7.105 знает тул: класс, срез по «за мной», обещание и фразы исхода"
    assert tool.event_source == "action:/navigate_to_pose"
    distance = {p.name: p for p in tool.parameters}["distance"]
    assert (distance.default, distance.minimum, distance.maximum) == (
        ap.STOP_DISTANCE_M, ap.STOP_DISTANCE_MIN_M, ap.STOP_DISTANCE_MAX_M
    )
    assert math.isclose(follow.follow.UPDATE_PERIOD_S * 2, 0.5)


@pytest.mark.unit
def test_outcome_kinds_are_the_cores(follow):
    """Виды исхода - контракт с ядром диалога: фразы исхода строит ядро (``kn.FOLLOW_TOOL_PHRASES``), поздний итог после
    своего стопа молчит по ``kn.HALTED_OUTCOMES``."""
    module = follow.follow
    assert (module.FOLLOW_STOPPED, module.FOLLOW_LOST, module.FOLLOW_TIMEOUT) == (
        kn.FOLLOW_STOPPED, kn.FOLLOW_LOST, kn.FOLLOW_TIMEOUT
    )
    assert set(module.FOLLOW_MESSAGES) == {kn.FOLLOW_STOPPED, *kn.FOLLOW_FAILURE_OUTCOMES}
    assert kn.FOLLOW_STOPPED in kn.HALTED_OUTCOMES
    assert kn.TOOL_CLASSES["follow_person"] == "action.motion" and "follow_person" in kn.LATE_SPOKEN_TOOLS
    assert module.FOLLOW_MAX_S < kn.TRIP_TOOL_CEILING_S, "исполнитель ждёт итог слежения столько же, сколько поездки"

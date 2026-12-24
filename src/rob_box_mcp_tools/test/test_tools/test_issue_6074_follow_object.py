"""#6074: тул ``follow_object`` - ехать за предметом (мяч, мишка, собака…), пока не скажут «стой» или он не пропадёт.

Слово владельца 16.12.2026 17:14Z: «не только за мячом, за объектом в общем».

Контракт:
  1. Слово в любом падеже → класс детектора (``core.objects``); предметы - те же, что получают точку у детектора
     (``observation_geometry.FOLLOWABLE_CLASSES``). Не узнано - отказ ``unknown_object`` со списком слов.
  2. За предметом - как за человеком (``follow_person``): та же цель Nav2 и машина слежения; в кадрах - только
     свой класс.
  3. Точка - глубина (``base``/``map`` наблюдения), без неё - видимый размер предмета.
  4. Тул видим: ядро диалога знает его с 0.7.114 (класс, срез, обещание, фразы исхода); виды отказов и поля падежей
     - контракт с ядром (``kn.FOLLOW_OBJECT_*``).
"""

import importlib.util
import math
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.respond import ActionResult, phrase_from_result
from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl
from rob_box_mcp_tools.core import objects
from rob_box_nav_common.tf_lookup import RigidTransform

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_CAMERA = ap.Intrinsics(fx=1000.0, fy=1000.0, cx=640.0, cy=360.0, width=1280, height=720)
#: База ← оптический кадр камеры, смотрящей вперёд (REP-103: z вперёд, x вправо, y вниз).
_OPTICAL = RigidTransform(translation=(0.0, 0.0, 0.5), rotation=(-0.5, 0.5, -0.5, 0.5))


# ---------------------------------------------------------------- core.objects


@pytest.mark.unit
def test_objects_table_is_complete():
    """Список классов сверяет с детектором tests/unit/perception/test_followable_classes_6074.py."""
    assert len(objects.OBJECTS) == 16 and all(item.class_name == key for key, item in objects.OBJECTS.items())
    assert all(item.size_m > 0 and item.names and item.instrumental and item.accusative
               for item in objects.OBJECTS.values())
    assert objects.known_words()[0] == "мяч"


@pytest.mark.unit
@pytest.mark.parametrize("said, class_name", [
    ("мяч", "sports ball"), ("мячом", "sports ball"), ("за мячом", "sports ball"), ("мячик", "sports ball"),
    ("мишку", "teddy bear"), ("плюшевый мишка", "teddy bear"), ("бутылкой", "bottle"), ("кружку", "cup"),
    ("рюкзаком", "backpack"), ("собакой", "dog"), ("кошку", "cat"), ("зонтик", "umbrella"), ("телефоном", "cell phone"),
])
def test_word_in_any_case_is_the_detector_class(said, class_name):
    assert objects.object_for(said).class_name == class_name


@pytest.mark.unit
@pytest.mark.parametrize("said", ["", "что-то", "стол", "человек"])
def test_unknown_word_is_no_object(said):
    assert objects.object_for(said) is None


@pytest.mark.unit
def test_distance_by_apparent_size():
    """Теннисный мяч 6,7 см в 2 м при fx 1000 - бокс 33,5 px."""
    ball = _sighting(bbox=(640.0, 360.0, 33.5, 33.5), base=None)
    assert objects.distance_by_size(ball, _CAMERA, 0.067) == pytest.approx(2.0, rel=0.01)
    tall = _sighting(bbox=(640.0, 360.0, 20.0, 125.0), base=None)
    assert objects.distance_by_size(tall, _CAMERA, 0.25) == pytest.approx(2.0, rel=0.01), "по наибольшей стороне"
    assert objects.distance_by_size(_sighting(bbox=(640.0, 360.0, 0.5, 0.5), base=None), _CAMERA, 0.067) is None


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
    for short in ("navigation", "people", "approach", "follow", "follow_object"):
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
        pose = goal.pose.pose
        self.goals.append(types.SimpleNamespace(behavior_tree=goal.behavior_tree, x=pose.position.x, y=pose.position.y))
        return _Future(self.handle)


class _Clock:
    def __init__(self, start=1000.0):
        self.now = start

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class _Feed:
    """Кадры по шагам: ``frames[i]`` - то, что отдаст i-й ``drain``; поза робота неподвижна; камера - вперёд."""

    def __init__(self, frames, on_drain=None):
        self.frames = list(frames)
        self.pose = mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=0.0)
        self.on_drain = on_drain
        self.drains = 0
        self.closed = False

    def drain(self):
        self.drains += 1
        if self.on_drain is not None:
            self.on_drain(self.drains)
        return self.frames.pop(0) if self.frames else []

    def scan(self):
        return None

    def robot_pose(self):
        return self.pose

    def pose_at(self, stamp):
        return self.pose

    def static(self, source):
        return _OPTICAL

    def close(self):
        self.closed = True


class _Publisher:
    def __init__(self):
        self.goals = []

    def publish(self, message):
        self.goals.append((message.pose.position.x, message.pose.position.y))


class _Sensors:
    def __init__(self, sightings, heard=True):
        self.sightings, self.heard = list(sightings), heard

    def observations(self, seconds):
        return list(self.sightings), self.heard

    def camera(self, seconds):
        return _CAMERA

    def scan(self, seconds):
        return None

    def transforms(self, target, sources):
        return {source: _OPTICAL for source in sources}


def _sighting(x=2.5, y=0.0, stamp=100.0, class_name="sports ball", base=(), **overrides):
    values = dict(class_name=class_name, source="oak_d", stamp=stamp, frame_id="cam", bbox=(640.0, 360.0, 30.0, 30.0),
                  image=(1280, 720), confidence=0.8, base=(x, y, 0.8) if base == () else base)
    values.update(overrides)
    return ap.Sighting(**values)


def _tool(module, feed, first, monkeypatch, locks=None):
    clock = _Clock()
    tool = module.follow_object.FollowObjectTool.__new__(module.follow_object.FollowObjectTool)
    tool.node = MagicMock()
    tool.nav_client = _NavClient()
    tool.halts = []
    tool.controller_halt = lambda reason, rounds=2: tool.halts.append(reason) or ao.CANCEL_NO_ACTIVE_GOAL
    tool.twist_locks = locks or types.SimpleNamespace(block=lambda: None)
    tool.goal_watch = None
    tool.localization_watch = None
    tool._pose_source = lambda: mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=0.0)
    tool._people = lambda op, flt, person_id, name: (True, "", {"people": []})
    tool._sensors = _Sensors(first)
    tool._open_feed = lambda: feed
    tool._clock = clock
    tool._sleep = clock.sleep
    tool._camera = None
    publisher = _Publisher()
    monkeypatch.setattr(module.follow, "shared_publisher", lambda node, kind, topic, depth: publisher)
    return tool, publisher


@pytest.mark.unit
def test_follows_the_ball_and_ignores_people(follow, monkeypatch):
    frames = [[_sighting(2.5 + 0.1 * i, 0.0, stamp=100.0 + 0.25 * (i + 1)),
               _sighting(1.5, 0.3, stamp=100.0 + 0.25 * (i + 1), class_name="person")] for i in range(6)]
    feed = _Feed(frames)
    tool, publisher = _tool(follow, feed, [_sighting(), _sighting(1.4, 0.2, class_name="person")], monkeypatch)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED) if n == 5 else None
    res = tool.execute(what="мячом")
    goal = tool.nav_client.goals[0]
    assert goal.behavior_tree == follow.follow.FOLLOW_TREE and (goal.x, goal.y) == pytest.approx((2.5 - 1.2, 0.0))
    assert res.success is True and res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_STOPPED
    assert res.data[kn.NAV_TARGET_FIELD] == "мяч" and res.data["object"] == "мяч"
    assert res.data["object_class"] == "sports ball"
    assert (res.data["object_ins"], res.data["object_acc"]) == ("мячом", "мяч"), "падежи - для фраз ядра"
    xs = [x for x, _y in publisher.goals]
    assert len(xs) == 5 and xs == sorted(xs) and all(abs(y) < 1e-9 for _x, y in publisher.goals), "только мяч"
    assert feed.closed and tool.halts == []
    assert res.message == "Остановился, больше не еду за мячом"


@pytest.mark.unit
def test_without_depth_the_ball_is_ranged_by_its_size(follow, monkeypatch):
    """Мяч 6,7 см, бокс 33,5 px при fx 1000 - 2 м от камеры; камера в центре базы смотрит вперёд."""
    first = _sighting(base=None, bbox=(640.0, 360.0, 33.5, 33.5))
    frames = [[_sighting(base=None, bbox=(640.0, 360.0, 33.5, 33.5), stamp=100.25)]]
    feed = _Feed(frames)
    tool, publisher = _tool(follow, feed, [first], monkeypatch)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED) if n == 2 else None
    tool.execute(what="мяч")
    goal = tool.nav_client.goals[0]
    assert (goal.x, goal.y) == pytest.approx((2.0 - 1.2, 0.0), abs=0.03)
    assert publisher.goals and publisher.goals[0] == pytest.approx((2.0 - 1.2, 0.0), abs=0.03)


@pytest.mark.unit
def test_lost_ball_stops_the_robot(follow, monkeypatch):
    feed = _Feed([[_sighting(2.6, 0.0, stamp=100.25)]])
    tool, _publisher = _tool(follow, feed, [_sighting()], monkeypatch)
    res = tool.execute(what="мяч")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == follow.follow.FOLLOW_LOST
    assert res.message == "Потерял из виду: мяч" and tool.halts == [ao.NAV_CANCELED]
    assert res.error.startswith("Предмет пропал из кадра")
    assert res.data["followed_s"] == pytest.approx(fl.LOST_S + follow.follow.UPDATE_PERIOD_S, abs=0.3)


@pytest.mark.unit
def test_unknown_word_is_refused_with_the_known_words(follow, monkeypatch):
    feed = _Feed([])
    tool, _publisher = _tool(follow, feed, [_sighting()], monkeypatch)
    res = tool.execute(what="табуретка")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == follow.follow_object.OBJECT_UNKNOWN
    assert res.data["known"][0] == "мяч" and "мяч" in res.message
    assert tool.nav_client.goals == [] and not feed.closed


@pytest.mark.unit
def test_object_not_in_view_names_what_is_seen(follow, monkeypatch):
    tool, _publisher = _tool(follow, _Feed([]), [_sighting(class_name="person")], monkeypatch)
    res = tool.execute(what="мишку")
    assert res.data[kn.NAV_OUTCOME_FIELD] == follow.follow_object.OBJECT_NOT_IN_VIEW
    assert res.data["seen"] == ["person"] and res.data["object"] == "мишка" and tool.nav_client.goals == []
    assert res.data[kn.FOLLOW_OBJECT_ACC_FIELD] == "мишку", "«Не вижу мишку перед собой.» - фраза ядра с падежом"


@pytest.mark.unit
def test_silent_vision_is_the_approach_refusal(follow, monkeypatch):
    tool, _publisher = _tool(follow, _Feed([]), [], monkeypatch)
    tool._sensors = _Sensors([], heard=False)
    res = tool.execute(what="мяч")
    assert res.data[kn.NAV_OUTCOME_FIELD] == kn.APPROACH_VISION_SILENT


@pytest.mark.unit
def test_held_wheel_refuses_before_looking(follow, monkeypatch):
    locks = types.SimpleNamespace(block=lambda: ao.NAV_LOCK_HELD)
    tool, _publisher = _tool(follow, _Feed([]), [_sighting()], monkeypatch, locks=locks)
    res = tool.execute(what="мяч")
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD and res.data["object"] == "мяч"
    assert tool.nav_client.goals == []


@pytest.mark.unit
def test_nearest_ball_by_depth_is_the_target(follow, monkeypatch):
    feed = _Feed([])
    far, near = _sighting(4.0, 1.0), _sighting(2.0, -0.5)
    tool, _publisher = _tool(follow, feed, [far, near], monkeypatch)
    feed.on_drain = lambda n: tool.nav_client.handle.finish(ao.GOAL_STATUS_CANCELED)
    tool.execute(what="мяч")
    goal = tool.nav_client.goals[0]
    heading = math.atan2(-0.5, 2.0)
    assert (goal.x, goal.y) == pytest.approx((2.0 - 1.2 * math.cos(heading), -0.5 - 1.2 * math.sin(heading)))


@pytest.mark.unit
def test_tool_contract(follow, monkeypatch):
    tool, _publisher = _tool(follow, _Feed([]), [], monkeypatch)
    assert tool.name == "follow_object" and tool.slice == "personality"
    assert tool.llm_visible is True, "ядро 0.7.114 знает тул: класс, срез по «езжай за мячом», обещание и фразы исхода"
    assert tool.event_source == "action:/navigate_to_pose"
    params = {p.name: p for p in tool.parameters}
    assert set(params) == {"what", "distance"} and params["what"].required is True
    distance = params["distance"]
    assert (distance.default, distance.minimum, distance.maximum) == (
        ap.STOP_DISTANCE_M, ap.STOP_DISTANCE_MIN_M, ap.STOP_DISTANCE_MAX_M
    )


@pytest.mark.unit
def test_outcomes_and_cases_are_the_contract_with_the_dialog_core(follow):
    """Фразы исхода строит ядро диалога (``kn.FOLLOW_OBJECT_TOOL_PHRASES``) по видам отказа и падежам предмета, что
    кладёт тул: строки - те же."""
    module = follow.follow_object
    assert (module.OBJECT_UNKNOWN, module.OBJECT_NOT_IN_VIEW) == (
        kn.FOLLOW_OBJECT_UNKNOWN, kn.FOLLOW_OBJECT_NOT_IN_VIEW
    )
    assert (module.OBJECT_INSTRUMENTAL_FIELD, module.OBJECT_ACCUSATIVE_FIELD) == (
        kn.FOLLOW_OBJECT_INS_FIELD, kn.FOLLOW_OBJECT_ACC_FIELD
    )
    assert kn.FOLLOW_OBJECT_TOOL == "follow_object" and kn.FOLLOW_OBJECT_ARG == "what"
    assert kn.FOLLOW_OBJECT_TOOL in kn.TOOL_PHRASES and kn.FOLLOW_OBJECT_TOOL in kn.LATE_SPOKEN_TOOLS
    phrases = kn.FOLLOW_OBJECT_FAILED.keys
    for kind in (*module.OBJECT_FAILURES, follow.follow.FOLLOW_LOST, kn.FOLLOW_TIMEOUT):
        assert (kind, True) in phrases and (kind, False) in phrases, f"{kind}: фраза ядра с падежом и без"


@pytest.mark.unit
@pytest.mark.parametrize("frames, sightings, said, phrase", [
    ([], [_sighting(class_name="person")], "мишку", "Не вижу мишку перед собой."),
    ([[_sighting(2.6, 0.0, stamp=100.25)]], [_sighting()], "мячом", "Потерял мяч из виду — стою."),
], ids=["not_in_view", "lost"])
def test_refusal_after_the_object_is_known_is_said_with_its_case(follow, monkeypatch, frames, sightings, said, phrase):
    """Предмет узнан - падежи и в отказе: ядро говорит «Не вижу мишку перед собой.», а не «Не вижу этого предмета
    перед собой.» (фраза без ``object_acc``)."""
    tool, _publisher = _tool(follow, _Feed(frames), sightings, monkeypatch)
    res = tool.execute(what=said)
    assert res.success is False
    told = phrase_from_result(ActionResult(
        "turn-1", 0, "personality", "follow_object", kn.TOOL_CLASSES["follow_object"], "rejected",
        res.data[kn.NAV_OUTCOME_FIELD], res.data,
    ))
    assert told is not None and told.text == phrase


@pytest.mark.unit
def test_registered_in_mcp_server():
    """Тул на сервере - с тем же сеансом позы, что у подъезда и слежения за человеком."""
    source = (_PKG / "mcp_server.py").read_text(encoding="utf-8")
    assert "self.registry.register(FollowObjectTool(self, self.map_pose_source))" in source

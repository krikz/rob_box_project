"""Тул ``patrol``: обойти точки карты, осмотреться на каждой, вернуться и доложить.

Контракт:
  1. Точки - по кругу от ближайшей; на каждой шесть взглядов через 60°; в конце - назад, откуда начал.
  2. Снимок и ответ о нём - два сообщения узла зрения: робот поворачивается, не дожидаясь ответа.
  3. Доклад - ``summary``: где что не так, потом остальное; снимки находок - хозяину, даже если обход прервали.
  4. Место не достать - следующее; стоп, руль, потеря карты - конец обхода. Слепой и без позы - не едет вовсе.
  5. Что где лежит - в журнал вещей, со снимком, на котором это видно.
"""

from __future__ import annotations

import json
import math
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import patrol
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_mcp_tools.things_store import ThingsStore

from .._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import patrol as tool_module
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

START = MapPose("ok", x=0.0, y=0.0, theta=0.5)
KITCHEN = {"name": "кухня", "x": 5.0, "y": 0.0, "theta": 1.0}
HALL = {"name": "зал", "x": 2.0, "y": 0.0, "theta": 0.0}
SPOTLESS = {"window": "no", "water": "no", "light": "no"}
OPEN_WINDOW = {"window": "yes", "water": "not_visible", "light": "no"}


class Eyes:
    """Узел зрения: на просьбу - «снял» и сразу ответ. ``seen`` - ответ по месту и номеру взгляда на нём, ``things`` - вещи."""

    def __init__(self, seen=lambda place, look: SPOTLESS, refusal="", silent=False, things=lambda place, look: []):
        self.seen, self.refusal, self.silent, self.things = seen, refusal, silent, things
        self.asked = []
        self.box = None

    def __call__(self, request):
        place = request["who"].removeprefix("обход ")
        self.asked.append(place)
        if self.silent:
            return
        if self.refusal:
            self.box.deliver({"request_id": request["request_id"], "ok": False, "reason": self.refusal})
            return
        self.box.deliver({"request_id": request["request_id"], "ok": True, "reason": ""})
        look = self.asked.count(place) - 1
        answers = self.seen(place, look)
        said = {"ok": True, "answers": answers} if answers else {"ok": False, "reason": "vlm_failed"}
        said["things"] = self.things(place, look)
        photo = f"20261230T0600{len(self.asked):02d}Z_обход"
        self.box.deliver({"request_id": request["request_id"] + tool_module.ANSWER_SUFFIX, "id": photo, **said})


class Wheels:
    """Nav2: цели запоминает, исход - по номеру цели."""

    def __init__(self, **outcomes):
        self.goals = []
        self.outcomes = {int(name.removeprefix("goal_")): kind for name, kind in outcomes.items()}

    def __call__(self, _client, _node, x, y, theta, **how):
        kind = self.outcomes.get(len(self.goals), ao.NAV_SUCCEEDED)
        self.goals.append((x, y, theta))
        return MCPToolResult(success=kind == ao.NAV_SUCCEEDED, error=kind, data=ao.nav_data(kind))


@pytest.fixture
def walk(monkeypatch):
    """Обход с заглушками: ``walk(eyes, wheels, points, places)`` → итог, снимки в чат. Журнал вещей - ``things``."""
    monkeypatch.setattr(tool_module, "SHOT_WAIT_S", 0.05)
    monkeypatch.setattr(tool_module, "ANSWERS_WAIT_S", 0.05)

    def go(eyes=None, wheels=None, points=(KITCHEN, HALL), places="", pose=START, lock=None, times=1, things=None):
        eyes, wheels = eyes or Eyes(), wheels or Wheels()
        monkeypatch.setattr(tool_module, "_send_nav_goal", wheels)
        waypoints, posted = MagicMock(), []
        waypoints.list_waypoints.return_value = list(points)
        post = lambda *message: posted.append(message)  # noqa: E731
        tool = tool_module.PatrolTool(MagicMock(), waypoints, lambda: pose, post, things or MagicMock(), publish=eyes)
        tool.twist_locks = MagicMock()
        tool.twist_locks.block.return_value = lock
        eyes.box = tool._box
        results = [tool.execute(places=places) for _ in range(times)]
        return results[-1], [(chat, json.loads(body), kind) for chat, body, kind in posted]

    return go


def test_it_is_a_long_tool_of_the_personality():
    assert tool_module.PatrolTool.slice.fget(None) == "personality"
    assert tool_module.PatrolTool.execution_type.fget(None).value == "long"


def test_nearest_place_first_a_full_circle_on_each_and_back(walk):
    wheels = Wheels()
    result, posted = walk(wheels=wheels)
    assert result.success, result.message
    hall, kitchen = wheels.goals[:6], wheels.goals[6:12]
    assert hall[0] == (2.0, 0.0, 0.0) and kitchen[0] == (5.0, 0.0, 1.0)
    turns = [round(math.degrees(theta)) for _x, _y, theta in hall]
    assert turns == [0, 60, 120, 180, -120, -60]
    assert wheels.goals[12:] == [(0.0, 0.0, 0.5)], "вернулся, откуда начал"
    assert result.data["summary"] == "Зал, кухня: окна закрыты, свет выключен."
    assert result.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_SUCCEEDED and posted == []


def test_what_is_wrong_comes_first_and_its_photo_goes_to_the_owner(walk):
    def seen(place, look):
        return OPEN_WINDOW if place == "кухня" and look in (2, 3) else SPOTLESS

    result, posted = walk(Eyes(seen))
    assert result.data["summary"] == "Кухня: открыто окно, свет выключен. Зал: окна закрыты, свет выключен."
    (chat, photo, kind), = posted
    assert (chat, kind) == ("telegram:owner", "video")
    assert photo == {"id": "20261230T060010Z_обход", "caption": "Кухня: открыто окно."}, "первый снимок, где видно"


def test_that_the_floor_is_not_seen_is_said_once_and_kept_in_the_data(walk):
    """С нынешней камеры пола рядом не видно: каждый вечер одно и то же слушать ни к чему, а спросят про воду - ответ в данных."""
    def seen(place, look):
        return {**SPOTLESS, "water": "not_visible"}

    first, _ = walk(Eyes(seen))
    assert first.data["summary"].endswith(patrol.FLOOR_UNSEEN) and first.data["floor_seen"] is False
    second, _ = walk(Eyes(seen), times=2)
    assert second.data["summary"] == "Зал, кухня: окна закрыты, свет выключен." and second.data["floor_seen"] is False
    assert walk()[0].data["floor_seen"] is True


def test_only_the_places_that_were_named(walk):
    eyes = Eyes()
    result, _ = walk(eyes, places="кухню")
    assert set(eyes.asked) == {patrol.HERE, "кухня"}
    assert result.data["summary"].startswith("Кухня:")


def test_an_unknown_place_is_said_before_the_road(walk):
    wheels = Wheels()
    result, _ = walk(wheels=wheels, places="кухня, чердак")
    assert not result.success and wheels.goals == []
    assert result.data["summary"] == "Не знаю такой точки: чердак."
    assert result.data[kn.NAV_OUTCOME_FIELD] == kn.NAV_UNKNOWN_TARGET


def test_a_map_without_places_means_a_look_around_from_here(walk):
    wheels = Wheels()
    result, _ = walk(wheels=wheels, points=())
    assert [goal[:2] for goal in wheels.goals] == [(0.0, 0.0)] * 5, "только повороты"
    assert result.data["summary"] == "Здесь: окна закрыты, свет выключен."


@pytest.mark.parametrize("eyes, words", [
    (Eyes(refusal="camera_silent"), "Не пошёл в обход: камера молчит."),
    (Eyes(refusal="privacy_mode"), "Не пошёл в обход: в режиме приватности кадры в облако не уходят."),
    (Eyes(refusal="error"), "Не пошёл в обход: зрение не работает."),
    (Eyes(silent=True), "Не пошёл в обход: зрение не ответило."),
])
def test_blind_robot_stays(walk, eyes, words):
    wheels = Wheels()
    result, _ = walk(eyes, wheels)
    assert not result.success and wheels.goals == []
    assert result.data["summary"] == words


def test_lost_or_locked_robot_stays(walk):
    wheels = Wheels()
    lost, _ = walk(wheels=wheels, pose=MapPose("no_transform"))
    locked, _ = walk(wheels=wheels, lock=ao.NAV_LOCK_HELD)
    assert not lost.success and not locked.success and wheels.goals == []
    assert locked.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD


def test_an_unreachable_place_does_not_end_the_round(walk):
    result, _ = walk(wheels=Wheels(goal_0=ao.NAV_ABORTED))
    assert result.success
    assert result.data["summary"] == "Зал: не доехал. Кухня: окна закрыты, свет выключен."


def test_a_blocked_turn_loses_only_that_side(walk):
    result, _ = walk(wheels=Wheels(goal_2=ao.NAV_ABORTED), places="кухня")
    assert result.data["summary"] == "Кухня: окна закрыты, свет выключен, осмотрел не всё."


def test_stop_ends_the_round_but_not_what_was_found(walk):
    wheels = Wheels(goal_3=ao.NAV_CANCELED)
    result, posted = walk(Eyes(lambda place, look: OPEN_WINDOW), wheels)
    assert not result.success and len(wheels.goals) == 4, "дальше целей нет, и домой тоже"
    assert result.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED
    assert result.data["summary"].startswith("Обход прервал. Зал: открыто окно")
    assert "кухня" not in result.data["summary"].casefold() and len(posted) == 1


def test_places_the_time_ran_out_for_are_named(walk, monkeypatch):
    monkeypatch.setattr(tool_module, "trip_ceiling_s", lambda: 1.0)
    result, _ = walk()
    assert result.success and result.data["summary"] == "Зал, кухня: не успел."


def test_what_lies_where_goes_to_the_journal_with_its_photo(walk, tmp_path):
    bag = {"name": "рюкзак", "look": "чёрный", "place": "у двери"}
    store = ThingsStore(str(tmp_path / "registry.db"))
    eyes = Eyes(lambda place, look: SPOTLESS if look else None, things=lambda place, look: [bag] if (place, look) == ("кухня", 0) else [])
    result, _ = walk(eyes, things=store)
    (row,) = store.seen()
    assert (row["room"], row["name"], row["place"], row["photo"]) == ("кухня", "рюкзак", "у двери", "20261230T060008Z_обход")
    assert result.success, "про окна на том снимке модель смолчала, а вещь назвала"


def test_a_journal_that_does_not_open_does_not_spoil_the_round(walk, tmp_path):
    result, _ = walk(things=ThingsStore(str(tmp_path / "нет папки" / "registry.db")))
    assert result.success and result.data["summary"] == "Зал, кухня: окна закрыты, свет выключен."


def test_a_silent_model_is_not_a_clean_room(walk):
    result, _ = walk(Eyes(lambda place, look: None), places="зал")
    assert result.success and result.data["summary"] == "Зал: не разглядел."

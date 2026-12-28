"""``camera_photo``: живой снимок с камеры - в чат («пришли фото») или хозяину («сфотографируй нас»).

Кадр берёт бот (``rob_box_telegram.camera_photo``; там же тест, что камеры у них одни). Здесь - что тул отдаёт ходу чата и что
делает вслух: счёт, вспышка, щелчок и просьба боту - в этом порядке.
"""

from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn

from .._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.llm_adapter import TURN_CONTEXT_ARGS
    from rob_box_mcp_tools.mapping_state import MappingState
    from rob_box_mcp_tools.tools import camera_photo
    from rob_box_mcp_tools.tools.camera_photo import CAPTIONS, CameraPhotoTool
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit


class Room:
    """Комната: что в ней прозвучало и куда ушло, по порядку. Счёт звучит ``talks`` проверок."""

    def __init__(self, monkeypatch, talks=3, listeners=1):
        self.log, self.talks = [], talks
        self.tool = CameraPhotoTool(SimpleNamespace(), say=self.say, post=self.post, sleep=lambda seconds: None)
        monkeypatch.setattr(self.tool, "_flash", lambda: self.log.append("вспышка"))
        monkeypatch.setattr(self.tool, "_bot_hears", lambda: listeners > 0)
        monkeypatch.setattr(self.tool, "log_info", lambda text: None)
        monkeypatch.setattr(camera_photo.threading, "Thread", self.thread)

    def thread(self, target, args, **_):
        return SimpleNamespace(start=lambda: target(*args))

    def say(self, text):
        self.log.append(text)
        return SimpleNamespace(talking=self.talking)

    def talking(self):
        self.talks -= 1
        return self.talks >= 0

    def post(self, chat, text, kind=""):
        body = json.loads(text)
        self.log.append((chat, kind, "камера" if body.get("warm") else "снимок"))
        self.body = body


@pytest.mark.parametrize("args, camera", [({}, "front"), ({"camera": "front"}, "front"), ({"camera": "ceiling"}, "ceiling"),
                                          ({"camera": "map"}, "map")])
def test_the_chat_gets_the_camera_and_the_caption(monkeypatch, args, camera):
    room = Room(monkeypatch)
    result = room.tool.execute(chat="telegram:7", **args)

    assert (result.success, result.message) == (True, ""), "«отправил» скажет сам снимок: кадра ещё нет"
    assert result.data == {
        "status": "done",
        "id": camera,
        "photo_id": camera,
        "photo_kind": kn.CAMERA_PHOTO_KIND,
        "caption": CAPTIONS[camera],
    }
    assert room.log == [], "просят из чата - вслух ничего"


def test_people_are_counted_down_and_the_camera_is_on_by_then(monkeypatch):
    room = Room(monkeypatch)
    result = room.tool.execute(people=True)

    owner = camera_photo.OWNER
    assert result.success and "photo_id" not in result.data, "ходу слать нечего: снимок отдаёт сам тул"
    assert room.log == [camera_photo.SMILE, (owner, "photo", "камера"), "вспышка", (owner, "photo", "снимок")]
    assert room.body["aloud"] is True and room.body["caption"].startswith(CAPTIONS["front"])


def test_a_room_is_shot_without_a_word(monkeypatch):
    room = Room(monkeypatch)
    room.tool.execute(camera="ceiling")
    assert room.log == ["вспышка", (camera_photo.OWNER, "photo", "снимок")] and room.body["id"] == "ceiling"


def test_the_map_aloud_is_neither_counted_nor_flashed(monkeypatch):
    """«Покажи карту» вслух: карта - не снимок, улыбаться и ждать вспышки некому."""
    room = Room(monkeypatch)
    room.tool.execute(camera=camera_photo.MAP, people=True)
    assert room.log == [(camera_photo.OWNER, "photo", "снимок")] and room.body["id"] == "map" and room.body["aloud"] is True


def where(ok=True):
    return lambda: SimpleNamespace(ok=ok, x=1.2, y=-0.45, theta=1.5708, reason="" if ok else "нет трансформа")


@pytest.mark.parametrize("pose, photo_id", [(where(), "map:1.20:-0.45:1.571"), (where(ok=False), "map"), (None, "map")])
def test_the_map_carries_where_the_robot_is(monkeypatch, pose, photo_id):
    """Бот отметит робота на карте по ``id`` снимка; позы нет - просто карта."""
    room = Room(monkeypatch)
    room.tool._pose = pose
    assert room.tool.execute(camera="map", chat="telegram:7").data["photo_id"] == photo_id
    room.tool.execute(camera="map")
    assert room.body["id"] == photo_id


def test_the_count_is_not_waited_for_forever(monkeypatch):
    """Робот пел, и счёт застрял в очереди: люди стоят - снимаем, а камера всё это время включена."""
    room = Room(monkeypatch, talks=10**6)
    room.tool.execute(people=True)
    assert room.log[-1][-1] == "снимок"
    warmed = sum(row == (camera_photo.OWNER, "photo", "камера") for row in room.log)
    assert warmed == camera_photo.COUNT_WAIT_S / (camera_photo.WARM_POLLS * camera_photo.POLL_S)


def test_without_the_bot_nobody_is_asked_to_smile(monkeypatch):
    room = Room(monkeypatch, listeners=0)
    result = room.tool.execute(people=True)
    assert (result.success, result.data["reason"], result.data["summary"]) == (False, camera_photo.NO_BOT, camera_photo.NO_BOT_SAID)
    assert room.log == []


def test_what_the_tool_is_told():
    tool = CameraPhotoTool()
    camera, people = tool.parameters

    assert (tool.name, list(CAPTIONS)) == (kn.CAMERA_PHOTO_TOOL, camera.enum) and people.name == "people"
    assert tool.validate_parameters(camera="ceiling")[0] and not tool.validate_parameters(camera="затылок")[0]
    assert TURN_CONTEXT_ARGS[tool.name] == ("chat",), "чат подставляет ход, а не модель"


def test_the_flash_is_a_face_the_robot_has():
    slots = {name: value for name, value in camera_photo.FLASH.items() if name != "duration_s"}
    assert all(value in kn.FACE_SCENE_SLOTS[name] for name, value in slots.items())


def test_a_map_being_written_does_not_forbid_it():
    """Робота водят по комнатам и пишут карту: посмотреть его глазами и поставить таймер можно, а поехать самому ему нельзя."""
    state = MappingState()
    state.set_mapping()
    assert [state.is_tool_allowed(name) for name in ("camera_photo", "later", "navigate_to_waypoint")] == [True, True, False]

"""``map_item_photo``: снимок предмета карты - в чат (#4369, ADR-0169 §3).

Контракт:
  1. Предмет узнаётся как в остальных тулах карты: по кличке, по слову, по соседству.
  2. До слоя не доходит: слой молчит, такого на карте нет, подходят несколько - тогда вопрос, какой показать.
  3. Есть ли снимок, говорит слой, и его отказ передаётся как есть. Не ответил - так и сказано.
  4. Боту уходят номер предмета, вид снимка и подпись с приметами. «Отправил» тул не говорит: файл ещё у слоя.
"""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import map_pose
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import map_items
from rob_box_mcp_tools.thing_memory import ThingMemory
from rob_box_mcp_tools.things_store import ThingsStore
from rob_box_mcp_tools.waypoint_store import WaypointStore
from rob_box_nav_common import map_layer_status

from .._ros_stubs import RosStubs
from .test_issue_4369_map_items import HERE, NOW, an_item, heard

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import map_item_photo
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

SRV = Path(__file__).resolve().parents[3] / "rob_box_perception_msgs" / "srv" / "MapItemPhoto.srv"


def fields(half):
    """Поля половины ``.srv``: 0 - запрос, 1 - ответ."""
    text = SRV.read_text(encoding="utf-8").split("---")[half]
    return [line.split()[1] for line in text.splitlines() if line and not line.startswith("#")]


#: Поля - из самого ``.srv``: другого тул не запишет.
Request = type("Request", (), {"__slots__": fields(0)})

COUCH = an_item("couch", 6.0, 0.0, "Барсик", ["рыжая обивка", "деревянные ножки"], former=["Рыжик"])
OTHER_COUCH = an_item("couch", -6.0, 0.0)
CHAIR = an_item("chair", 1.0, 0.0)
LAYER = heard([COUCH, OTHER_COUCH, CHAIR])
PHOTO = SimpleNamespace(ok=True, message="", jpeg=b"\xff\xd8jpeg")
NO_PHOTO = SimpleNamespace(ok=False, message="Снимка нет: вблизи я этот предмет ещё не рассмотрел", jpeg=b"")


class Client:
    """Клиент сервиса слоя: ``reply`` - его ответ, ``None`` - молчит; ``ready`` - сервис в сети.

    Новый клиент сервиса ещё не видит: его надо подождать.
    """

    def __init__(self, reply=PHOTO, ready=True):
        self._reply = reply
        self._ready = ready
        self._found = False
        self.asked = []

    def wait_for_service(self, timeout_sec):
        self._found = self._ready
        return self._found

    def service_is_ready(self):
        return self._found

    def call_async(self, request):
        self.asked.append(request.item_id)
        return SimpleNamespace(add_done_callback=lambda done: self._reply and done(None), result=lambda: self._reply)


@pytest.fixture
def robot(monkeypatch):
    """Собирает тул: ``robot(клиент, слой)``. Карта «дом», на ней точка «кухня»."""
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs", MagicMock())
    service = SimpleNamespace(Request=Request)
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs.srv", SimpleNamespace(MapItemPhoto=service))
    store = WaypointStore(db_path=":memory:")
    store.set_active_map(store.create_map("дом", db_path="/maps/home.db"))
    store.save_waypoint("кухня", 5.0, 0.0, 0.0, frame_id="map")

    def build(client, layer=LAYER):
        node = MagicMock()
        node.get_clock.return_value.now.return_value.nanoseconds = int(NOW * 1e9)
        node.create_client.return_value = client
        things = ThingMemory(ThingsStore(":memory:"), lambda *sent: None, lambda text: None)  # на обходе ничего не попадалось
        return map_item_photo.MapItemPhotoTool(node, store, lambda: HERE, lambda: layer, things)

    yield build
    store.close()


@pytest.mark.parametrize(
    "target, near, item",
    [
        ("Барсика", "", COUCH),
        ("Рыжика", "", COUCH),
        ("диван", "кухни", COUCH),
        ("стул", "", CHAIR),
    ],
)
def test_layer_is_asked_for_the_item_the_person_meant(robot, target, near, item):
    client = Client()
    result = robot(client).execute(target=target, near=near)
    assert result.success is True
    assert client.asked == [item["item_id"]]


def test_bot_gets_the_number_of_the_item_and_the_caption(robot):
    result = robot(Client()).execute(target="Барсика")
    assert result.message == ""
    assert result.data == {
        "status": "done",
        "id": COUCH["item_id"],
        "photo_id": COUCH["item_id"],
        "photo_kind": kn.ITEM_PHOTO_KIND,
        "caption": "диван Барсик (рыжая обивка, деревянные ножки; раньше — Рыжик)",
    }


def test_item_nobody_described_is_captioned_by_its_word(robot):
    assert robot(Client()).execute(target="стул").data["caption"] == "стул"


@pytest.mark.parametrize(
    "target, layer, reason, summary",
    [
        ("Барсика", None, map_items.LAYER_SILENT, "Не покажу: слой карты молчит."),
        ("пылесос", LAYER, kn.NAV_UNKNOWN_TARGET, "«пылесос» на карте не отмечаю."),
        ("холодильник", LAYER, kn.NAV_UNKNOWN_TARGET, "На карте «дом» не отмечено: холодильник."),
    ],
)
def test_refused_before_the_layer_is_asked(robot, target, layer, reason, summary):
    client = Client()
    result = robot(client, layer).execute(target=target)
    assert (result.success, result.error, result.data["reason"]) == (False, reason, reason)
    assert result.data["summary"].startswith(summary)
    assert client.asked == []


def test_which_of_several_items_to_show_is_for_the_person_to_say(robot):
    client = Client()
    result = robot(client).execute(target="диван")
    assert result.data["reason"] == map_items.SEVERAL
    assert [option.get("nickname") for option in result.data["options"]] == ["Барсик", None]
    assert result.data["summary"].startswith("На карте «дом» несколько: диван Барсик — 1.0 м от точки «кухня»")
    assert result.data["summary"].endswith("Какой показать?")
    assert client.asked == []


def test_refusal_of_the_layer_is_told_as_it_is(robot):
    result = robot(Client(NO_PHOTO)).execute(target="стул")
    assert (result.success, result.data) == (
        False,
        {"reason": map_item_photo.REFUSED, "summary": f"{NO_PHOTO.message}."},
    )
    assert set(vars(NO_PHOTO)) == set(fields(1))


@pytest.mark.parametrize(
    "client, reason, summary",
    [
        (Client(ready=False), ao.SVC_UNAVAILABLE, "Не покажу: слой карты не отвечает."),
        (Client(reply=None), ao.SVC_TIMEOUT, "Не покажу: слой карты не ответил вовремя."),
    ],
)
def test_silent_layer_node_is_told_about(robot, monkeypatch, client, reason, summary):
    monkeypatch.setattr(map_item_photo, "REPLY_S", 0.01)
    result = robot(client).execute(target="Барсика")
    assert (result.success, result.data) == (False, {"reason": reason, "summary": summary})


def test_answer_comes_before_the_core_gives_up(robot):
    """Поза, поиск сервиса и ответ слоя ждутся по очереди; срок у ядра один на весь тул."""
    waits_s = map_pose.DEFAULT_TIMEOUT_SEC + map_item_photo.SERVICE_WAIT_S + map_item_photo.REPLY_S
    assert waits_s < kn.ACTION_CLASSES[kn.TOOL_CLASSES[robot(Client()).name]].timeout_s


def test_client_of_the_service_is_created_once(robot):
    tool = robot(Client())
    tool.execute(target="Барсика")
    tool.execute(target="стул")
    ((_type, service),) = (call.args for call in tool.node.create_client.call_args_list)
    assert service == map_layer_status.PHOTO_SERVICE


def test_only_the_chat_sees_the_tool(robot):
    """Снимок уходит в чат: голосу Личности и ТАРС тул не виден. Ядро ждёт от него запроса и вопроса «Какой?»."""
    tool = robot(Client())
    assert (tool.telegram_visible, tool.llm_visible, tool.operator_visible) == (True, False, False)
    assert (tool.slice, tool.read_only) == ("telegram", True)
    assert tool.name == kn.MAP_ITEM_PHOTO_TOOL
    assert kn.TOOL_CLASSES[tool.name] == "query"
    assert (tool.name, map_items.SEVERAL) in kn.CHOICE_QUESTIONS

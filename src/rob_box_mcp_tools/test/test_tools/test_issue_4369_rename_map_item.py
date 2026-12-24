"""``rename_map_item``: кличка предмету карты со слов человека (#4369, ADR-0169 §3).

Контракт:
  1. Слой получает кличку, как её сказал человек, и предмет: названный словами — ``item_id``, показанный камере — только
     класс, а то и ничего.
  2. До слоя не доходит: слой молчит, кличка — имя точки карты, подходят несколько предметов, такого на карте нет.
  3. Записана ли кличка, говорит слой. Не ответил вовремя — «не знаю», а не «записал» и не «не вышло».
  4. Ответ — раньше срока ядра, сколько бы ни ушло на позу робота.
"""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools.base import ToolExecutionType
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import map_items
from rob_box_mcp_tools.waypoint_store import WaypointStore
from rob_box_nav_common import map_layer_status

from .._ros_stubs import RosStubs
from .test_issue_4369_map_items import HERE, NOW, an_item, heard

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import map_item_name
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

SRV = Path(__file__).resolve().parents[3] / "rob_box_perception_msgs" / "srv" / "RenameMapItem.srv"


def fields(half):
    """Поля половины ``.srv``: 0 — запрос, 1 — ответ."""
    text = SRV.read_text(encoding="utf-8").split("---")[half]
    return [line.split()[1] for line in text.splitlines() if line and not line.startswith("#")]


#: Поля — из самого ``.srv``: другого тул не запишет.
Request = type("Request", (), {"__slots__": fields(0)})

COUCH = an_item("couch", 6.0, 0.0, "Барсик", former=["Рыжик"])
CHAIR = an_item("chair", 1.0, 0.0)
LAYER = heard([COUCH, an_item("couch", -6.0, 0.0), CHAIR])
RENAMED = SimpleNamespace(
    ok=True, message="Теперь стул — Мурзик", item_id=CHAIR["item_id"], class_name="chair", nickname="Мурзик"
)


class Client:
    """Клиент сервиса слоя: ``reply`` — его ответ, ``None`` — молчит; ``ready`` — сервис в сети.

    Новый клиент сервиса ещё не видит: его надо подождать.
    """

    def __init__(self, reply=RENAMED, ready=True):
        self._reply = reply
        self._ready = ready
        self._found = False
        self.requests = []

    def wait_for_service(self, timeout_sec):
        self._found = self._ready
        return self._found

    def service_is_ready(self):
        return self._found

    def call_async(self, request):
        self.requests.append({field: getattr(request, field) for field in Request.__slots__})
        return SimpleNamespace(add_done_callback=lambda done: self._reply and done(None), result=lambda: self._reply)


@pytest.fixture
def robot(monkeypatch):
    """Собирает тул: ``robot(клиент, слой)``. Карта «дом», на ней точка «кухня»."""
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs", MagicMock())
    service = SimpleNamespace(Request=Request)
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs.srv", SimpleNamespace(RenameMapItem=service))
    store = WaypointStore(db_path=":memory:")
    store.set_active_map(store.create_map("дом", db_path="/maps/home.db"))
    store.save_waypoint("кухня", 5.0, 0.0, 0.0, frame_id="map")

    def build(client, layer=LAYER, pose_source=lambda: HERE):
        node = MagicMock()
        node.get_clock.return_value.now.return_value.nanoseconds = int(NOW * 1e9)
        node.create_client.return_value = client
        return map_item_name.RenameMapItemTool(node, store, pose_source, lambda: layer)

    yield build
    store.close()


@pytest.mark.parametrize(
    "target, near, item_id, class_name",
    [
        ("стул", "", CHAIR["item_id"], ""),
        ("Рыжика", "", COUCH["item_id"], ""),
        ("диван", "кухни", COUCH["item_id"], ""),
        ("этот диван Барсик", "", COUCH["item_id"], ""),
        ("этот диван", "", "", "couch"),
        ("", "", "", ""),
    ],
)
def test_layer_gets_the_item_and_the_nickname_the_person_gave(robot, target, near, item_id, class_name):
    client = Client()
    result = robot(client).execute(new_name="Мурзик", target=target, near=near)
    assert result.success is True
    assert client.requests == [{"item_id": item_id, "class_name": class_name, "nickname": "Мурзик"}]


def test_written_nickname_is_told_by_the_words_of_the_layer(robot):
    result = robot(Client()).execute(new_name="Мурзик", target="стул")
    assert result.message == "Теперь стул — Мурзик"
    assert result.data == {"name": "стул", "nickname": "Мурзик", "summary": "Теперь стул — Мурзик."}
    assert set(vars(RENAMED)) == set(fields(1))


@pytest.mark.parametrize(
    "new_name, target, layer, reason, summary",
    [
        ("Мурзик", "стул", None, map_items.LAYER_SILENT, "Не переименовал: слой карты молчит."),
        (
            "Кухней",
            "стул",
            LAYER,
            map_item_name.NAME_OF_A_POINT,
            "Не переименовал: «кухня» — так называется точка на карте.",
        ),
        ("Мурзик", "пылесос", LAYER, kn.NAV_UNKNOWN_TARGET, "«пылесос» на карте не отмечаю."),
    ],
)
def test_refused_before_the_layer_is_asked(robot, new_name, target, layer, reason, summary):
    client = Client()
    result = robot(client, layer).execute(new_name=new_name, target=target)
    assert (result.success, result.error, result.data["reason"]) == (False, reason, reason)
    assert result.data["summary"].startswith(summary)
    assert client.requests == []


def test_which_of_several_items_to_name_is_for_the_person_to_say(robot):
    client = Client()
    result = robot(client).execute(new_name="Мурзик", target="диван")
    assert result.data["reason"] == map_items.SEVERAL
    assert [option.get("nickname") for option in result.data["options"]] == ["Барсик", None]
    assert result.data["summary"].startswith("На карте «дом» несколько: диван Барсик — 1.0 м от точки «кухня»")
    assert result.data["summary"].endswith("Какой назвать? Тот, что передо мной, — скажи «этот».")
    assert client.requests == []


def test_refusal_of_the_layer_is_told_as_it_is(robot):
    taken = SimpleNamespace(
        ok=False, message="Не переименовал: так уже зовут диван", item_id="", class_name="", nickname=""
    )
    result = robot(Client(taken)).execute(new_name="Барсик", target="стул")
    assert (result.success, result.data) == (
        False,
        {"reason": map_item_name.REFUSED, "summary": "Не переименовал: так уже зовут диван."},
    )


def test_layer_node_that_is_down_wrote_nothing(robot):
    client = Client(ready=False)
    result = robot(client).execute(new_name="Мурзик", target="стул")
    assert result.data == {"reason": ao.SVC_UNAVAILABLE, "summary": "Не переименовал: слой карты не отвечает."}
    assert client.requests == []


def test_late_layer_may_have_written_it(robot, monkeypatch):
    monkeypatch.setattr(map_item_name, "REPLY_MARGIN_S", kn.ACTION_CLASSES["action.local"].timeout_s)
    result = robot(Client(reply=None)).execute(new_name="Мурзик", target="стул")
    assert result.data == {
        "reason": ao.SVC_TIMEOUT,
        "summary": "Слой карты не ответил вовремя: записана ли кличка, не знаю.",
    }


def test_time_spent_on_the_pose_is_taken_from_the_wait_for_the_layer(robot, monkeypatch):
    """Срок у ядра один на весь тул: позже него оно скажет, что тул не ответил."""
    spent_s = 2.0
    clock = SimpleNamespace(now=100.0)

    def slow_pose():
        clock.now += spent_s
        return HERE

    call = MagicMock(wraps=map_item_name._call_with_response)
    monkeypatch.setattr(map_item_name, "time", SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(map_item_name, "_call_with_response", call)
    robot(Client(), pose_source=slow_pose).execute(new_name="Мурзик", target="стул")
    waited_s = call.call_args.args[2]
    assert 0.0 < waited_s < kn.ACTION_CLASSES["action.local"].timeout_s - spent_s


def test_client_of_the_service_is_created_once(robot):
    tool = robot(Client())
    tool.execute(new_name="Мурзик", target="стул")
    tool.execute(new_name="Барсик", target="этот стул")
    ((_type, service),) = (call.args for call in tool.node.create_client.call_args_list)
    assert service == map_layer_status.RENAME_SERVICE
    assert tool.event_source == f"srv:{service}"


def test_only_the_new_name_is_required(robot):
    tool = robot(Client())
    assert [parameter.name for parameter in tool.parameters if parameter.required] == ["new_name"]
    assert tool.execution_type is ToolExecutionType.FAST


def test_personality_sees_the_tool(robot):
    """Класс действия — тот, чей срок тул считает своим; вопрос «Какой назвать?» ядро знает и ждёт ответа."""
    tool = robot(Client())
    assert tool.llm_visible is True
    assert kn.TOOL_CLASSES[tool.name] == "action.local"
    assert (tool.name, map_items.SEVERAL) in kn.CHOICE_QUESTIONS

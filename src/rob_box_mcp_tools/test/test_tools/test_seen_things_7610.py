"""«Где мой рюкзак?»: вещи с обхода ложатся в журнал, а ``map_items`` вспоминает, где видел (#7610).

Контракт:
  1. Вещь ищется по имени в любом падеже; приметы выбирают из одинаковых, но не заменяют имени.
  2. Отвечает последний обход, где вещь попалась, по одной на место. Побывал там позже и не увидел - так и скажет.
  3. Предмет карты главнее: диван - с карты. Слой карты молчит - журнал отвечает и без него.
  4. База не открылась - обход не срывается, а вопрос получает прежний ответ.
  5. Спросили из чата - туда же снимок, где вещь видели, пока он цел; вслух - только слова.
"""

from __future__ import annotations

import json
import sqlite3
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools.core import seen_things
from rob_box_mcp_tools.core.patrol import HERE
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_mcp_tools.thing_memory import AGAIN_S, ThingMemory
from rob_box_mcp_tools.things_store import KEEP_S, ThingsStore
from rob_box_nav_common import map_layer_status

from .._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.llm_adapter import TURN_CONTEXT_ARGS
    from rob_box_mcp_tools.tools.map_item_photo import NO_PHOTO, MapItemPhotoTool
    from rob_box_mcp_tools.tools.map_items import MapItemsTool
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

NOW = 1_797_984_000.0
HOUR = 3600.0
BAG = {"name": "рюкзак", "look": "чёрный с жёлтым кантом", "place": "слева у стены", "photo": "p1"}
BLUE_BAG = {"name": "рюкзак", "look": "синий", "place": "на стуле", "photo": "p2"}
BOX = {"name": "коробка", "look": "картонная", "place": "на полке", "photo": "p3"}


@pytest.fixture
def journal(tmp_path):
    """Журнал в файле: ``rounds((часов назад, место, вещи), …)``."""
    path = str(tmp_path / "registry.db")

    def rounds(*visits):
        for hours_ago, room, things in visits:
            ThingsStore(path, clock=lambda: NOW - hours_ago * HOUR).add(room, things)
        return ThingsStore(path, clock=lambda: NOW)

    return rounds


def told(store, said):
    seen = store.seen()
    found = seen_things.find(said, seen)
    return seen_things.told(found, seen, NOW) if found else ""


def test_a_thing_is_told_with_its_look_its_place_and_when(journal):
    store = journal((0.5, "мастерская", [BAG, BOX]))
    for said in ("рюкзак", "мой рюкзак", "рюкзака", "Чёрный рюкзак"):
        assert told(store, said) == "Похоже, видел 30 минут назад: рюкзак (чёрный с жёлтым кантом) - «мастерская», слева у стены"
    assert told(store, "зонт") == "" and told(store, "чёрный") == "", "примета - ещё не вещь"


def test_the_look_chooses_among_the_same_things(journal):
    store = journal((1.0, "мастерская", [BAG]), (0.9, "кухня", [BLUE_BAG]))
    assert "«кухня»" in told(store, "синий рюкзак") and "«мастерская»" not in told(store, "синий рюкзак")
    both = told(store, "рюкзак")
    assert both.count("рюкзак (") == 2 and both.index("«кухня»") < both.index("«мастерская»"), "свежее первым"
    assert "«кухня»" in told(store, "красный рюкзак"), "красного нет - хотя бы такие"


def test_the_last_round_answers_and_owns_up_that_it_moved(journal):
    store = journal((26.0, "кухня", [BAG]), (2.0, "мастерская", [BAG]), (2.0, "кухня", [BOX]))
    assert "«мастерская»" in told(store, "рюкзак") and "«кухня»" not in told(store, "рюкзак")
    gone = journal((1.0, "мастерская", [BOX]))
    assert "«мастерская»" in told(gone, "рюкзак"), "час - тот же обход"
    later = journal((0.1, "мастерская", [BOX]))
    assert told(later, "рюкзак").endswith("слева у стены, потом там не заметил")


def test_a_look_around_from_where_it_stood_has_no_name(journal):
    assert told(journal((0.5, HERE, [BAG])), "рюкзак").endswith("рюкзак (чёрный с жёлтым кантом) - слева у стены")


def test_a_month_is_remembered_and_no_longer(journal):
    store = journal((KEEP_S / HOUR + 2.0, "кухня", [BAG]), (1.0, "кухня", [BOX]))
    assert [row["name"] for row in store.seen()] == ["коробка"]


def the_tool(store, items=(), silent=False, kind=MapItemsTool, sent=None):
    """``map_items`` (или ``map_item_photo``) над слоем с предметами ``items``; что ушло в чат - в ``sent``."""
    node, sent = MagicMock(), [] if sent is None else sent
    node.get_clock.return_value = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(NOW * 1e9)))
    layer = map_layer_status.parse(map_layer_status.payload(NOW, "home", True, "", list(items), walls=()))
    waypoints = MagicMock()
    waypoints.get_active_map.return_value = {"name": "дом", "db_path": "/maps/home.db"}
    waypoints.list_waypoints.return_value = []
    pose = MapPose("ok", x=0.0, y=0.0, theta=0.0)
    memory = ThingMemory(store, lambda chat, text, kind: sent.append((chat, kind, json.loads(text))), node.get_logger().warning)
    return kind(node, waypoints, lambda: pose, lambda: None if silent else layer, memory)


COUCH = {
    "item_id": "a1", "class_name": "couch", "state": map_layer_status.CONFIRMED, "x": 2.0, "y": 0.0, "last_seen": NOW - 60.0,
    "portrait": {},
}


def test_the_tool_remembers_a_thing_and_leaves_furniture_to_the_map(journal):
    store = journal((0.5, "мастерская", [BAG, {**BOX, "name": "диван", "look": "кукольный"}]))
    tool = the_tool(store, [COUCH])
    asked = tool.execute(target="рюкзак")
    assert asked.success and asked.message.startswith("Похоже, видел") and asked.data["things"][0]["photo"] == "p1"
    assert "от меня 2.0 м" in tool.execute(target="диван").message
    assert "диван" in tool.execute().message and "рюкзак" not in tool.execute().message
    assert "не отмечаю" in tool.execute(target="зонт").message


def test_a_silent_map_does_not_silence_the_journal(journal):
    store = journal((0.5, "мастерская", [BAG]))
    assert the_tool(store, silent=True).execute(target="рюкзак").success
    assert not the_tool(store, silent=True).execute(target="зонт").success


def test_a_broken_base_changes_nothing(tmp_path):
    store = ThingsStore(str(tmp_path / "нет такой папки" / "registry.db"))
    with pytest.raises(sqlite3.Error):
        store.seen()
    tool = the_tool(store, [COUCH])
    assert "не отмечаю" in tool.execute(target="рюкзак").message and tool.node.get_logger().warning.called


CHAT = "telegram:7"
WHERE = "📸 рюкзак, «мастерская», слева у стены, 30 минут назад"


@pytest.mark.parametrize("silent", [False, True])
def test_the_chat_gets_the_photo_too(journal, silent):
    sent, store = [], journal((0.5, "мастерская", [BAG, BOX]))
    tool = the_tool(store, silent=silent, sent=sent)
    assert tool.execute(target="рюкзак", chat=CHAT).message.startswith("Похоже, видел 30 минут назад")
    assert sent == [(CHAT, "video", {"id": "p1", "caption": WHERE})]
    del sent[:]
    tool.execute(target="рюкзак")
    tool.execute(target="зонт", chat=CHAT)
    assert sent == [], "вслух снимка не показать, а зонт не попадался"


def test_two_such_things_are_two_photos(journal):
    sent, store = [], journal((1.0, "мастерская", [BAG]), (0.9, "кухня", [BLUE_BAG]))
    the_tool(store, sent=sent).execute(target="рюкзак", chat=CHAT)
    assert [body["id"] for _, _, body in sent] == ["p2", "p1"], "свежее первым"


def test_show_me_my_bag(journal):
    """«Покажи мой рюкзак»: на карте его нет, зато есть снимок с обхода."""
    sent, store = [], journal((0.5, "мастерская", [BAG]))
    tool = the_tool(store, kind=MapItemPhotoTool, sent=sent)
    shown = tool.execute(target="рюкзак", chat=CHAT)
    assert (shown.success, shown.message, shown.data["status"]) == (True, "", "done"), "снимок с подписью и есть ответ"
    assert sent == [(CHAT, "video", {"id": "p1", "caption": WHERE})]
    assert "не отмечаю" in tool.execute(target="зонт", chat=CHAT).message and len(sent) == 1


def test_the_same_photo_does_not_come_twice(journal):
    """«Где мой рюкзак? Пришли фото»: живая модель зовёт оба тула, а память у них одна."""
    sent, clock = [], [0.0]
    memory = ThingMemory(journal((0.5, "мастерская", [BAG])), lambda *what: sent.append(what), print, clock=lambda: clock[0])
    photos = memory.recall("рюкзак", NOW).photos
    for chat, later in ((CHAT, 0.0), (CHAT, 3.0), ("telegram:8", 3.0), (CHAT, AGAIN_S)):
        clock[0] = later
        memory.show(chat, photos)
    assert [chat for chat, *_ in sent] == [CHAT, "telegram:8", CHAT]


@pytest.mark.parametrize("bag, hours", [(BAG, 24 * 7), ({**BAG, "photo": ""}, 1)])
def test_an_old_photo_is_not_promised(journal, bag, hours):
    """Архив наблюдений помнит неделю, журнал - месяц; у снимка без номера взять нечего."""
    sent, store = [], journal((hours, "мастерская", [bag]))
    assert the_tool(store, sent=sent).execute(target="рюкзак", chat=CHAT).success
    refused = the_tool(store, kind=MapItemPhotoTool, sent=sent).execute(target="рюкзак", chat=CHAT)
    assert (refused.success, refused.error) == (False, NO_PHOTO) and refused.message.startswith("Снимка уже нет. Похоже, видел")
    assert sent == []


def test_the_chat_comes_from_the_turn():
    assert TURN_CONTEXT_ARGS["map_items"] == TURN_CONTEXT_ARGS["map_item_photo"] == ("chat",), "не от модели"

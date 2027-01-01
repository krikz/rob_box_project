"""``map_items``: что стоит на карте и где — словами (#4369, ADR-0169 §4).

Ответ на «где диван» Личность берёт из этой фразы, поэтому проверяется сама фраза. Контракт:
  1. Предмет узнаётся по слову человека в любом падеже. Чего слой не отмечает — так и сказано, со списком, что отмечает.
  2. Кличка в любом падеже — один предмет, даже когда рядом с ней названа другая вещь; слово класса — все его предметы.
  3. Место — от ближайшей точки карты и от робота, со стороной. Координаты — когда сказать больше нечего.
  4. Точки чужой карты местом не служат; нет позы робота — сказано и это.
  5. Пропавший предмет не называется, но спросили про него по кличке — сказано, что пропал. Тот, что потом не нашёлся,
     — с оговоркой.
  6. Предмет у стены так и назван, а «что у стены» — только такие. Стен слой ещё не нашёл — сказано и это. От точки за
     стеной места не называем: она в другой комнате, и «диван у кухни» — не тот, что за стеной.
  7. Слой молчит — отказ, а не «ничего нет».

Здесь же — какому предмету дают кличку (``pointed``): «этот» — тому, что перед роботом, остальное — как в вопросе.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import asdict
from types import SimpleNamespace

import pytest
from rob_box_core.object_classes import STATIC_CLASS_WORDS, STATIC_INANIMATE_CLASSES

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools.base import ToolExecutionType
from rob_box_mcp_tools.core import map_items
from rob_box_mcp_tools.map_layer_source import MapLayerSource
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_mcp_tools.perception_projection import ru_class
from rob_box_mcp_tools.thing_memory import ThingMemory
from rob_box_mcp_tools.things_store import ThingsStore
from rob_box_mcp_tools.waypoint_store import WaypointStore
from rob_box_nav_common import map_layer_status
from rob_box_nav_common.map_item_words import CLASS_WORDS

from .._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools.map_items import MapItemsTool
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

NOW = 1_797_984_000.0
HERE = MapPose("ok", x=0.0, y=0.0, theta=0.0)
LOST = MapPose("no_transform")
KITCHEN = {"name": "кухня", "x": 5.0, "y": 0.0}
HALL = {"name": "холл", "x": 0.0, "y": -1.0}
HOME = {"name": "дом", "db_path": "/maps/home.db"}
#: Стена за кухней, шесть метров.
WALL = {"x1": 7.0, "y1": -3.0, "x2": 7.0, "y2": 3.0}


def an_item(class_name, x, y, nickname="", features=(), state=map_layer_status.CONFIRMED, minutes_ago=10, former=()):
    """Предмет слоя — только поля, которые читает тул."""
    return {
        "item_id": f"{class_name}@{x},{y}",
        "class_name": class_name,
        "state": state,
        "x": x,
        "y": y,
        "last_seen": NOW - 60.0 * minutes_ago,
        "portrait": {"nickname": nickname, "features": list(features), "former": list(former)},
    }


def heard(items, why="", walls=()):
    """Сообщение слоя карты ``home`` — тем же путём, что на роботе. ``why`` — слой сейчас не отмечает."""
    return map_layer_status.parse(map_layer_status.payload(NOW, "home", not why, why, items, walls=walls))


def ask(items, target="", near="", pose=HERE, active=HOME, points=(KITCHEN, HALL), why="", walls=()):
    """Ответ тула."""
    layer = heard(items, why, walls)
    place = map_items.place_of(layer["map"], active, points)
    return map_items.answer(layer, place, lambda: pose, NOW, target, near)


def told(*args, **kwargs):
    return ask(*args, **kwargs)[0]


def test_every_class_the_layer_marks_answers_to_its_russian_name():
    """Первое слово класса — то, которым робот называет его сам: иначе «отмечаю диван», а на «диван» — «не отмечаю»."""
    assert {name: words[0] for name, words in CLASS_WORDS.items()} == {
        name: ru_class(name) for name in STATIC_INANIMATE_CLASSES
    }


def test_core_opens_the_tools_by_the_same_words():
    """Словарей два: по своему ядро открывает Личности тулы, по этому тул находит предмет. Разойдутся — «поезжай к
    софе» либо не дойдёт до тула, либо он ответит «не отмечаю»."""
    assert CLASS_WORDS == dict(STATIC_CLASS_WORDS)


@pytest.mark.parametrize(
    "said, class_name",
    [
        ("дивана", "couch"),
        ("за красным диваном", "couch"),
        ("к столу", "dining table"),
        ("обеденного стола", "dining table"),
        ("холодильнике", "refrigerator"),
        ("телевизору", "tv"),
        ("стулья", "chair"),
        ("кресел", "chair"),
        ("в раковину", "sink"),
        ("плиты", "oven"),
        ("цветком", "potted plant"),
        ("микроволновкой", "microwave"),
    ],
)
def test_item_is_known_by_the_word_in_any_case(said, class_name):
    assert map_items.class_of(said) == class_name


@pytest.mark.parametrize("said", ["", "кухня", "столовая", "человек", "робот-пылесос"])
def test_other_words_are_not_items(said):
    assert map_items.class_of(said) is None


def test_place_is_told_from_the_nearest_point_and_from_the_robot():
    message, data = ask([an_item("couch", 6.0, 0.0), an_item("chair", 0.0, 1.0)])
    assert message == (
        "На карте «дом»: стул — 2.0 м от точки «холл», от меня 1.0 м слева; "
        "диван — 1.0 м от точки «кухня», от меня 6.0 м впереди"
    )
    assert data == {
        "map_name": "дом",
        "total": 2,
        "items": [
            {"name": "стул", "x": 0.0, "y": 1.0, "on_place": True, "last_seen": "10 минут назад", "distance_m": 1.0},
            {"name": "диван", "x": 6.0, "y": 0.0, "on_place": True, "last_seen": "10 минут назад", "distance_m": 6.0},
        ],
    }


@pytest.mark.parametrize(
    "bearing_deg, side",
    [
        (0, "впереди"),
        (45, "впереди слева"),
        (90, "слева"),
        (135, "сзади слева"),
        (180, "сзади"),
        (-135, "сзади справа"),
        (-90, "справа"),
        (-45, "впереди справа"),
    ],
)
@pytest.mark.parametrize("heading_deg", [0, 90, -170])
def test_side_is_counted_from_the_heading_of_the_robot(heading_deg, bearing_deg, side):
    heading, bearing = math.radians(heading_deg), math.radians(heading_deg + bearing_deg)
    robot = MapPose("ok", x=1.0, y=2.0, theta=heading)
    couch = an_item("couch", 1.0 + 4.0 * math.cos(bearing), 2.0 + 4.0 * math.sin(bearing))
    assert told([couch], points=(), pose=robot) == f"На карте «дом»: диван — от меня 4.0 м {side}"


def test_question_about_one_item_says_when_it_was_seen():
    items = [an_item("couch", 6.0, 0.0, minutes_ago=90), an_item("chair", 0.0, 1.0)]
    assert told(items, target="дивана") == (
        "На карте «дом»: диван — 1.0 м от точки «кухня», от меня 6.0 м впереди, видел сегодня в 1:30"
    )


def test_far_from_every_point_the_place_is_told_from_the_robot_only():
    assert told([an_item("couch", 9.0, 0.0)]) == "На карте «дом»: диван — от меня 9.0 м впереди"


def test_without_the_pose_the_place_is_told_from_the_point_or_by_coordinates():
    message, data = ask([an_item("couch", 6.0, 0.0), an_item("bed", 9.0, 9.0)], pose=LOST)
    assert message == (
        "На карте «дом»: диван — 1.0 м от точки «кухня»; кровать — место на карте (9.0, 9.0). "
        f"Где я сам, не знаю: {LOST.reason}"
    )
    assert all("distance_m" not in item for item in data["items"])


def test_near_a_point_lists_only_what_stands_there_nearest_to_it_first():
    items = [an_item("chair", 0.0, 1.0), an_item("refrigerator", 3.0, 0.0), an_item("sink", 5.5, 0.0)]
    message, data = ask(items, near="кухни")
    assert [item["name"] for item in data["items"]] == ["раковина", "холодильник"]
    assert "0.5 м от точки «кухня»" in message and "2.0 м от точки «кухня»" in message


def test_near_an_item_does_not_list_the_item_itself():
    message, data = ask([an_item("couch", 6.0, 0.0), an_item("chair", 7.0, 0.0)], near="дивана")
    assert message == "На карте «дом»: стул — 1.0 м от предмета «диван», от меня 7.0 м впереди"
    assert data["total"] == 1


def test_point_named_like_an_item_is_still_a_point():
    """Имя точке дал человек: «рядом со столом» — у его точки «стол», а не у любого стола."""
    items = [an_item("dining table", 0.0, 0.0), an_item("chair", 0.5, 0.0), an_item("couch", 8.0, 0.0)]
    points = [{"name": "стол", "x": 8.0, "y": 1.0}]
    assert ask(items, near="стола", points=points)[1]["items"][0]["name"] == "диван"


def test_two_points_fit_the_word_and_both_are_searched():
    points = [{"name": "кухня 1", "x": 0.0, "y": 0.0}, {"name": "1 кухня", "x": 8.0, "y": 0.0}]
    items = [an_item("couch", 1.0, 0.0), an_item("chair", 8.0, 0.5), an_item("bed", 4.0, 0.0)]
    data = ask(items, near="кухни 1", points=points)[1]
    assert [item["name"] for item in data["items"]] == ["стул", "диван"]


@pytest.mark.parametrize(
    "target, near, expected",
    [
        ("", "дивана", "На карте «дом»: ближе 3 м от предмета «диван» ничего не отмечено"),
        ("стул", "кухню", "На карте «дом»: ближе 3 м от точки «кухня» не отмечено: стул"),
    ],
)
def test_nothing_near_names_the_place_it_looked_around(target, near, expected):
    items = [an_item("couch", 5.0, 1.0), an_item("chair", -5.0, 0.0)]
    message, data = ask(items, target=target, near=near)
    assert (message, data["total"]) == (expected, 0)


@pytest.mark.parametrize(
    "target, near, expected",
    [
        ("пылесос", "", "«пылесос» на карте не отмечаю. Отмечаю: диван, "),
        ("кровать", "", "На карте «дом» не отмечено: кровать. Есть: диван, стул"),
        ("", "спальни", "Места «спальни» не знаю: на карте нет ни такой точки, ни такого предмета"),
    ],
)
def test_refusal_says_what_there_is_instead(target, near, expected):
    items = [an_item("couch", 1.0, 0.0), an_item("chair", 2.0, 0.0), an_item("chair", 3.0, 0.0)]
    message, data = ask(items, target=target, near=near)
    assert message.startswith(expected)
    assert data == {"map_name": "дом", "total": 0, "items": []}


def test_item_by_a_wall_is_told_so():
    message, data = ask([an_item("couch", 6.1, 0.0), an_item("chair", 0.0, 1.0)], walls=[WALL])
    assert message == (
        "На карте «дом»: стул — 2.0 м от точки «холл», от меня 1.0 м слева; "
        "диван — у стены, 1.1 м от точки «кухня», от меня 6.1 м впереди"
    )
    assert [item.get("by_wall") for item in data["items"]] == [None, True]


@pytest.mark.parametrize(
    "x, y, by_wall",
    [
        (6.1, 0.0, True),
        (7.9, 0.0, True),
        (5.9, 0.0, False),
        (7.0, 3.9, True),
        (7.0, 4.1, False),
        (7.0, -3.9, True),
        (7.0, -4.1, False),
    ],
    ids=["спинкой к ней", "по ту сторону", "в метре с лишним", "у края", "за краем", "у начала", "до начала"],
)
def test_by_a_wall_is_within_a_metre_of_it(x, y, by_wall):
    """Место предмета — его лицо: до стены остаётся ещё сам предмет."""
    (item,) = ask([an_item("couch", x, y)], walls=[WALL])[1]["items"]
    assert item.get("by_wall", False) is by_wall


@pytest.mark.parametrize("near", ["стена", "у стены", "к стенке"])
def test_near_a_wall_lists_only_what_stands_there_nearest_to_the_robot_first(near):
    items = [an_item("couch", 6.9, 1.9), an_item("chair", 6.5, -2.0), an_item("bed", 1.0, 0.0)]
    message, data = ask(items, near=near, walls=[WALL])
    assert [item["name"] for item in data["items"]] == ["стул", "диван"]
    assert "диван — у стены, 2.7 м от точки «кухня», от меня 7.2 м впереди" in message
    assert ask(items, near=near, walls=[WALL], points=())[1] == data  # точек на карте может и не быть


@pytest.mark.parametrize(
    "target, walls, expected",
    [
        ("", [WALL], "На карте «дом»: у стены ничего не отмечено"),
        ("стул", [WALL], "На карте «дом»: у стены не отмечено: стул"),
        ("стул", [], "На карте «дом» стен пока не нашёл"),
    ],
)
def test_nothing_by_a_wall_and_no_walls_yet_are_different_answers(target, walls, expected):
    message, data = ask([an_item("chair", 1.0, 0.0)], target=target, near="стены", walls=walls)
    assert (message, data["total"]) == (expected, 0)


def test_item_behind_the_wall_is_not_beside_the_point():
    """По прямой до дивана за стеной 2,8 м, но он в соседней комнате: «диван у кухни» - не он."""
    items = [an_item("couch", 7.8, 0.0), an_item("couch", 3.0, 1.0)]
    assert ask(items, target="диван", near="кухни", walls=[WALL])[1]["items"][0]["x"] == 3.0
    assert ask(items, target="диван", near="кухни", walls=[WALL])[1]["total"] == 1
    assert ask(items, target="диван", near="кухни")[1]["total"] == 2  # стен слой ещё не нашёл - судим по прямой
    assert "диван — у стены, от меня 7.8 м впереди" in told(items, walls=[WALL])


def test_item_behind_the_wall_is_better_than_none():
    """Другого дивана у кухни нет: стеной на карте бывает и шкаф, а на «не отмечено» человеку ответить нечего."""
    items = [an_item("couch", 7.8, 0.0), an_item("chair", 3.0, 1.0)]
    assert told(items, target="диван", near="кухни", walls=[WALL]).startswith(
        "На карте «дом»: диван — у стены, 2.8 м от точки «кухня», от меня 7.8 м впереди"
    )
    assert ask(items, near="кухни", walls=[WALL])[1]["total"] == 1  # спросили обо всём - стул рядом есть


@pytest.mark.parametrize(
    ("walls", "beside"),
    [
        ([WALL], False),
        ([{**WALL, "y1": 1.0}, {**WALL, "y2": -1.0}], True),
        ([{**WALL, "x1": 7.6, "x2": 7.6}], True),
        ([{**WALL, "x1": 5.2, "x2": 5.2}], True),
        ([{"x1": 5.0, "y1": 0.0, "x2": 9.0, "y2": 0.0}], True),
    ],
    ids=["стена", "дверь в стене", "лицо самого предмета", "точка у стены", "стена вдоль прямой"],
)
def test_only_a_wall_between_them_parts_the_item_from_the_point(walls, beside):
    items = [an_item("refrigerator", 7.8, 0.0), an_item("chair", 4.0, 1.0)]
    assert ask(items, near="кухни", walls=walls)[1]["total"] == 1 + beside


def test_items_on_both_sides_of_a_wall_are_not_beside_each_other():
    items = [an_item("couch", 6.4, 0.0), an_item("chair", 7.6, 0.0), an_item("chair", 6.2, 1.0)]
    assert [item["x"] for item in ask(items, near="дивана", walls=[WALL])[1]["items"]] == [6.2]


@pytest.mark.parametrize("near", ["стены славы", "Стенки"])
def test_name_given_by_a_person_is_not_a_wall(near):
    """Точку назвали «стена славы», диван — Стенкой: рядом с ними, а не у любой стены."""
    points = [{"name": "стена славы", "x": -6.0, "y": 0.0}]
    items = [an_item("couch", -5.0, 0.0, "Стенка"), an_item("chair", -4.0, 0.0), an_item("bed", 6.5, 0.0)]
    assert "стул" in [item["name"] for item in ask(items, near=near, points=points, walls=[WALL])[1]["items"]]


def test_item_is_told_with_its_nickname_and_the_features_when_asked_about_it():
    """Приметы — в ответ на вопрос о самом предмете: в перечне всего, что стоит, они заслонили бы места."""
    items = [an_item("couch", 6.0, 0.0, "Барсик", ["рыжая обивка", "клетчатый плед"]), an_item("chair", 0.0, 1.0)]
    message, data = ask(items)
    assert "диван Барсик — 1.0 м от точки «кухня»" in message and "обивка" not in message
    assert data["items"][1]["nickname"] == "Барсик"
    assert data["items"][1]["features"] == ["рыжая обивка", "клетчатый плед"]
    assert not {"nickname", "features"} & set(data["items"][0])  # стул без клички
    assert told(items, target="Барсика", points=()) == (
        "На карте «дом»: диван Барсик (рыжая обивка, клетчатый плед) — от меня 6.0 м впереди, видел 10 минут назад"
    )


@pytest.mark.parametrize(
    "said, places",
    [
        ("Барсик", [6.0]),
        ("к Барсику", [6.0]),
        ("диваном Барсиком", [6.0]),
        ("стул Барсик", [6.0]),  # с вещью человек ошибся, кличка — одна
        ("рыжего толстяка", [9.0]),
        ("толстяк рыжий", [9.0]),
        ("рыжим толстяком", [9.0]),
        ("Огонька", [1.0]),  # на месте беглой «ё» — мягкий знак
        ("к Огоньку", [1.0]),
        ("рыжий", []),  # полклички — не кличка
        ("диван", [6.0, 9.0]),
        ("Мурзик", []),
    ],
)
def test_nickname_names_one_item_and_the_class_names_all_of_them(said, places):
    items = [
        an_item("couch", 6.0, 0.0, "Барсик"),
        an_item("couch", 9.0, 0.0, "Рыжий Толстяк"),
        an_item("chair", 1.0, 0.0, "Огонёк"),
    ]
    assert [item["x"] for item in ask(items, target=said)[1]["items"]] == places


def test_item_answers_to_its_former_nickname_until_another_takes_it():
    """Переименовали вчера, а говорят ещё по-старому. Кличка перешла к другому — теперь зовут его."""
    couch = an_item("couch", 6.0, 0.0, "Барсик", ["рыжая обивка"], former=["Рыжик"])
    message, data = ask([couch, an_item("couch", 2.0, 0.0)], target="к Рыжику", points=())
    assert message == (
        "На карте «дом»: диван Барсик (рыжая обивка; раньше — Рыжик) — от меня 6.0 м впереди, видел 10 минут назад"
    )
    assert data["items"][0]["former"] == ["Рыжик"]
    assert "раньше" not in told([couch])
    _, data = ask([couch, an_item("chair", 2.0, 0.0, "Рыжик")], target="Рыжик")
    assert [item["name"] for item in data["items"]] == ["стул"]


def test_unknown_nickname_is_answered_with_the_ones_the_robot_knows():
    items = [an_item("couch", 6.0, 0.0, "Барсик"), an_item("sink", 1.0, 0.0), an_item("chair", 2.0, 0.0, "Огонёк")]
    message = told(items, target="Мурзик")
    assert message.startswith("«Мурзик» на карте не отмечаю. Отмечаю: диван, ")
    assert message.endswith(". По кличкам знаю: диван Барсик, стул Огонёк")
    assert (
        told(items, target="кровать")
        == "На карте «дом» не отмечено: кровать. Есть: диван Барсик, раковина, стул Огонёк"
    )


def test_nickname_is_a_landmark_too():
    """«Что рядом с Барсиком» — с ним одним: у другого дивана ближе не ищем."""
    items = [an_item("couch", 6.0, 0.0, "Барсик"), an_item("couch", -6.0, 0.0), an_item("chair", 7.0, 0.0)]
    items.append(an_item("sink", -6.0, 1.0))
    assert told(items, near="Барсиком") == (
        "На карте «дом»: стул — 1.0 м от предмета «диван Барсик», от меня 7.0 м впереди"
    )
    assert told(items, target="Барсик", near="холла").endswith("от точки «холл» не отмечено: диван Барсик")


def test_lost_item_asked_by_its_nickname_is_told_lost():
    """Кличку робот помнит: «Барсика не отмечаю» было бы неправдой."""
    couch = an_item("couch", 6.0, 0.0, "Барсик", state=map_layer_status.GONE, minutes_ago=90)
    message, data = ask([couch, an_item("chair", 1.0, 0.0)], target="Барсик")
    assert message == "На карте «дом» больше нет: диван Барсик. Видел сегодня в 1:30, потом на месте не нашёл"
    assert data["items"] == []
    assert told([couch, an_item("couch", 3.0, 0.0)], target="диван Барсик") == message  # другой диван — не Барсик
    assert told([couch], target="диван") == "На карте «дом» пока ничего не отмечено"


def test_long_list_of_what_there_is_ends_with_a_count():
    items = [an_item("chair", float(place), 0.0, f"Кличка{letter}") for place, letter in enumerate("абвгдежзиклмн")]
    assert told(items, target="кровать").endswith("стул Кличкам и ещё 1")


def test_empty_map_says_why_nothing_is_being_marked():
    """Почему слой молчит о мебели, важно там, где её не нашлось; нашлась — причина ни к чему."""
    why = "идёт съёмка карты"
    assert told([]) == "На карте «дом» пока ничего не отмечено"
    assert told([], why=why) == f"На карте «дом» пока ничего не отмечено. Сейчас ничего не отмечаю: {why}"
    assert told([an_item("chair", 1.0, 0.0)], target="диван", why=why).endswith(f"Сейчас ничего не отмечаю: {why}")
    assert why not in told([an_item("chair", 1.0, 0.0)], why=why)


def test_gone_item_is_not_told_and_a_doubtful_one_is_told_with_a_doubt():
    items = [
        an_item("couch", 6.0, 0.0, state=map_layer_status.GONE),
        an_item("chair", 1.0, 0.0, state=map_layer_status.STALE, minutes_ago=90),
    ]
    message, data = ask(items)
    assert message == (
        "На карте «дом»: стул — 1.4 м от точки «холл», от меня 1.0 м впереди, видел сегодня в 1:30, "
        "потом на месте не нашёл"
    )
    assert [(item["name"], item["on_place"]) for item in data["items"]] == [("стул", False)]
    assert told(items, target="диван") == "На карте «дом» не отмечено: диван. Есть: стул"


def test_long_list_is_cut_to_the_nearest_and_says_how_many_are_left():
    message, data = ask([an_item("chair", 20.0 - step, 0.0) for step in range(15)], points=())
    assert message.endswith("от меня 17.0 м впереди; ещё 3")
    assert (data["total"], len(data["items"]), data["items"][0]["distance_m"]) == (15, 12, 6.0)


def test_points_of_another_map_are_not_landmarks():
    """Реестр отстал от rtabmap: предметы — с карты слоя, а его точки стоят в чужих координатах."""
    other = {"name": "мастерская", "db_path": "/maps/place-b.db"}
    trouble = "Точки записаны на другой карте, «мастерская»: по ним место не скажу"
    items = [an_item("couch", 6.0, 0.0)]
    assert told(items, active=other) == f"На карте «home»: диван — от меня 6.0 м впереди. {trouble}"
    assert told(items, near="кухни", active=other).endswith(trouble)


@pytest.mark.parametrize("active", [HOME, {"name": "дом", "db_path": None}])
def test_points_serve_when_the_registry_does_not_contradict_the_layer(active):
    assert "1.0 м от точки «кухня»" in told([an_item("couch", 6.0, 0.0)], active=active)


def test_map_the_registry_does_not_know_is_called_by_its_file():
    assert told([an_item("couch", 2.0, 0.0)], active=None).startswith("На карте «home»: диван")


# --- Кому дают кличку ------------------------------------------------------------------------------------------------

BARSIK = an_item("couch", 6.0, 0.0, "Барсик", former=["Рыжик"])
STOOL = an_item("chair", 1.0, 0.0)
LOST_SINK = an_item("sink", 2.0, 0.0, "Мойдодыр", state=map_layer_status.GONE)


def pointed(target, near=""):
    """Диванов на карте два, и Барсик — у стены; стул один, раковина Мойдодыр с карты пропала."""
    layer = heard([BARSIK, an_item("couch", -6.0, 0.0), STOOL, LOST_SINK], walls=[WALL])
    place = map_items.place_of(layer["map"], HOME, (KITCHEN, HALL))
    return map_items.pointed(layer, place, lambda: HERE, NOW, target, near)


@pytest.mark.parametrize(
    "target, class_name",
    [
        ("", ""),
        ("это", ""),
        ("вот этот", ""),
        ("этот диван", "couch"),
        ("вон тому стулу", "chair"),  # на карте стул один, но показали рукой: вдруг это другой
        ("холодильник", "refrigerator"),  # на карту его робот ещё не занёс
        ("раковина", "sink"),  # прежняя пропала — перед роботом другая
    ],
)
def test_item_shown_by_hand_or_new_to_the_map_is_left_to_the_camera(target, class_name):
    assert pointed(target) == map_items.Pointed(class_name=class_name)


@pytest.mark.parametrize(
    "target, near, item",
    [
        ("стул", "", STOOL),
        ("Барсик", "", BARSIK),
        ("этому Барсику", "", BARSIK),
        ("диван Рыжик", "", BARSIK),
        ("диван", "кухни", BARSIK),
        ("диван", "стены", BARSIK),
    ],
)
def test_item_named_by_words_is_the_one_on_the_map(target, near, item):
    assert pointed(target, near) == map_items.Pointed(item_id=item["item_id"])


def test_several_items_of_the_kind_are_listed_to_choose_from():
    couches = pointed("диван")
    assert couches.trouble.startswith("На карте «дом» несколько: диван Барсик — у стены, 1.0 м от точки «кухня»")
    assert [option.get("nickname") for option in couches.options] == ["Барсик", None]
    assert (couches.item_id, couches.class_name) == ("", "")


@pytest.mark.parametrize(
    "target, near, trouble",
    [
        ("пылесос", "", "«пылесос» на карте не отмечаю"),
        ("Мойдодыр", "", "На карте «дом» больше нет: раковина Мойдодыр"),
        ("кровать", "кухни", "На карте «дом» не отмечено: кровать"),  # место назвали — значит, не перед роботом
        ("стул", "спальни", "Места «спальни» не знаю"),
    ],
)
def test_item_that_is_not_on_the_map_gets_no_nickname(target, near, trouble):
    refused = pointed(target, near)
    assert refused.trouble.startswith(trouble)
    assert (refused.item_id, refused.options) == ("", ())


# --- Тул -------------------------------------------------------------------------------------------------------------


class Node:
    """Нода сервера: часы, журнал и подписки. Слушает слой :class:`MapLayerSource`, общий на тулы о предметах карты."""

    def __init__(self):
        self.subscriptions = []
        self.warnings = []

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions.append((topic, callback, qos))

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(NOW * 1e9)))

    def get_logger(self):
        return SimpleNamespace(warning=self.warnings.append)


@pytest.fixture
def server(monkeypatch):
    """Тул на ноде с настоящим реестром: карта «дом» и точка «кухня»."""
    qos = SimpleNamespace(
        QoSProfile=lambda **settings: settings,
        DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL="transient_local"),
        ReliabilityPolicy=SimpleNamespace(RELIABLE="reliable"),
    )
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    store = WaypointStore(db_path=":memory:")
    store.set_active_map(store.create_map("дом", db_path="/maps/home.db"))
    store.save_waypoint("кухня", KITCHEN["x"], KITCHEN["y"], 0.0, frame_id="map")
    node = Node()
    things = ThingMemory(ThingsStore(":memory:"), lambda *sent: None, lambda text: None)
    yield SimpleNamespace(node=node, tool=MapItemsTool(node, store, lambda: HERE, MapLayerSource(node), things))
    store.close()


def hear(server, text):
    ((_topic, callback, _qos),) = server.node.subscriptions
    callback(SimpleNamespace(data=text))


def test_tool_listens_to_the_layer_as_a_latecomer(server):
    """Слой говорит редко: без защёлки тул после перезапуска не знал бы ничего до следующей перемены."""
    ((topic, _callback, qos),) = server.node.subscriptions
    assert topic == map_layer_status.TOPIC
    assert qos == {"depth": 1, "reliability": "reliable", "durability": "transient_local"}


def test_silent_layer_is_a_failure_not_an_empty_map(server):
    result = server.tool.execute()
    assert result.success is False
    assert result.message == "Что стоит на карте, не знаю: слой карты молчит"


def test_tool_answers_from_the_last_message_of_the_layer(server):
    hear(server, map_layer_status.payload(NOW, "home", True, "", [an_item("couch", 5.0, 1.0)]))
    items = [an_item("couch", 6.0, 0.0), an_item("couch", -5.0, 0.0), an_item("chair", 5.0, 1.0)]
    hear(server, map_layer_status.payload(NOW, "home", True, "", items))
    result = server.tool.execute(target="диван", near="кухня")
    assert result.success is True
    assert result.message == (
        "На карте «дом»: диван — 1.0 м от точки «кухня», от меня 6.0 м впереди, видел 10 минут назад"
    )
    assert [item["name"] for item in result.data["items"]] == ["диван"]


def test_foreign_message_leaves_the_last_layer_in_place(server):
    hear(server, map_layer_status.payload(NOW, "home", True, "", [an_item("couch", 6.0, 0.0)]))
    hear(server, '{"v": 2, "items": []}')
    assert "диван" in server.tool.execute().message
    assert len(server.node.warnings) == 1 and map_layer_status.TOPIC in server.node.warnings[0]


def test_item_written_by_the_layer_node_has_every_field_the_tool_reads(server):
    """Сообщение собрано из ``MapItem`` ноды слоя: переименуют в нём поле — упадёт здесь, а не на роботе."""
    model = pytest.importorskip("rob_box_perception.map_layer.model", reason="rob_box_perception не в PYTHONPATH")
    portrait = model.Portrait(("рыжая обивка",), "Барсик", model.ROBOT)
    couch = model.MapItem("a1", "couch", model.CONFIRMED, 6.0, 0.0, 1.8, 5, NOW - 600.0, NOW - 600.0, portrait=portrait)
    hear(server, map_layer_status.payload(NOW, "home", True, "", [asdict(couch)]))
    assert "диван Барсик (рыжая обивка) — 1.0 м от точки «кухня»" in server.tool.execute(target="Барсик").message


def test_layer_that_does_not_send_portraits_and_walls_yet_is_read_as_before(server):
    """Слой на Main и тул на Sound обновляются не в одну минуту."""
    couch = an_item("couch", 6.0, 0.0)
    del couch["portrait"]
    message = json.loads(map_layer_status.payload(NOW, "home", True, "", [couch]))
    del message["walls"]
    hear(server, json.dumps(message))
    assert "диван — 1.0 м от точки «кухня»" in server.tool.execute(target="диван").message


def test_tool_reads_and_waits_for_the_pose_like_the_other_point_tools(server):
    assert server.tool.read_only is True
    assert server.tool.execution_type is ToolExecutionType.FAST
    assert [parameter.name for parameter in server.tool.parameters if parameter.required] == []


def test_personality_sees_the_tool(server):
    assert server.tool.llm_visible is True
    assert kn.TOOL_CLASSES[server.tool.name] == "query"

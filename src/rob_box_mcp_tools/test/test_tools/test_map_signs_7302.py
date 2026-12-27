"""Надписи карты в разговоре (#7302): «где было написано про огнетушитель?», «подъедь к табличке «Склад»».

Контракт:
  1. Надпись зовут словами с неё, в любом падеже, или просто «табличка»; место - теми же словами, что у предмета.
  2. «Табличка на холодильнике» - о табличке, «холодильник» - о холодильнике; номер кабинета - точь-в-точь.
  3. Подъезжает с той стороны, с которой её читают. Подходят несколько - не едет и спрашивает.
  4. Такой надписи нет - сказано и то, что робот читал.
"""

from __future__ import annotations

import math

import pytest

from rob_box_mcp_tools.core import map_items, map_signs
from rob_box_mcp_tools.core.map_item_approach import GAPS_M
from rob_box_mcp_tools.map_pose import MapPose
from rob_box_nav_common import map_layer_status

from . import test_issue_4369_go_to_map_item as road
from .test_issue_4369_go_to_map_item import BODY, robot, store  # noqa: F401 - стенд поездки и его фикстуры

pytestmark = pytest.mark.unit

NOW = road.NOW
HERE = MapPose("ok", x=0.0, y=0.0, theta=0.0)
KITCHEN = {"name": "кухня", "x": 3.0, "y": 1.0}


def a_sign(text, x, y, place="табличка на стене", facing=math.pi, minutes_ago=10):
    """Надпись слоя; смотрит она навстречу роботу, что стоит в начале карты."""
    return {
        "sign_id": f"{text}@{x},{y}",
        "text": text,
        "place": place,
        "x": x,
        "y": y,
        "facing": facing,
        "width_m": 0.4,
        "up_m": 0.2,
        "first_read": NOW - 60.0 * minutes_ago,
        "last_read": NOW - 60.0 * minutes_ago,
        "reads": 1,
    }


EXTINGUISHER = a_sign("Огнетушитель проверен 03.2026", 4.0, 0.0)
OFFICE = a_sign("Каб. 312", 0.0, 3.0, place="табличка на двери", facing=-math.pi / 2.0)
STORE = a_sign("Склад № 3", 0.0, -3.0, place="листок на холодильнике", facing=math.pi / 2.0)
SIGNS = (EXTINGUISHER, OFFICE, STORE)
FRIDGE = {**road.an_item("refrigerator", 0.0, -3.4), "portrait": {}}


def heard(signs=SIGNS, items=()):
    """Сообщение слоя тем же путём, что на роботе."""
    return map_layer_status.parse(map_layer_status.payload(NOW, "place-home", True, "", items, signs=signs))


def ask(target, signs=SIGNS, items=(), near=""):
    layer = heard(signs, items)
    place = map_items.Place("дом", [KITCHEN])
    return map_items.answer(layer, place, lambda: HERE, NOW, target, near)


def test_where_it_was_written():
    message, data = ask("огнетушитель")
    assert message == (
        "На карте «дом»: надпись «Огнетушитель проверен 03.2026» (табличка на стене) — 1.4 м от точки «кухня», "
        "от меня 4.0 м впереди, читал 10 минут назад"
    )
    (sign,) = data["items"]
    assert (sign["name"], sign["text"], sign["on"]) == ("надпись", "Огнетушитель проверен 03.2026", "табличка на стене")
    assert (sign["x"], sign["y"], sign["distance_m"], data["total"]) == (4.0, 0.0, 4.0, 1)
    assert "nickname" not in sign


@pytest.mark.parametrize(
    "said, found",
    [
        ("про огнетушители", [EXTINGUISHER]),
        ("табличка про огнетушитель", [EXTINGUISHER]),
        ("к табличке «Склад»", [STORE]),
        ("склада", [STORE]),
        ("312", [OFFICE]),
        ("кабинет 313", []),
        ("табличка на двери", [OFFICE]),
        ("табличка на холодильнике", [STORE]),
        ("листок", [EXTINGUISHER, OFFICE, STORE]),
        ("таблички", [EXTINGUISHER, OFFICE, STORE]),
        ("аптечка", []),
        ("вывеска «Аптека»", []),
    ],
)
def test_a_sign_is_called_by_its_own_words(said, found):
    chosen = map_signs.meant(said, map_signs.as_items(heard()))
    assert [sign["text"] for sign in chosen] == [sign["text"] for sign in found]


def test_an_item_and_a_sign_on_it_are_not_mixed_up():
    fridge, _ = ask("холодильник", items=[FRIDGE])
    assert fridge.startswith("На карте «дом»: холодильник — ") and "Склад" not in fridge
    sign, _ = ask("табличка на холодильнике", items=[FRIDGE])
    assert "надпись «Склад № 3» (листок на холодильнике)" in sign


def test_everything_on_the_map_includes_what_was_read():
    message, data = ask("", items=[FRIDGE])
    assert data["total"] == 4 and "холодильник — " in message and "надпись «Каб. 312» — " in message


@pytest.mark.parametrize(
    "target, signs, expected",
    [
        (
            "вывеска «Аптека»",
            [OFFICE],
            "На карте «дом» такой надписи нет. Прочитал: надпись «Каб. 312»",
        ),
        ("табличка", [], "На карте «дом» такой надписи нет. Ни одной ещё не прочитал"),
    ],
)
def test_no_such_sign_is_told_with_what_was_read(target, signs, expected):
    message, data = ask(target, signs=signs)
    assert (message, data["total"]) == (expected, 0)


def test_an_unknown_word_names_both_items_and_signs():
    message, _ = ask("аптечка", signs=[OFFICE])
    assert message.startswith("«аптечка» на карте не отмечаю. Отмечаю: ") and message.endswith(
        "Прочитал: надпись «Каб. 312»"
    )


def test_a_layer_without_signs_answers_as_before():
    """Слой прежней версии надписей не слал."""
    layer = heard(items=[FRIDGE])
    del layer["signs"]
    message, _ = map_items.answer(layer, map_items.Place("дом"), lambda: HERE, NOW)
    assert message.startswith("На карте «дом»: холодильник — ")


# --- поездка ---


def test_drives_up_to_the_side_it_is_read_from(robot):  # noqa: F811
    tool = robot(heard())
    result = tool.execute(target="к табличке про огнетушитель")
    assert result.message == "Подъехал к надписи «Огнетушитель проверен 03.2026»"
    ((_frame, x, y, heading),) = tool.nav_client.goals
    assert (x, y) == pytest.approx((4.0 - BODY.radius_m - GAPS_M[0], 0.0)) and heading == pytest.approx(0.0)
    assert result.data["item"]["text"] == "Огнетушитель проверен 03.2026"


def test_the_sign_on_the_far_side_of_a_door_is_read_from_there(robot):  # noqa: F811
    """Табличка смотрит от робота: он объедет дверь, а не упрётся в её обратную сторону."""
    behind = a_sign("Щитовая", 4.0, 0.0, facing=0.0)
    tool = robot(heard([behind]))
    tool.execute(target="щитовая")
    ((_frame, x, _y, _heading),) = tool.nav_client.goals
    assert x > 4.0


def test_several_signs_are_a_question(robot):  # noqa: F811
    tool = robot(heard())
    result = tool.execute(target="табличка")
    assert result.success is False and tool.nav_client.goals == []
    assert len(result.data["options"]) == 3 and "К какому ехать?" in result.message


def test_a_nickname_is_not_given_to_a_sign():
    """Клички - предметам: «назови табличку Марусей» надпись с карты не выбирает."""
    pointed = map_items.pointed(heard(), map_items.Place("дом"), lambda: HERE, NOW, "огнетушитель")
    assert pointed.item_id == "" and pointed.trouble

"""Приметы и клички Предметов: что слой берёт из ответа модели и кого просит рассмотреть (ADR-0169 §3, #4369)."""

from __future__ import annotations

from dataclasses import replace

import pytest

from rob_box_perception.map_layer import CANDIDATE, CONFIRMED, GONE, STALE, MapItem, MapLayer
from rob_box_perception.map_layer.model import HUMAN, NAMED, ROBOT, UNNAMED, Portrait
from rob_box_perception.map_layer.naming import after_answer, features_from, needs_portrait, nickname_from
from rob_box_perception.map_layer.params import PortraitParams
from rob_box_perception.map_layer.portraits import NO, UNSURE, YES, Answer

from .scene import Room, kinds, pose

PARAMS = PortraitParams()
NOW = 50_000.0
HOUR = 3600.0
COUCH = MapItem("a1", "couch", CONFIRMED, x=2.8, y=0.0, extent_m=0.8, hits=9, first_seen=1.0, last_seen=2.0)
BUSY = {"Рыжик": "это chair", "Марина": "так зовут человека"}

#: Два места, откуда видно предмет в (2,8; 0).
NEAR = pose(0.0, 0.0)
SIDE = pose(0.0, 0.8, -10.0)


def _with(item: MapItem = COUCH, **portrait) -> MapItem:
    return replace(item, portrait=Portrait(**portrait))


def _yes(nickname: str = "Рыжик", *features: str, item_id: str = "a1") -> Answer:
    return Answer(item_id, 1.0, YES, features, nickname)


# --- кличка ---


@pytest.mark.parametrize(
    "told, nickname",
    [
        ("Барсик", "Барсик"),
        ("«Пёстрый Кот».", "Пёстрый Кот"),
        ("Кличка: Плюш-Малыш", "Плюш-Малыш"),
        ("Рыжуля", "Рыжуля"),
    ],
    ids=["слово", "в кавычках", "с подписью", "похожа на занятую"],
)
def test_nickname_is_one_or_two_russian_words(told, nickname):
    assert nickname_from(told, BUSY) == (nickname, "")


@pytest.mark.parametrize(
    "told, problem",
    [
        ("", "empty"),
        ("рыжик", "invalid"),
        ("Рыжий пушистый кот", "длинная"),
        ("Незнакомец", "stranger"),
        ("Rusty", "не по-русски"),
        ("Диван", "так зовут саму вещь"),
        ("Софа", "invalid"),
        ("Старая Тахта", "так зовут саму вещь"),
        ("Толстый Холодильник", "так зовут саму вещь"),
        ("Рыжик", "занято, «Рыжик» — это chair"),
        ("Большой Рыжик", "занято, «Рыжик» — это chair"),
        ("Марина", "занято, «Марина» — так зовут человека"),
    ],
)
def test_unfit_nickname_says_why(told, problem):
    nickname, why = nickname_from(told, BUSY)
    assert nickname == ""
    assert problem in why


def test_declined_name_is_the_same_name():
    """«Поезжай к Рыжику» не должно значить двоих."""
    assert nickname_from("Рыжику", {"Рыжик": "это chair"})[0] == ""
    assert nickname_from("Рыжик", {"Рыжику Старому": "это chair"})[0] == ""


def test_nickname_with_yo_is_the_same_as_without_it():
    """Модель пишет «ё» через раз."""
    assert nickname_from("Звездочка", {"Звёздочка": "это chair"})[0] == ""


# --- приметы ---


@pytest.mark.parametrize(
    "told, features",
    [
        (["Рыжая обивка.", "рыжая  обивка", "Клетчатый плед"], ("рыжая обивка", "клетчатый плед")),
        (["тёмно-синий"], ("тёмно-синий",)),
        (["на нём лежит большой клетчатый плед", "red fabric", "", "…"], ()),
        (["раз", "два", "три", "четыре", "пять"], ("раз", "два", "три", "четыре")),
        ([], ()),
    ],
    ids=["повтор и знаки", "дефис", "рассказ и не по-русски", "не больше четырёх", "пусто"],
)
def test_features_are_short_russian_words(told, features):
    assert features_from(told) == features


# --- Предмет после ответа ---


def test_good_answer_gives_features_and_a_nickname():
    before = _with(rejections=1, tries=1, asked_at=NOW - HOUR)
    event = after_answer(before, _yes("Барсик", "рыжая обивка"), BUSY, NOW, PARAMS)
    assert event.kind == NAMED
    assert event.item == _with(
        features=("рыжая обивка",), nickname="Барсик", nickname_source=ROBOT, rejections=0, tries=2, asked_at=NOW
    )
    assert event.detail == "«Барсик»: рыжая обивка"


def test_unfit_nickname_does_not_lose_the_features():
    event = after_answer(COUCH, _yes("Рыжик", "рыжая обивка"), BUSY, NOW, PARAMS)
    assert event.kind == UNNAMED
    assert event.item == _with(features=("рыжая обивка",), tries=1, asked_at=NOW)
    assert event.detail == "кличка «Рыжик» — занято, «Рыжик» — это chair; рыжая обивка"


def test_two_refusals_in_a_row_drop_the_item():
    """Детектор ошибся классом: робот не должен показывать людям диван, которого нет."""
    first = after_answer(COUCH, Answer("a1", 1.0, NO), {}, NOW, PARAMS)
    assert (first.kind, first.item.state, first.item.portrait.rejections) == (UNNAMED, CONFIRMED, 1)
    second = after_answer(first.item, Answer("a1", 2.0, NO), {}, NOW + HOUR, PARAMS)
    assert (second.kind, second.item.state) == (GONE, GONE)
    assert second.detail.startswith("vlm_rejected")


@pytest.mark.parametrize("answer, rejections", [(_yes("Рыжик"), 0), (Answer("a1", 1.0, UNSURE), 1)])
def test_refusals_are_counted_until_the_thing_is_recognized(answer, rejections):
    """«Не разглядел» прежнего «нет» не отменяет, а «да» — отменяет."""
    event = after_answer(_with(rejections=1, tries=1), answer, BUSY, NOW, PARAMS)
    assert (event.kind, event.item.portrait.rejections, event.item.portrait.tries) == (UNNAMED, rejections, 2)


def test_silence_of_the_model_is_not_an_attempt():
    """Нет сети или кадр снят с неверной позы — о самом предмете это не говорит, но спрашиваем снова не сразу."""
    event = after_answer(COUCH, Answer("a1", 1.0, trouble="модель не ответила"), {}, NOW, PARAMS)
    assert (event.kind, event.detail) == (UNNAMED, "модель не ответила")
    assert event.item == _with(asked_at=NOW)


# --- кого рассмотреть ---


@pytest.mark.parametrize(
    "item, needed",
    [
        (COUCH, True),
        (replace(COUCH, state=CANDIDATE), False),
        (replace(COUCH, state=STALE), False),
        (replace(COUCH, state=GONE), False),
        (_with(nickname="Барсик", nickname_source=HUMAN), False),
        (_with(tries=1, asked_at=NOW - HOUR + 1.0), False),
        (_with(tries=1, asked_at=NOW - HOUR), True),
        (_with(tries=1, asked_at=NOW + 1.0), True),
        (_with(tries=3, asked_at=NOW - 100 * HOUR), False),
    ],
    ids=[
        "новый",
        "кандидат",
        "не нашёлся на месте",
        "пропал",
        "с кличкой",
        "спрашивали только что",
        "прошёл час",
        "часы ушли назад",
        "три ответа",
    ],
)
def test_who_needs_a_portrait(item, needed):
    assert needs_portrait(item, NOW, PARAMS) is needed


# --- слой ---


def _room(*nicknames: str) -> Room:
    """Комната с подтверждённым диваном."""
    room = Room()
    room.put("couch", 2.8, 0.0)
    room.drive_by(NEAR, SIDE)
    for nickname in nicknames:
        _tell(room, _yes(nickname))
    return room


def _tell(room: Room, answer: Answer, people=()):
    """Модель рассмотрела диван и сказала это о нём."""
    return room.layer.answered(replace(answer, item_id=room.item("couch").item_id), people, room.now)


def test_couch_is_wanted_until_it_has_a_nickname():
    room = Room()
    room.put("couch", 2.8, 0.0)
    room.drive_by(NEAR)
    assert room.layer.wanted(room.now) == ()
    room.drive_by(SIDE)
    assert room.layer.wanted(room.now) == (room.item("couch").item_id,)
    assert _tell(room, _yes("Барсик")).kind == NAMED
    assert room.layer.wanted(room.now + 100 * HOUR) == ()


def test_nobody_is_wanted_while_the_pose_is_doubted():
    """Ни дивана, ни холодильника на местах нет: робот думает, что стоит не там, и покажет модели не то."""
    room = Room()
    room.put("couch", 2.8, -0.5)
    room.put("refrigerator", 2.8, 0.5)
    room.drive_by(NEAR, SIDE)
    assert len(room.layer.wanted(room.now)) == 2
    room.take("couch", "refrigerator")
    room.drive_by(NEAR)
    assert room.layer.suspected
    assert room.layer.wanted(room.now) == ()


def test_neighbour_and_person_names_are_taken():
    room = _room("Барсик")
    room.put("chair", 2.8, 1.0)
    room.drive_by(NEAR, SIDE)
    chair = room.item("chair").item_id
    for nickname, why in (("Барсик", "«Барсик» — это couch"), ("Марина", "«Марина» — так зовут человека")):
        event = room.layer.answered(_yes(nickname, item_id=chair), ("Марина",), room.now)
        assert (event.kind, why in event.detail) == (UNNAMED, True)


def test_rejected_item_does_not_come_back():
    """Детектор видит диван там, где модель дважды сказала «это не он», и увидит его там завтра."""
    room = _room()
    _tell(room, Answer("", 1.0, NO))
    assert _tell(room, Answer("", 2.0, NO)).kind == GONE
    assert kinds(room.drive_by(*(NEAR, SIDE) * 5)) == []
    assert [item.state for item in room.layer.items() if item.state != CANDIDATE] == [GONE]
    assert room.layer.wanted(room.now + 100 * HOUR) == ()


def test_rejected_item_does_not_keep_a_real_one_out():
    """В двух метрах от ошибки детектора стоит настоящий диван."""
    room = _room()
    _tell(room, Answer("", 1.0, NO))
    _tell(room, Answer("", 2.0, NO))
    room.put("other", 2.8, 2.0, class_name="couch")
    assert kinds(room.drive_by(pose(0.0, 2.0), pose(0.0, 1.2, 10.0))) == ["confirmed"]


def test_couch_that_came_back_has_the_same_nickname():
    room = _room("Барсик")
    room.take("couch")
    for camera in (NEAR, SIDE) * 4:
        room.drive_by(camera)
    assert room.state("couch") == GONE
    room.put("couch", 2.9, 0.1)
    assert kinds(room.drive_by(NEAR, SIDE)) == ["returned"]
    assert room.item("couch").portrait.nickname == "Барсик"


@pytest.mark.parametrize(
    "older, newer, nickname",
    [
        ({"nickname": "Рыжик", "nickname_source": ROBOT}, {"nickname": "Барсик", "nickname_source": HUMAN}, "Барсик"),
        ({"nickname": "Рыжик", "nickname_source": ROBOT}, {"nickname": "Барсик", "nickname_source": ROBOT}, "Рыжик"),
        ({"tries": 2}, {"nickname": "Барсик", "nickname_source": ROBOT}, "Барсик"),
    ],
    ids=["сказал человек", "обе от робота — старшая", "у старшего клички нет"],
)
def test_two_that_became_one_keep_the_nickname(older, newer, nickname):
    items = [_with(**older), _with(replace(COUCH, item_id="b2", first_seen=5.0, x=2.9), **newer)]
    room = Room(MapLayer(items=items))
    room.put("couch", 2.8, 0.0)
    assert kinds(room.look(NEAR)) == ["merged"]
    assert (room.item("couch").item_id, room.item("couch").portrait.nickname) == ("a1", nickname)


def test_late_answer_changes_nothing():
    """Пока модель думала, диван получил кличку, пропал или карту сменили."""
    room = _room("Барсик")
    before = room.layer.items()
    assert _tell(room, _yes("Рыжик")) is None
    assert room.layer.answered(_yes("Рыжик", item_id="нет такого"), (), room.now) is None
    assert room.layer.items() == before
    gone = MapLayer(items=[replace(COUCH, state=GONE)])
    assert gone.answered(_yes("Рыжик"), (), NOW) is None

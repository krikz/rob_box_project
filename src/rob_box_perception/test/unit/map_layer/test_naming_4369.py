"""Приметы и клички Предметов: что слой берёт из ответа модели и кого просит рассмотреть (ADR-0169 §3, #4369)."""

from __future__ import annotations

from dataclasses import replace

import pytest

from rob_box_perception.map_layer import CANDIDATE, CONFIRMED, GONE, STALE, MapItem, MapLayer
from rob_box_perception.map_layer.model import HUMAN, NAMED, ROBOT, UNNAMED, Portrait
from rob_box_perception.map_layer.naming import (
    after_answer,
    features_from,
    human_nickname,
    needs_portrait,
    nickname_from,
    renamed,
)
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


# --- кличка от человека ---


@pytest.mark.parametrize(
    "told, nickname",
    [
        ("барсик", "Барсик"),
        ("«Старый Рыжий Кот».", "Старый Рыжий Кот"),
        ("рыжий диван", "Рыжий диван"),
        ("Плюш-Малыш", "Плюш-Малыш"),
        ("Благороднейший Пушистый Медоед", "Благороднейший Пушистый Медоед"),
    ],
    ids=["со строчной", "три слова в кавычках", "с названием вещи", "через дефис", "30 знаков"],
)
def test_human_may_call_the_thing_what_he_likes(told, nickname):
    assert human_nickname(told, BUSY) == (nickname, "")


@pytest.mark.parametrize(
    "told, problem",
    [
        (" «» ", "новая кличка не сказана"),
        ("Rusty", "кличка «Rusty» не подходит: нужны русские слова без цифр"),
        ("Барсик 2", "кличка «Барсик 2» не подходит: нужны русские слова без цифр"),
        ("-", "кличка «-» не подходит: нужны русские слова без цифр"),
        ("Я", "кличка «Я» не подходит: нужно до трёх слов, от 2 до 30 букв"),
        ("Очень Старый Рыжий Кот", "кличка «Очень Старый Рыжий Кот» не подходит: нужно до трёх слов, от 2 до 30 букв"),
        (
            "Благороднейший Косматый Медведь",
            "кличка «Благороднейший Косматый Медведь» не подходит: нужно до трёх слов, от 2 до 30 букв",
        ),
        ("диван", "кличка «диван» не подходит: так зовут саму вещь"),
        ("Стул-Кресло", "кличка «Стул-Кресло» не подходит: так зовут саму вещь"),
        ("Рыжику", "кличка «Рыжику» занята: это chair"),
        ("Марина", "кличка «Марина» занята: так зовут человека"),
    ],
)
def test_unfit_nickname_from_a_human_is_refused_with_a_phrase(told, problem):
    assert human_nickname(told, BUSY) == ("", problem)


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


def test_model_does_not_argue_with_a_human():
    """Диван показал и назвал человек: «это другая вещь» — ошибка модели, а от неё нужны одни приметы."""
    item = renamed(_with(rejections=1), "Барсик").item
    for _ in range(PARAMS.rejections_to_drop):
        event = after_answer(item, Answer("a1", 1.0, NO), BUSY, NOW, PARAMS)
        item = event.item
    assert (event.kind, item.state, item.portrait.rejections) == (UNNAMED, CONFIRMED, 0)
    event = after_answer(item, _yes("Плюш", "рыжая обивка"), BUSY, NOW, PARAMS)
    assert (event.kind, event.detail) == (NAMED, "«Барсик»: рыжая обивка")
    portrait = event.item.portrait
    assert (portrait.nickname, portrait.nickname_source, portrait.features) == ("Барсик", HUMAN, ("рыжая обивка",))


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
        (_with(nickname="Барсик", nickname_source=ROBOT), False),
        (_with(nickname="Барсик", nickname_source=HUMAN), True),
        (_with(nickname="Барсик", nickname_source=HUMAN, features=("рыжая обивка",)), False),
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
        "назван человеком",
        "назван человеком и описан",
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


def _rename(room: Room, nickname: str, people=()) -> str:
    """Человек назвал диван. Вернуть, что записал журнал, а не вышло — чем плоха кличка."""
    event, problem = room.layer.rename(room.item("couch").item_id, nickname, people)
    return problem or event.detail


def test_last_word_is_for_a_human():
    """Кличка робота становится прежней, приметы остаются, и о диване ещё спросят по старой."""
    room = _room()
    _tell(room, _yes("Рыжик", "рыжая обивка"))
    assert _rename(room, "барсик") == "«Барсик» — так назвал человек, раньше «Рыжик»"
    portrait = room.item("couch").portrait
    assert (portrait.nickname, portrait.nickname_source, portrait.former) == ("Барсик", HUMAN, ("Рыжик",))
    assert portrait.features == ("рыжая обивка",)
    assert _rename(room, "Барсик") == "«Барсик» — так назвал человек"
    _rename(room, "Мурзик")
    _rename(room, "Рыжик")
    assert room.item("couch").portrait.former == ("Барсик", "Мурзик")


def test_thing_a_human_named_is_not_a_guess_any_more():
    """Робот видел диван с одного места и ещё не верил, что он есть; человек сказал, что есть."""
    room = Room()
    room.put("couch", 2.8, 0.0)
    room.look(NEAR)
    assert room.state("couch") == CANDIDATE
    _rename(room, "Барсик")
    assert room.state("couch") == CONFIRMED
    assert room.layer.wanted(room.now) == (room.item("couch").item_id,)


@pytest.mark.parametrize(
    "state, problem", [(STALE, ""), (GONE, "этого предмета на карте уже нет")], ids=["не нашёлся", "пропал"]
)
def test_name_does_not_tell_that_the_thing_is_back(state, problem):
    layer = MapLayer(items=[replace(COUCH, state=state)])
    assert layer.rename("a1", "Барсик", ())[1] == problem
    assert layer.rename("нет такого", "Барсик", ())[1] == "этого предмета на карте уже нет"
    assert [item.state for item in layer.items()] == [state]


def test_human_can_not_take_a_nickname_of_a_neighbour():
    chair = _with(replace(COUCH, item_id="b2", class_name="chair", y=2.0), nickname="Рыжик", nickname_source=ROBOT)
    room = Room(MapLayer(items=[COUCH, chair]))
    assert _rename(room, "Рыжик") == "кличка «Рыжик» занята: это стул"
    assert _rename(room, "Марина", people=("Марина",)) == "кличка «Марина» занята: так зовут человека"
    assert room.layer.items() == (COUCH, chair)


def test_nickname_of_a_lost_couch_goes_to_the_new_one():
    """Барсика увезли, на его месте новый диван, и зовут его так же. О старом помним, что так звали и его."""
    lost = _with(replace(COUCH, item_id="b2", state=GONE), nickname="Барсик", nickname_source=HUMAN)
    layer = MapLayer(items=[COUCH, lost])
    assert layer.rename("a1", "Барсик", ())[1] == ""
    portraits = [item.portrait for item in layer.items()]
    assert [(one.nickname, one.nickname_source, one.former) for one in portraits] == [
        ("Барсик", HUMAN, ()),
        ("", "", ("Барсик",)),
    ]


def test_neighbour_and_person_names_are_taken():
    room = _room("Барсик")
    room.put("chair", 2.8, 1.0)
    room.drive_by(NEAR, SIDE)
    chair = room.item("chair").item_id
    for nickname, why in (("Барсик", "«Барсик» — это диван"), ("Марина", "«Марина» — так зовут человека")):
        event = room.layer.answered(_yes(nickname, item_id=chair), ("Марина",), room.now)
        assert (event.kind, why in event.detail) == (UNNAMED, True)


def test_robot_does_not_take_a_former_nickname():
    """О диване ещё спросят по старой кличке: «Барсиком» не должен оказаться стул."""
    room = _room("Барсик")
    _rename(room, "Мурзик")
    room.put("chair", 2.8, 1.0)
    room.drive_by(NEAR, SIDE)
    event = room.layer.answered(_yes("Барсик", item_id=room.item("chair").item_id), (), room.now)
    assert (event.kind, "занято, «Барсик» — это диван" in event.detail) == (UNNAMED, True)


def test_rejected_item_does_not_come_back():
    """Детектор видит диван там, где модель дважды сказала «это не он», и увидит его там завтра."""
    room = _room()
    _tell(room, Answer("", 1.0, NO))
    assert _tell(room, Answer("", 2.0, NO)).kind == GONE
    assert kinds(room.drive_by(*(NEAR, SIDE) * 5)) == []
    assert [item.state for item in room.layer.items() if item.state != CANDIDATE] == [GONE]
    assert room.layer.wanted(room.now + 100 * HOUR) == ()


def test_rejected_item_is_not_missed_any_more():
    """Дивана не нашли, и модель его забраковала. Не нашлась и кровать — это одна пропажа, поза ни при чём."""
    room = _room()
    room.put("bed", 0.0, 2.8)
    room.drive_by(pose(0.0, 0.0, 90.0), pose(0.8, 0.0, 100.0))
    room.take("couch", "bed")
    room.drive_by(NEAR)
    assert room.item("couch").misses == 1
    _tell(room, Answer("", 1.0, NO))
    _tell(room, Answer("", 2.0, NO))
    assert kinds(room.drive_by(pose(0.0, 0.0, 90.0))) == []
    assert (room.state("couch"), room.item("bed").misses) == (GONE, 1)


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
    "older, newer, nicknames",
    [
        (
            {"nickname": "Рыжик", "nickname_source": ROBOT, "former": ("Огонёк",)},
            {"nickname": "Барсик", "nickname_source": HUMAN, "former": ("Плюш",)},
            ("Барсик", "Плюш", "Огонёк", "Рыжик"),
        ),
        (
            {"nickname": "Рыжик", "nickname_source": ROBOT},
            {"nickname": "Барсик", "nickname_source": ROBOT},
            ("Рыжик", "Барсик"),
        ),
        ({"tries": 2}, {"nickname": "Барсик", "nickname_source": ROBOT}, ("Барсик",)),
    ],
    ids=["сказал человек", "обе от робота — старшая", "у старшего клички нет"],
)
def test_two_that_became_one_keep_the_nicknames(older, newer, nicknames):
    """Одна кличка нынешняя, остальные — прежние: по ним о нём ещё спросят."""
    items = [_with(**older), _with(replace(COUCH, item_id="b2", first_seen=5.0, x=2.9), **newer)]
    room = Room(MapLayer(items=items))
    room.put("couch", 2.8, 0.0)
    assert kinds(room.look(NEAR)) == ["merged"]
    portrait = room.item("couch").portrait
    assert (room.item("couch").item_id, (portrait.nickname, *portrait.former)) == ("a1", nicknames)


def test_late_answer_changes_nothing():
    """Пока модель думала, диван получил кличку, пропал или карту сменили."""
    room = _room("Барсик")
    before = room.layer.items()
    assert _tell(room, _yes("Рыжик")) is None
    assert room.layer.answered(_yes("Рыжик", item_id="нет такого"), (), room.now) is None
    assert room.layer.items() == before
    gone = MapLayer(items=[replace(COUCH, state=GONE)])
    assert gone.answered(_yes("Рыжик"), (), NOW) is None

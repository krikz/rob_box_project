"""О чём Vision Pi и слой договорились: вопрос модели, её ответ и тема ``/map_layer/portraits`` (ADR-0169 §3, #4369)."""

from __future__ import annotations

import json
from dataclasses import replace

import pytest

from rob_box_perception.map_layer.params import PortraitParams
from rob_box_perception.map_layer.portraits import (
    NO,
    SCHEMA,
    TOPIC,
    UNSURE,
    YES,
    Answer,
    parse,
    payload,
    question,
    read,
)

ANSWER = Answer("a1", 1797957123.52, YES, ("рыжая обивка", "клетчатый плед"), "Рыжик")
TOLD = {"matches_class": "yes", "features": ["рыжая обивка", "клетчатый плед"], "nickname": "Рыжик"}


def test_question_names_the_thing_and_the_taken_nicknames():
    asked = question("диван", ["Барсик", "Мурка"])
    assert "детектор назвал «диван»" in asked
    assert "заняты: «Барсик», «Мурка»." in asked
    assert "заняты" not in question("диван", [])


@pytest.mark.parametrize(
    "said",
    [
        json.dumps(TOLD, ensure_ascii=False),
        "Вот ответ:\n```json\n" + json.dumps(TOLD, ensure_ascii=False) + "\n```",
    ],
    ids=["только JSON", "с пояснением"],
)
def test_answer_is_read_from_the_model_text(said):
    assert read(said, "a1", 1797957123.52) == ANSWER


def test_model_that_saw_nothing_may_leave_the_fields_out():
    assert read('{"matches_class": "unsure"}', "a1", 1.0) == Answer("a1", 1.0, UNSURE)
    assert read('{"matches_class": "no", "features": null, "nickname": null}', "a1", 1.0) == Answer("a1", 1.0, NO)


@pytest.mark.parametrize(
    "said, why",
    [
        ("Не вижу дивана", "нет JSON"),
        ("} сначала конец {", "нет JSON"),
        ("{обрывок}", "property name"),
        ('{"matches_class": "да"}', "matches_class — 'да'"),
        ('{"nickname": "Рыжик"}', "matches_class — None"),
        ('{"matches_class": "yes", "features": "рыжий"}', "features — 'рыжий'"),
        ('{"matches_class": "yes", "features": [1]}', "features"),
        ('{"matches_class": "yes", "nickname": ["Рыжик"]}', "nickname"),
    ],
)
def test_answer_out_of_the_schema_is_refused(said, why):
    with pytest.raises(ValueError, match=why):
        read(said, "a1", 1.0)


def test_schema_asks_for_what_is_read():
    assert set(SCHEMA["required"]) == set(SCHEMA["properties"]) == set(TOLD)


def test_message_survives_its_own_parse():
    for answer in (ANSWER, Answer("a1", 1.0, trouble="модель не ответила")):
        assert parse(payload(answer)) == answer
    assert "Рыжик" in payload(ANSWER), "в topic echo видно, как назвали"
    assert TOPIC == "/map_layer/portraits"


def test_photo_rides_with_the_answer():
    """JPEG едет в том же сообщении; снимка нет — нет и поля."""
    shown = replace(ANSWER, photo=b"\xff\xd8\x00\xfe")
    assert parse(payload(shown)) == shown
    assert "photo" not in json.loads(payload(ANSWER))


@pytest.mark.parametrize(
    "text",
    [
        None,
        "не json",
        "[1]",
        "{}",
        json.dumps({**json.loads(payload(ANSWER)), "v": 2}),
        json.dumps({**json.loads(payload(ANSWER)), "лишнее": 1}),
        json.dumps({"v": 1, "features": []}),
        json.dumps({**json.loads(payload(ANSWER)), "features": None}),
        json.dumps({**json.loads(payload(ANSWER)), "photo": None}),
        json.dumps({**json.loads(payload(ANSWER)), "photo": "не base64"}),
    ],
    ids=[
        "пусто",
        "не JSON",
        "список",
        "без версии",
        "чужая версия",
        "лишнее поле",
        "нет полей",
        "приметы не списком",
        "снимок null",
        "снимок не base64",
    ],
)
def test_foreign_message_is_nobody(text):
    assert parse(text) is None


@pytest.mark.parametrize(
    "wrong, rule",
    [
        ({"min_side_px": 0.0}, "min_side_px"),
        ({"min_distance_m": 5.0}, "min_distance_m"),
        ({"face_slack_sec": -1.0}, "face_slack_sec"),
        ({"pause_sec": 0.0}, "pause_sec"),
        ({"rejections_to_drop": 4}, "rejections_to_drop"),
    ],
)
def test_wrong_thresholds_are_refused(wrong, rule):
    with pytest.raises(ValueError, match=rule):
        PortraitParams(**wrong)

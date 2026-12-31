"""Формат темы ``/perception/poses`` (#7602): издатель на Vision Pi, читатели на других платах."""

from __future__ import annotations

import json
import math

import pytest

from rob_box_perception.people_pose import JOINTS, Camera, Person, PoseFrame, parse, payload

BODY = tuple((100.0 + place, 50.0 + 10 * place, 0.9) for place in range(len(JOINTS)))
FRAME = PoseFrame(
    stamp=1798737226.52,
    width=1280,
    height=720,
    camera=Camera(919.0, 918.0, 640.5, 360.5, up=(0.0, -0.966, 0.259)),
    people=(Person(0.91, (90.0, 40.5, 130.0, 230.0), BODY), Person(0.4, (0.0, 0.0, 20.0, 60.0), BODY)),
)
MESSAGE = {
    "v": 1,
    "stamp": 1798737226.52,
    "width": 1280,
    "height": 720,
    "camera": {"fx": 919.0, "fy": 918.0, "cx": 640.5, "cy": 360.5, "up": [0.0, -0.966, 0.259]},
    "people": [
        {"score": 0.91, "box": [90.0, 40.5, 130.0, 230.0], "points": [list(point) for point in BODY]},
        {"score": 0.4, "box": [0.0, 0.0, 20.0, 60.0], "points": [list(point) for point in BODY]},
    ],
}


def without(name):
    return {field: value for field, value in MESSAGE.items() if field != name}


def test_message_is_what_the_boards_agreed_on():
    """Поля поменялись — меняется и версия: платы обновляются не в одну секунду."""
    assert json.loads(payload(FRAME)) == MESSAGE


@pytest.mark.parametrize(
    "frame", [FRAME, PoseFrame(1.0, 1280, 720)], ids=["двое в кадре", "никого, камера не представилась"]
)
def test_frame_survives_the_topic(frame):
    assert parse(payload(frame)) == frame


def test_joint_is_found_by_name():
    person = FRAME.people[0]
    assert person.joint("nose") == BODY[0]
    assert person.joint("right_ankle") == BODY[16]


def test_numbers_are_short():
    frame = PoseFrame(1.0, 1280, 720, people=(Person(0.123456, (0.0, 1.00049, 2.0, 3.0), BODY),))
    person = json.loads(payload(frame))["people"][0]
    assert person["score"] == 0.123 and person["box"][1] == 1.0


def test_not_a_number_is_refused():
    with pytest.raises(ValueError):
        payload(PoseFrame(1.0, 1280, 720, people=(Person(0.9, (math.nan, 0.0, 1.0, 1.0), BODY),)))


@pytest.mark.parametrize(
    "text",
    [
        None,
        "не JSON",
        "[]",
        "{}",
        json.dumps({**MESSAGE, "v": 2}),
        json.dumps({**MESSAGE, "lens": "wide"}),
        json.dumps(without("stamp")),
        json.dumps(without("camera")),
        json.dumps({**MESSAGE, "people": [{**MESSAGE["people"][0], "points": MESSAGE["people"][0]["points"][:16]}]}),
        json.dumps({**MESSAGE, "people": [{**MESSAGE["people"][0], "box": [1.0, 2.0, 3.0]}]}),
    ],
    ids=[
        "пусто",
        "не JSON",
        "не запись",
        "без версии",
        "чужая версия",
        "лишнее поле",
        "нет времени",
        "о камере ни слова",
        "точек шестнадцать",
        "у рамки три стороны",
    ],
)
def test_foreign_message_is_not_a_frame(text):
    assert parse(text) is None

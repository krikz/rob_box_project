"""Формат темы ``/perception/frames``: издатель на Vision Pi, читатель на Main Pi (ADR-0169 §2.1, #4369)."""

from __future__ import annotations

import json
import math

import pytest

from rob_box_perception.camera_frame import CameraFrame, Detection, Place, detection, parse, payload

FRAME = CameraFrame(
    stamp=1797957123.52,
    image_width=1280,
    camera=(1.2, -0.4, 0.31),
    camera_status="ok",
    detections=(Detection("chair", 640.0, 210.0, Place(2.9, 0.1, 1.8, 1.78)), Detection("person", 100.0, 80.0)),
)
MESSAGE = {
    "v": 1,
    "stamp": 1797957123.52,
    "image_width": 1280,
    "camera": [1.2, -0.4, 0.31],
    "camera_status": "ok",
    "detections": [
        {
            "class_name": "chair",
            "center_px": 640.0,
            "width_px": 210.0,
            "place": {"x": 2.9, "y": 0.1, "distance_m": 1.8, "depth_m": 1.78},
        },
        {"class_name": "person", "center_px": 100.0, "width_px": 80.0, "place": None},
    ],
}


OBSERVATION = {
    "class_name": "chair",
    "bbox_cx_px": 640.0,
    "bbox_w_px": 210.0,
    "position": (0.1, 0.2, 1.78),
    "distance_m": 1.8,
    "position_map": (2.9, 0.1, 0.4),
}


def test_detection_comes_from_the_observation():
    """Место — точка в ``map``, дальность — до предмета, глубина — вдоль оси камеры."""
    assert detection(OBSERVATION) == FRAME.detections[0]


def test_unknown_place_is_said_to_be_unknown():
    nowhere = (math.nan, math.nan, math.nan)
    assert detection({**OBSERVATION, "position_map": nowhere}) == Detection("chair", 640.0, 210.0, place=None)


def test_message_is_what_both_boards_agreed_on():
    """Поля поменялись — меняется и версия: платы обновляются не в одну секунду."""
    assert json.loads(payload(FRAME)) == MESSAGE


@pytest.mark.parametrize(
    "frame",
    [FRAME, CameraFrame(1.0, 1280, None, "transform_stale")],
    ids=["с рамками", "пустой, место камеры неизвестно"],
)
def test_frame_survives_the_topic(frame):
    assert parse(payload(frame)) == frame


def test_numbers_are_short():
    frame = CameraFrame(1.0, 1280, (1.23456, 0.0004, 0.0), "ok")
    assert json.loads(payload(frame))["camera"] == [1.235, 0.0, 0.0]


def test_not_a_number_is_refused():
    with pytest.raises(ValueError):
        payload(CameraFrame(1.0, 1280, (math.nan, 0.0, 0.0), "ok"))


@pytest.mark.parametrize(
    "text",
    [
        None,
        "не JSON",
        "[]",
        "{}",
        json.dumps({**MESSAGE, "v": 2}),
        json.dumps({**MESSAGE, "lens": "wide"}),
        json.dumps({name: value for name, value in MESSAGE.items() if name != "stamp"}),
    ],
    ids=["пусто", "не JSON", "не запись", "без версии", "чужая версия", "лишнее поле", "нет поля"],
)
def test_foreign_message_is_not_a_frame(text):
    assert parse(text) is None

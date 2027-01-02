"""Ночное зрение (#7610): что узлы зрения делают иначе, когда темно, - и что ничего не меняют при свете.

Сколько это даёт на настоящих снимках - ``docs/research/2027-01-01-night-sight.md``; здесь - сами правила.
"""

from __future__ import annotations

import types

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("cv2")

from rob_box_perception import night_sight  # noqa: E402
from rob_box_perception.face_recognition import FaceRecognizer  # noqa: E402
from rob_box_perception.vision_face_loader import RetinaFaceLoader, make_face_loader  # noqa: E402

DAY, EVENING, NIGHT = 0.4, 0.15, 0.03


def _frame(light, high=90, wide=160):
    """Кадр со средней яркостью ``light``: от чёрного слева до вдвое более светлого справа."""
    row = np.linspace(0.0, 2.0 * 255.0 * light, wide).clip(0, 255)
    return np.repeat(np.repeat(row[None, :, None], high, axis=0), 3, axis=2).astype(np.uint8)


@pytest.mark.parametrize("word, on", [("true", True), (" True ", True), ("false", False), ("", False), ("1", False)])
def test_the_switch_is_off_until_it_is_told(word, on):
    assert night_sight.enabled({night_sight.SWITCH: word}) is on
    assert not night_sight.enabled({})


# ---------------------------------------------------------------- лица: осветлённый кадр


def test_a_dark_frame_gets_brighter_and_a_day_one_is_left_alone():
    day = _frame(DAY)
    assert night_sight.lifted(day) is day
    for light in (EVENING, NIGHT):
        frame = _frame(light)
        before = frame.copy()
        lifted = night_sight.lifted(frame)
        assert night_sight.brightness(lifted) == pytest.approx(night_sight.TARGET, abs=0.06)
        assert (frame == before).all(), "кадр узла остался прежним: по нему строится вектор лица"
        assert (np.diff(lifted[0, :, 0].astype(int)) >= 0).all(), "что было светлее, светлее и осталось"


def test_black_stays_black_and_the_rest_is_lifted_only_so_far():
    frame = _frame(0.002)
    lifted = night_sight.lifted(frame)
    assert lifted.min() == 0
    assert lifted.max() == round(255.0 * (frame.max() / 255.0) ** night_sight.STRONGEST)


@pytest.mark.parametrize("lift", [True, False])
def test_the_face_detector_looks_at_the_lifted_frame_only_when_told(lift):
    loader = make_face_loader(True, "/models/retinaface.hef", 1.0, lift=lift)
    assert isinstance(loader, RetinaFaceLoader)
    night = _frame(NIGHT, 720, 1280)
    tensor, _ = loader._preprocess(night)
    picture = tensor[0, 8:728]
    assert (picture == (night_sight.lifted(night) if lift else night)).all()
    assert (tensor[0, :8] == 114).all(), "поля вокруг кадра прежние"


# ---------------------------------------------------------------- лица: чёрное место кадра


def _told(confidence, sure):
    """Скажет ли узел о лице на чёрном месте кадра, и сколько лиц убрал."""
    embedder = types.SimpleNamespace(embed=lambda crops: [None] * len(crops))
    recognizer = FaceRecognizer(embedder=embedder, store=None, sure_face=sure)
    face = {"bbox_cx": 0.5, "bbox_cy": 0.5, "bbox_w": 0.3, "bbox_h": 0.4, "confidence": confidence, "landmarks": None}
    told = recognizer.process([face], np.full((480, 640, 3), 3, np.uint8), now=0.0)
    return bool(told), recognizer.stats()["crop_rejected_by_reason"]


def test_a_sure_face_in_the_black_is_a_face_but_it_has_no_name():
    told, rejected = _told(night_sight.SURE_FACE, sure=night_sight.SURE_FACE)
    assert told and rejected["unlit"] == 0
    assert rejected["dark"] == 1, "вектор по чёрному лицу не строится"


def test_an_unsure_face_in_the_black_is_not_a_face():
    """#3780: в силуэте предмета ночью детектор видел лицо с уверенностью 0,60-0,77 - и робот просыпался."""
    told, rejected = _told(0.77, sure=night_sight.SURE_FACE)
    assert not told and rejected["unlit"] == 1


def test_without_night_sight_no_face_in_the_black_is_a_face():
    told, rejected = _told(0.99, sure=None)
    assert not told and rejected["unlit"] == 1


# ---------------------------------------------------------------- люди и вещи


def _found(**confidence):
    return [{"class_name": name, "confidence": score} for name, score in confidence.items()]


def _believed(light, least=0.5, **confidence):
    return [event["class_name"] for event in night_sight.believed(_found(**confidence), least, light)]


def test_in_the_dark_a_person_is_believed_sooner_and_a_thing_is_not():
    assert _believed(NIGHT, person=0.35, cup=0.49) == ["person"]
    assert _believed(NIGHT, person=0.34, cup=0.5) == ["cup"]


def test_in_the_light_everybody_is_believed_as_before():
    assert _believed(DAY, person=0.49, cup=0.5) == ["cup"]
    assert _believed(night_sight.DARK, person=0.49) == [], "ровно на границе - ещё светло"


def test_a_lower_threshold_of_the_node_stays_lower():
    assert _believed(NIGHT, least=0.2, person=0.2, cup=0.2) == ["person", "cup"]

"""Новая запись лица заводится, только когда детектор в лице уверен (#5842).

Галерея настоящего робота, 15.12.2026 (329 снимков встреч): на 68 снимках второй детектор лица не нашёл. Среди них
записи целиком не по лицу - брюки (``309a3943``: 10 встреч за день, «лицо» 406-505 px), плечо в куртке
(``ecc2ead3``), чёрный силуэт головы против окна (``db6b4334``: 97 встреч). Ворота рождения записи смотрели только
на пять точек лица, а детектор рисует правдоподобные точки и на брюках: первая из этих записей заведена уже при
воротах фронтальности. Средняя уверенность детектора по треку (``FaceEncounter.mean_confidence``) у фантомов -
0,66-0,83 / 0,72-0,80 / 0,64-0,82; у 261 снимка с лицом - 5-й процентиль 0,827, 25-й 0,972, медиана 0,997.

Порог ``MIN_BIRTH_CONFIDENCE = 0.85`` касается только рождения записи: знакомых узнают при любой уверенности.
"""

from __future__ import annotations

import importlib
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Optional

import numpy as np
import pytest

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

ff = importlib.import_module('rob_box_perception.face_frontality')
face_recognition_mod = importlib.import_module('rob_box_perception.face_recognition')
face_tracker_mod = importlib.import_module('rob_box_perception.face_tracker')
face_store_mod = importlib.import_module('rob_box_perception.face_store')
FaceRecognizer = face_recognition_mod.FaceRecognizer
FaceTracker = face_tracker_mod.FaceTracker

W, H = 640, 480
#: Шаблон ArcFace 112x112 - эталонный анфас.
TEMPLATE = ((38.2946, 51.6963), (73.5318, 51.5014), (56.0252, 71.7366), (41.5493, 92.3655), (70.7299, 92.2041))


def _points(nose_dx: float = 0.0) -> List[float]:
    out: List[float] = []
    for index, (x, y) in enumerate(TEMPLATE):
        out += [(200.0 + 1.5 * (x + (nose_dx if index == 2 else 0.0))) / W, (150.0 + 1.5 * y) / H]
    return out


@dataclass
class _Frame:
    embedding: Optional[Any]
    landmarks: Optional[List[float]]
    frame_w: int = W
    frame_h: int = H


@dataclass
class _Encounter:
    embedding: Optional[Any]
    best: List[_Frame]
    mean_confidence: float
    track_id: int = 7
    max_face_px: float = 436.0


FRONTAL = [_Frame([1.0], _points()), _Frame([1.0], _points())]
PROFILE = [_Frame([1.0], _points(nose_dx=30.0))]


def _stranger(_embedding: Any) -> None:
    return None


# ============================================================================
# 1. Решение о рождении записи
# ============================================================================

def test_threshold_is_the_one_measured_on_the_robot():
    assert ff.MIN_BIRTH_CONFIDENCE == 0.85


@pytest.mark.parametrize('confidence', [0.83, 0.80, 0.82, 0.66],
                         ids=['брюки, лучший трек', 'куртка', 'силуэт против окна', 'брюки, худший трек'])
def test_frontal_points_with_an_unsure_detector_do_not_start_a_record(confidence):
    """Точки складываются в анфас, а детектор в лице не уверен: так выглядели брюки."""
    decision = ff.new_record_decision(FRONTAL, confidence)
    assert not decision.allowed
    assert (decision.frontal_frames, decision.considered_frames) == (2, 2), 'точки лица были в порядке - дело не в них'
    assert decision.reason == f'детектор не уверен, что это лицо: средняя уверенность {confidence:.2f} < 0.85'


@pytest.mark.parametrize('confidence', [0.85, 0.972, 0.997], ids=['ровно порог', '25-й процентиль лиц', 'медиана лиц'])
def test_frontal_points_with_a_sure_detector_start_a_record(confidence):
    decision = ff.new_record_decision(FRONTAL, confidence)
    assert decision.allowed and decision.reason == 'фронтальная встреча'


def test_unknown_confidence_leaves_the_decision_to_the_points():
    """Уверенности нет (старый вызов, встреча без поля): как было до правки."""
    assert ff.new_record_decision(FRONTAL).allowed
    assert ff.new_record_decision(FRONTAL, None).allowed
    assert not ff.new_record_decision(PROFILE, None).allowed


def test_points_are_named_first_when_both_gates_fail():
    """Профиль с неуверенным детектором: причина - точки, как раньше; уверенность в строку не лезет."""
    decision = ff.new_record_decision(PROFILE, 0.66)
    assert not decision.allowed and 'фронтального кадра' in decision.reason and 'уверен' not in decision.reason


def test_a_sure_detector_does_not_rescue_a_profile():
    assert not ff.new_record_decision(PROFILE, 0.999).allowed


# ============================================================================
# 2. Ворота Встречи: незнакомца не заводим, знакомого узнаём
# ============================================================================

def test_gate_does_not_record_an_unsure_stranger_and_says_why():
    gate = ff.encounter_gate(_Encounter([1.0], FRONTAL, mean_confidence=0.72), _stranger, 32.0)
    assert not gate.record and gate.suppressed_birth == 1 and gate.level == 'info'
    assert gate.reason == (
        'Встреча track=7: незнакомец, новая запись не заведена — детектор не уверен, что это лицо: '
        'средняя уверенность 0.72 < 0.85 (фронтальных 2/2, face=436px).'
    )


def test_gate_records_a_sure_stranger():
    gate = ff.encounter_gate(_Encounter([1.0], FRONTAL, mean_confidence=0.95), _stranger, 32.0)
    assert gate.record and gate.suppressed_birth == 0


def test_gate_still_recognizes_a_known_person_the_detector_was_unsure_of():
    """Отсекается только рождение записи: знакомый, сидящий спиной к окну, остаётся знакомым."""
    seen: List[Any] = []

    def known(embedding: Any) -> object:
        seen.append(embedding)
        return object()

    gate = ff.encounter_gate(_Encounter([1.0], FRONTAL, mean_confidence=0.66), known, 32.0)
    assert gate.record and gate.suppressed_birth == 0 and seen == [[1.0]]


def test_gate_reads_the_confidence_of_the_encounter_it_was_given():
    """Мутация: уверенность берётся у самой Встречи, а не считается всегда высокой или всегда низкой."""
    unsure = ff.encounter_gate(_Encounter([1.0], FRONTAL, mean_confidence=0.84), _stranger, 32.0)
    sure = ff.encounter_gate(_Encounter([1.0], FRONTAL, mean_confidence=0.86), _stranger, 32.0)
    assert (unsure.record, sure.record) == (False, True)


# ============================================================================
# 3. FaceRecognizer с настоящими трекером и хранилищем
# ============================================================================

class _Embedder:
    def embed(self, crops: List[Any]) -> List[Any]:
        return [np.array([1.0, 0.0, 0.0], dtype=np.float32) for _ in crops]


class _Log:
    def __init__(self) -> None:
        self.lines: List[Any] = []

    def __call__(self, level: str, message: str) -> None:
        self.lines.append((level, message))


def _frame() -> np.ndarray:
    return np.random.RandomState(20260922).randint(0, 255, size=(200, 200, 3)).astype(np.uint8)


def _frontal_in_bbox() -> List[float]:
    out: List[float] = []
    for x, y in TEMPLATE:
        out += [0.25 + 0.5 * x / 112.0, 0.25 + 0.5 * y / 112.0]
    return out


def _meet(recognizer: Any, confidences: List[float]) -> None:
    """Три кадра одного «лица» с анфасными точками; уверенность детектора - по кадрам."""
    for now, confidence in zip((0.0, 0.5, 1.0), confidences):
        detection = {'bbox_cx': 0.5, 'bbox_cy': 0.5, 'bbox_w': 0.5, 'bbox_h': 0.5, 'confidence': confidence,
                     'source_camera': 'main_camera', 'landmarks': _frontal_in_bbox()}
        recognizer.process([detection], _frame(), now=now)


def _recognizer(tmp_path: Path):
    store = face_store_mod.FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
    log = _Log()
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    return FaceRecognizer(embedder=_Embedder(), store=store, tracker=tracker, log_fn=log), store, log


def test_track_the_detector_was_unsure_of_leaves_no_record(tmp_path):
    """Брюки 11.12: уверенность кадров 0,66-0,83, точки «анфас». Записи нет, отказ в журнале и в счётчике."""
    recognizer, store, log = _recognizer(tmp_path)
    _meet(recognizer, [0.66, 0.75, 0.83])
    assert store.people() == []
    stats = recognizer.stats()
    assert (stats['new_record_suppressed_total'], stats['new_people_total']) == (1, 0)
    refusals = [message for level, message in log.lines if 'новая запись не заведена' in message]
    assert len(refusals) == 1 and 'средняя уверенность 0.75 < 0.85' in refusals[0]


def test_track_the_detector_was_sure_of_starts_a_record(tmp_path):
    recognizer, store, _log = _recognizer(tmp_path)
    _meet(recognizer, [0.97, 0.99, 0.98])
    assert len(store.people()) == 1 and recognizer.stats()['new_people_total'] == 1


def test_the_mean_of_the_track_decides_not_its_best_frame(tmp_path):
    """Один уверенный кадр трек брюк не спасает: решает средняя по треку - её же и мерили на галерее робота."""
    recognizer, store, _log = _recognizer(tmp_path)
    _meet(recognizer, [0.70, 0.70, 0.99])
    assert store.people() == [] and recognizer.stats()['new_record_suppressed_total'] == 1


def test_known_person_is_recognized_on_a_track_the_detector_was_unsure_of(tmp_path):
    recognizer, store, _log = _recognizer(tmp_path)
    known = store.record_encounter(np.array([1.0, 0.0, 0.0], dtype=np.float32))
    _meet(recognizer, [0.66, 0.70, 0.72])
    assert [person['person_id'] for person in store.people()] == [known.person_id]
    stats = recognizer.stats()
    assert (stats['recognized_total'], stats['new_record_suppressed_total']) == (1, 0)

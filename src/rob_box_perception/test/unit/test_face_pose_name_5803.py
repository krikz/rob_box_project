"""Знакомого по лицу не анфас называют только при сходстве от ``MIN_NONFRONTAL_SIMILARITY`` (#5803).

13.12.2026 15:47Z робот назвал «Михаилом» подростка, отвернувшегося в профиль: лицо 62 px, поза по точкам YuNet -
``yaw_ratio`` около +3,7, сходство с галереей «Михаила» 0,639 при пороге имени 0,6. Разбор 15.12 по снимкам встреч:
галерея «Михаила» - один человек, часть векторов снята в профиль 07.11; профиль чужого человека совпал с ними.
Профильные эмбеддинги разных людей похожи сильнее фронтальных, а поза для знакомого не проверялась вовсе
(«Известного человека пропускаем при любой позе»): её считали только для рождения новой записи.

Здесь закреплено:

* ворота Встречи: знакомый по нефронтальной Встрече пишется (имя, встреча, дозапись) только при сходстве от 0,75;
  ниже - строка в лог, записи нет; анфас и неуверенный детектор при анфасных точках - как раньше;
* имя в кадре (``display_name`` на каждом кадре): та же граница по точкам этого кадра;
* целиком через ``FaceRecognizer``: профиль знакомого на 0,64 не даёт ни имени в кадре, ни встречи.
"""

from __future__ import annotations

import importlib
import inspect
import sys
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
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

W, H = 640, 480
#: Шаблон ArcFace 112x112 - эталонный анфас.
TEMPLATE = ((38.2946, 51.6963), (73.5318, 51.5014), (56.0252, 71.7366), (41.5493, 92.3655), (70.7299, 92.2041))
#: Сходство ложного «Михаила» 13.12 и порог имени хранилища.
FALSE_MIKHAIL = 0.639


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
    mean_confidence: float = 0.98
    track_id: int = 27
    max_face_px: float = 62.0


FRONTAL = [_Frame([1.0], _points()), _Frame([1.0], _points())]
PROFILE = [_Frame([1.0], _points(nose_dx=30.0)), _Frame([1.0], _points(nose_dx=40.0))]


def _known(similarity: float, name: Optional[str] = 'Михаил'):
    def identify(_embedding: Any) -> Any:
        return SimpleNamespace(person_id='c9e72ad7-9580-4aba-8144-0c454aec5053', name=name, similarity=similarity)

    return identify


# ============================================================================
# 1. Граница и кадр
# ============================================================================

def test_threshold_is_the_enroll_threshold_of_the_store():
    """Одно число с порогом дозаписи галереи: что не дописали бы в галерею, тем и не называем."""
    enroll = inspect.signature(face_store_mod.FaceStore).parameters['enroll_threshold'].default
    assert ff.MIN_NONFRONTAL_SIMILARITY == enroll == 0.75


def test_frontal_frame_keeps_the_store_threshold():
    match = _known(FALSE_MIKHAIL)(None)
    assert ff.named_despite_pose(match, frontal=True)
    assert ff.frame_identity(match, _points(), W, H) is match


@pytest.mark.parametrize('similarity, named', [(FALSE_MIKHAIL, False), (0.749, False), (0.75, True), (0.9, True)])
def test_profile_frame_is_named_only_from_the_nonfrontal_threshold(similarity, named):
    match = _known(similarity)(None)
    assert ff.named_despite_pose(match, frontal=False) is named
    assert (ff.frame_identity(match, _points(nose_dx=30.0), W, H) is match) is named


def test_frame_without_points_counts_as_not_frontal():
    """Точек нет - анфас не подтвердить: как профиль."""
    assert ff.frame_identity(_known(FALSE_MIKHAIL)(None), None, W, H) is None
    assert ff.frame_identity(None, _points(), W, H) is None


def test_birth_decision_knows_whether_the_points_were_frontal():
    assert ff.new_record_decision(FRONTAL, 0.66).frontal, 'отказ по уверенности детектора - точки анфас'
    assert not ff.new_record_decision(PROFILE, 0.99).frontal
    assert not ff.new_record_decision([_Frame(None, _points())]).frontal, 'кадров с эмбеддингом нет'


# ============================================================================
# 2. Ворота Встречи
# ============================================================================

def test_false_mikhail_of_13_12_is_not_recorded_and_the_log_says_why():
    gate = ff.encounter_gate(_Encounter([1.0], PROFILE), _known(FALSE_MIKHAIL), 32.0)
    assert not gate.record and gate.suppressed_birth == 0 and gate.level == 'info'
    assert gate.reason == (
        'Встреча track=27: похоже на «Михаил» (0.64), но лицо не анфас (фронтальных 0/2) - ниже 0.75 не называю '
        'и в галерею не дописываю (face=62px).'
    )


def test_unnamed_record_is_named_by_its_id_in_the_log():
    gate = ff.encounter_gate(_Encounter([1.0], PROFILE), _known(FALSE_MIKHAIL, name=None), 32.0)
    assert not gate.record and '«c9e72ad7»' in gate.reason


def test_known_person_in_profile_with_a_strong_match_is_recorded():
    assert ff.encounter_gate(_Encounter([1.0], PROFILE), _known(0.81), 32.0).record


def test_known_person_with_frontal_points_and_an_unsure_detector_is_recorded_as_before():
    """#5842 не меняется: неуверенный детектор отсекает только рождение записи, знакомого узнаём на 0,64."""
    gate = ff.encounter_gate(_Encounter([1.0], FRONTAL, mean_confidence=0.70), _known(FALSE_MIKHAIL), 32.0)
    assert gate.record


def test_frontal_sure_encounter_goes_to_the_store_without_asking_identify():
    """Анфас и уверенный детектор - хранилище решает само (узнать или завести), ворота сходство не смотрят."""
    asked: List[Any] = []
    gate = ff.encounter_gate(_Encounter([1.0], FRONTAL), lambda emb: asked.append(emb), 32.0)
    assert gate.record and asked == []


def test_profile_stranger_is_still_not_born():
    gate = ff.encounter_gate(_Encounter([1.0], PROFILE), lambda _emb: None, 32.0)
    assert not gate.record and gate.suppressed_birth == 1 and 'не заведена' in gate.reason


# ============================================================================
# 3. FaceRecognizer с настоящими трекером и хранилищем
# ============================================================================

class _Embedder:
    """Эмбеддер кадра: всегда один и тот же вектор - его сходство с галереей задаёт тест."""

    def __init__(self, vector: np.ndarray) -> None:
        self._vector = vector

    def embed(self, crops: List[Any]) -> List[Any]:
        return [self._vector.copy() for _ in crops]


def _unit(similarity: float) -> np.ndarray:
    """Вектор со сходством ``similarity`` с осью X."""
    return np.array([similarity, float(np.sqrt(1.0 - similarity * similarity)), 0.0], dtype=np.float32)


def _frame() -> np.ndarray:
    return np.random.RandomState(20261213).randint(0, 255, size=(200, 200, 3)).astype(np.uint8)


def _in_bbox(nose_dx: float = 0.0) -> List[float]:
    out: List[float] = []
    for index, (x, y) in enumerate(TEMPLATE):
        x = x + (nose_dx if index == 2 else 0.0)
        out += [0.25 + 0.5 * x / 112.0, 0.25 + 0.5 * y / 112.0]
    return out


def _recognizer(tmp_path: Path, similarity: float):
    store = face_store_mod.FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
    known = store.record_encounter(np.array([1.0, 0.0, 0.0], dtype=np.float32))
    store.attach_name(known.person_id, 'Михаил')
    lines: List[Any] = []
    tracker = face_tracker_mod.FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    recognizer = face_recognition_mod.FaceRecognizer(
        embedder=_Embedder(_unit(similarity)), store=store, tracker=tracker,
        log_fn=lambda level, message: lines.append((level, message)),
    )
    return recognizer, store, known, lines


def _meet(recognizer: Any, nose_dx: float) -> List[dict]:
    seen: List[dict] = []
    for now in (0.0, 0.5, 1.0):
        detection = {'bbox_cx': 0.5, 'bbox_cy': 0.5, 'bbox_w': 0.5, 'bbox_h': 0.5, 'confidence': 0.98,
                     'source_camera': 'main_camera', 'landmarks': _in_bbox(nose_dx)}
        seen.extend(recognizer.process([detection], _frame(), now=now))
    return seen


def test_profile_of_a_stranger_at_0_64_gets_no_name_and_no_encounter(tmp_path):
    recognizer, store, known, lines = _recognizer(tmp_path, FALSE_MIKHAIL)
    frames = _meet(recognizer, nose_dx=30.0)
    assert all(not frame.get('display_name') for frame in frames), 'имени в кадре нет'
    record = next(person for person in store.people() if person['person_id'] == known.person_id)
    assert record['encounter_count'] == 1, 'встреча не прибавилась'
    assert recognizer.stats()['recognized_total'] == 0
    assert any('не называю' in message for _level, message in lines)


def test_frontal_face_at_0_64_is_named_as_before(tmp_path):
    recognizer, store, known, _lines = _recognizer(tmp_path, FALSE_MIKHAIL)
    frames = _meet(recognizer, nose_dx=0.0)
    assert any(frame.get('display_name') == 'Михаил' for frame in frames)
    record = next(person for person in store.people() if person['person_id'] == known.person_id)
    assert record['encounter_count'] == 2 and recognizer.stats()['recognized_total'] == 1


def test_profile_at_0_80_is_named(tmp_path):
    recognizer, _store, _known_match, _lines = _recognizer(tmp_path, 0.80)
    frames = _meet(recognizer, nose_dx=30.0)
    assert any(frame.get('display_name') == 'Михаил' for frame in frames)
    assert recognizer.stats()['recognized_total'] == 1

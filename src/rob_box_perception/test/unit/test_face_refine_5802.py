"""Эталон лица - по лучшему кадру трека, а не по кадру порога Встречи (issue #5802).

Замер на стенде этажа 14.12.2026 (настоящие RetinaFace и ArcFace на Hailo, робот подъезжает к людям): Встреча
срабатывает, когда лицо впервые стало не мельче 48 px, - у всех десяти новых людей в строке «Встреча» 48-54 px,
хотя на остановке те же лица 54-61 px, а ближе - 70-87 px. Этот вектор у человека единственный до следующей
встречи. Повторная встреча на подъезде (48 px) дала сходство с записью 0,639 при пороге 0,6; кадр 87 px - 0,925.

Три слоя, без ROS, Hailo и камеры:
  1. ``face_store.refine_gallery`` на настоящем ``FaceStore``: кто, по каким правилам и на чьё место;
  2. ``face_refine.TrackRefiner`` на подставном трекере: когда нести кадр и что помнить о треке;
  3. ``FaceRecognizer`` целиком (настоящие трекер и хранилище, эмбеддер по сценарию): трек 50 -> 90 px оставляет в
     галерее вектор кадра 90 px, и следующая встреча на подъезде узнаёт человека по нему;
  4. снимок встречи: вместе с вектором меняется кадр, который лежит на диске и который видит человек в карточке.
"""

from __future__ import annotations

import importlib
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Dict, List

import numpy as np
import pytest

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

face_recognition_mod = importlib.import_module('rob_box_perception.face_recognition')
face_refine_mod = importlib.import_module('rob_box_perception.face_refine')
face_store_mod = importlib.import_module('rob_box_perception.face_store')
face_tracker_mod = importlib.import_module('rob_box_perception.face_tracker')

FaceRecognizer = face_recognition_mod.FaceRecognizer
FaceStore = face_store_mod.FaceStore
FaceTracker = face_tracker_mod.FaceTracker
TrackRefiner = face_refine_mod.TrackRefiner
refine_gallery = face_store_mod.refine_gallery
refine_snapshot = face_store_mod.refine_snapshot

REPLACED = face_store_mod.REFINE_REPLACED
ENROLLED = face_store_mod.REFINE_ENROLLED
NOT_THIS_PERSON = face_store_mod.REFINE_NOT_THIS_PERSON
NOT_ENROLLED = face_store_mod.REFINE_NOT_ENROLLED
NO_GALLERY = face_store_mod.REFINE_NO_GALLERY


# ============================================================================
# Векторы с известными косинусами
# ============================================================================

def _unit(*components: float) -> np.ndarray:
    vec = np.array(components, dtype=np.float32)
    return vec / np.linalg.norm(vec)


def _toward(cosine: float, turn_deg: float = 0.0) -> np.ndarray:
    """Вектор с косинусом ``cosine`` к :data:`CLOSE`; ``turn_deg`` поворачивает остаток вокруг него."""
    rest = math.sqrt(1.0 - cosine * cosine)
    turn = math.radians(turn_deg)
    return _unit(cosine, rest * math.cos(turn), rest * math.sin(turn), 0.0)


def _cos(a: Any, b: Any) -> float:
    return float(np.dot(_unit(*a), _unit(*b)))


#: Кадр вблизи (90 px) - чистый вектор человека.
CLOSE = _unit(1.0, 0.0, 0.0, 0.0)
#: Кадр порога Встречи (50 px) и такой же кадр следующего подъезда: к чистому вектору оба близки (0,85), друг к
#: другу - едва выше порога узнавания (0,64), как 0,639 на стенде.
FAR = _toward(0.85)
FAR_AGAIN = _toward(0.85, turn_deg=107.3)
#: Другой человек.
OTHER = _unit(0.0, 0.0, 0.0, 1.0)


def test_the_vectors_of_the_scenario_have_the_cosines_of_the_stand():
    assert _cos(FAR, CLOSE) == pytest.approx(0.85, abs=1e-3)
    assert _cos(FAR_AGAIN, CLOSE) == pytest.approx(0.85, abs=1e-3)
    assert _cos(FAR_AGAIN, FAR) == pytest.approx(0.64, abs=5e-3)
    assert _cos(OTHER, CLOSE) == 0.0 and _cos(OTHER, FAR) == 0.0


# ============================================================================
# 1. Хранилище: refine_gallery
# ============================================================================

def _store(tmp_path, **kwargs) -> Any:
    return FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP, **kwargs)


def _gallery(store, person_id) -> List[np.ndarray]:
    return store.gallery(person_id)


def test_seed_of_a_new_record_is_replaced_by_the_better_vector(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(FAR).person_id

    verdict, similarity = refine_gallery(store, person, CLOSE, replaces=FAR)

    assert verdict == REPLACED
    assert similarity == pytest.approx(0.85, abs=1e-3), 'сходство - с галереей ДО замены'
    gallery = _gallery(store, person)
    assert len(gallery) == 1 and np.allclose(gallery[0], CLOSE)


def test_replacement_survives_a_restart(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(FAR).person_id
    refine_gallery(store, person, CLOSE, replaces=FAR)

    reloaded = _store(tmp_path)

    gallery = _gallery(reloaded, person)
    assert len(gallery) == 1 and np.allclose(gallery[0], CLOSE)


def test_refinement_is_not_an_encounter(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=b'jpeg').person_id
    before = {p['person_id']: p for p in store.people()}[person]

    refine_gallery(store, person, CLOSE, replaces=FAR)

    after = {p['person_id']: p for p in store.people()}[person]
    assert after['encounter_count'] == before['encounter_count'] == 1
    assert after['last_encounter_ts'] == before['last_encounter_ts']
    assert after['embeddings'] == 1
    assert store.stats()['enroll_rejected_total'] == 0
    assert store.record_encounter(CLOSE).encounter_count == 2, 'следующая Встреча - вторая, а не третья'


def test_vector_of_another_face_is_refused_and_the_gallery_is_untouched(tmp_path):
    """Трек перескочил на соседнее лицо: его кадр крупнее, но это не тот человек."""
    store = _store(tmp_path)
    person = store.record_encounter(FAR).person_id

    verdict, similarity = refine_gallery(store, person, OTHER, replaces=FAR)

    assert (verdict, similarity) == (NOT_THIS_PERSON, 0.0)
    gallery = _gallery(store, person)
    assert len(gallery) == 1 and np.allclose(gallery[0], FAR)


def test_vector_below_the_identify_threshold_is_refused(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(CLOSE).person_id

    verdict, similarity = refine_gallery(store, person, _toward(0.55), replaces=CLOSE)

    assert verdict == NOT_THIS_PERSON and similarity == pytest.approx(0.55, abs=1e-3)
    assert np.allclose(_gallery(store, person)[0], CLOSE)


def test_vector_that_another_record_wins_is_refused(tmp_path):
    """Кадр похож и на эту запись (0,65 - порог узнавания пройден), но на соседнюю - больше: победитель не тот."""
    store = _store(tmp_path)
    mine = store.record_encounter(CLOSE).person_id
    neighbour_seed = _toward(0.20)
    neighbour = store.record_encounter(neighbour_seed).person_id
    assert neighbour != mine
    between = _toward(0.65)
    assert _cos(between, neighbour_seed) > 0.65

    verdict, similarity = refine_gallery(store, mine, between, replaces=CLOSE)

    assert verdict == NOT_THIS_PERSON and similarity == pytest.approx(0.65, abs=1e-3)
    assert np.allclose(_gallery(store, mine)[0], CLOSE)
    assert np.allclose(_gallery(store, neighbour)[0], neighbour_seed)


def _record_with_a_false_accept(tmp_path) -> Any:
    """Запись человека с двумя его векторами и третьим - чужим: Встреча когда-то узнала соседа ошибочно, и вектор
    его кадра порога лёг в галерею по прогреву. (Собрано хранилищем с низким порогом: при 0,6 такого не завести.)"""
    lenient = _store(tmp_path, identify_threshold=-1.0)
    person = lenient.record_encounter(CLOSE).person_id
    for vector in (_toward(0.97, 90.0), STRANGER_FAR):
        assert lenient.record_encounter(vector).person_id == person
    return _store(tmp_path), person


#: Сосед: кадр порога и чистый кадр вблизи. Между собой похожи (0,85), на хозяина записи - нет.
STRANGER_CLOSE = _unit(0.0, 0.0, 0.0, 1.0)
STRANGER_FAR = _unit(0.2, 0.0, 0.0, 0.85)


def test_clean_frame_of_a_falsely_accepted_neighbour_does_not_strengthen_the_mistake(tmp_path):
    """Чистый кадр сходится только с вектором, который положил этот же трек, а с тем, что запись знала до него, -
    нет: Встреча ошиблась. Вектор получше ошибку не закрепляет, галерея остаётся как была."""
    store, person = _record_with_a_false_accept(tmp_path)
    before = [vec.copy() for vec in _gallery(store, person)]
    assert _cos(STRANGER_CLOSE, STRANGER_FAR) > 0.9, 'со своим кадром порога чистый кадр соседа сходится'

    verdict, similarity = refine_gallery(store, person, STRANGER_CLOSE, replaces=STRANGER_FAR)

    assert verdict == NOT_THIS_PERSON and similarity == pytest.approx(0.0, abs=1e-6)
    after = _gallery(store, person)
    assert len(after) == 3 and all(np.allclose(a, b) for a, b in zip(after, before))


def test_clean_frame_of_the_owner_replaces_the_track_vector_judged_by_the_rest_of_the_gallery(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(CLOSE).person_id
    assert store.record_encounter(FAR).person_id == person      # вектор кадра порога нового трека - по прогреву
    better = _toward(0.95, 90.0)

    verdict, similarity = refine_gallery(store, person, better, replaces=FAR)

    assert verdict == REPLACED
    assert similarity == pytest.approx(0.95, abs=1e-3), 'сходство - с прежней галереей, без вектора этого трека'
    after = _gallery(store, person)
    assert len(after) == 2 and np.allclose(after[0], CLOSE) and np.allclose(after[1], better)


@pytest.mark.parametrize('replaces', [None, OTHER])
def test_without_its_vector_in_the_gallery_the_track_enrolls_like_an_encounter(tmp_path, replaces):
    """Вектора трека в галерее нет (не прошёл дозапись на Встрече или вытеснен): лучший кадр дописывается по
    правилам повторной Встречи - здесь по прогреву."""
    store = _store(tmp_path)
    person = store.record_encounter(FAR).person_id

    verdict, _similarity = refine_gallery(store, person, CLOSE, replaces=replaces)

    assert verdict == ENROLLED
    gallery = _gallery(store, person)
    assert len(gallery) == 2 and np.allclose(gallery[0], FAR) and np.allclose(gallery[1], CLOSE)
    assert store.stats()['enroll_warmup_total'] == 1


def _mature(store) -> str:
    """Запись с галереей из пяти близких векторов: прогрев кончился, дозапись - по двойному согласию."""
    person = store.record_encounter(CLOSE).person_id
    for turn in (0.0, 90.0, 180.0, 270.0):
        assert store.record_encounter(_toward(0.97, turn)).person_id == person
    assert len(_gallery(store, person)) == 5
    return person


def test_mature_gallery_keeps_the_strict_rule_for_a_replacement_too(tmp_path):
    """Зрелой галерее мало узнавания (0,6): замена вектора трека проходит то же двойное согласие ``enroll_threshold``
    (0,75), что дозапись на Встрече. Иначе слабый кадр вытеснял бы подтверждённый."""
    store = _store(tmp_path)
    person = _mature(store)
    own_vector = _toward(0.97, 0.0)
    before = [vec.copy() for vec in _gallery(store, person)]

    verdict, similarity = refine_gallery(store, person, _toward(0.62, 45.0), replaces=own_vector)

    assert verdict == NOT_ENROLLED and 0.6 <= similarity < 0.75, 'узнан, но для дозаписи слаб'
    after = _gallery(store, person)
    assert len(after) == 5 and all(np.allclose(a, b) for a, b in zip(after, before))


def test_mature_gallery_takes_a_good_replacement_in_place(tmp_path):
    store = _store(tmp_path)
    person = _mature(store)
    own_vector = _toward(0.97, 0.0)
    better = _toward(0.99, 0.0)

    verdict, similarity = refine_gallery(store, person, better, replaces=own_vector)

    assert verdict == REPLACED and similarity == pytest.approx(0.99, abs=1e-3), 'с остальной галереей, не с собой'
    after = _gallery(store, person)
    assert len(after) == 5, 'замена на месте: галерея не выросла'
    assert np.allclose(after[1], better), 'на месте вектора этого трека'
    assert not any(np.allclose(vec, own_vector) for vec in after)


def test_overflowing_gallery_evicts_after_an_enrollment(tmp_path):
    store = _store(tmp_path, max_embeddings=5)
    person = _mature(store)

    verdict, _similarity = refine_gallery(store, person, _toward(0.99, 45.0))

    assert verdict == ENROLLED
    assert len(_gallery(store, person)) == 5, 'потолок галереи держится и при уточнении'


def test_unknown_record_and_strict_mode_have_no_gallery_to_refine(tmp_path):
    store = _store(tmp_path)
    assert refine_gallery(store, 'no-such-person', CLOSE) == (NO_GALLERY, 0.0)

    person = store.record_encounter(FAR).person_id
    assert store.attach_name(person, 'Фёдор Иванович')
    store.set_mode(face_store_mod.MODE_STRICT)

    assert refine_gallery(store, person, CLOSE, replaces=FAR) == (NO_GALLERY, 0.0), 'strict хранит один центроид'
    assert np.allclose(_gallery(store, person)[0], FAR)


def test_named_record_takes_the_refinement_over_its_unnamed_double(tmp_path):
    """Спор «безымянный дубль набрал больше» решается как на Встрече (``_disambiguate``, #2771): кадр уточняет
    именованную запись, дубль не растёт."""
    named_seed, double_seed = _toward(1.0), _toward(math.cos(math.radians(50.0)))
    strict_once = _store(tmp_path, identify_threshold=0.7)   # дубль родился, когда записи ещё не сходились
    named = strict_once.record_encounter(named_seed).person_id
    assert strict_once.attach_name(named, 'Фёдор Иванович')
    double = strict_once.record_encounter(double_seed).person_id
    assert double != named
    store = _store(tmp_path)
    frame = _toward(math.cos(math.radians(30.0)))
    assert _cos(frame, double_seed) > _cos(frame, named_seed) > 0.6

    assert refine_gallery(store, double, frame, replaces=double_seed)[0] == NOT_THIS_PERSON
    verdict, similarity = refine_gallery(store, named, frame, replaces=named_seed)

    assert verdict == REPLACED and similarity == pytest.approx(math.cos(math.radians(30.0)), abs=1e-3)
    assert np.allclose(_gallery(store, named)[0], frame)
    assert np.allclose(_gallery(store, double)[0], double_seed)


# ============================================================================
# 2. Трекер и TrackRefiner
# ============================================================================

def _observation(face_px: float, ts: float, embedding: Any = None) -> Any:
    side = face_px / 1000.0
    return face_tracker_mod.FaceObservation(
        ts=ts, bbox_cx=0.5, bbox_cy=0.5, bbox_w=side, bbox_h=side, confidence=0.9, face_px=face_px,
        embedding=embedding,
    )


def test_tracker_tells_the_score_of_the_best_frame_of_a_live_track():
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=1.0)
    assert tracker.best_score(1) is None

    tracker.update([_observation(50.0, 0.0)], 0.0)
    far = tracker.best_score(1)
    tracker.update([_observation(90.0, 0.5)], 0.5)
    close = tracker.best_score(1)
    tracker.update([_observation(60.0, 1.0)], 1.0)

    assert close == pytest.approx(far + 0.5 * 40.0 / 200.0), 'размер лица в скоре: 0,5 · px / 200'
    assert tracker.best_score(1) == close, 'кадр мельче лучшего скор не меняет'
    tracker.expire(5.0)
    assert tracker.best_score(1) is None, 'закрытого трека нет'


class FakeTracker:
    """Трекер для ``TrackRefiner``: скор и снимок трека задаёт тест."""

    def __init__(self) -> None:
        self.scores: Dict[int, float] = {}
        self.frames: Dict[int, Any] = {}
        self.snapshots = 0

    def show(self, track_id: int, score: float, embedding: Any, face_px: float, best_has_vector: bool = True,
             crop: Any = 'кроп'):
        self.scores[track_id] = score
        best = SimpleNamespace(embedding=embedding if best_has_vector else None, crop=crop)
        self.frames[track_id] = SimpleNamespace(track_id=track_id, embedding=embedding, max_face_px=face_px,
                                                best=[best])
        return self.frames[track_id]

    def best_score(self, track_id: int):
        return self.scores.get(track_id)

    def snapshot(self, track_id: int):
        self.snapshots += 1
        return self.frames.get(track_id)


class FakeRefine:
    """Запись в хранилище: копит вызовы, отвечает заготовкой."""

    def __init__(self, verdict: str = REPLACED, similarity: float = 0.9, error: Any = None) -> None:
        self.calls: List[Any] = []
        self.verdict, self.similarity, self.error = verdict, similarity, error

    def __call__(self, person_id: str, embedding: Any, *, replaces: Any = None):
        self.calls.append((person_id, embedding, replaces))
        if self.error is not None:
            raise self.error
        return self.verdict, self.similarity


class Log:
    def __init__(self) -> None:
        self.rows: List[Any] = []

    def __call__(self, level: str, msg: str) -> None:
        self.rows.append((level, msg))

    def text(self, level: str) -> str:
        return ' | '.join(msg for lvl, msg in self.rows if lvl == level)


MATCH = SimpleNamespace(person_id='98518eae-0000', name='Фёдор Иванович', encounter_count=3)
GAIN = face_refine_mod.DEFAULT_MIN_SCORE_GAIN


def _refiner(refine, **kwargs):
    tracker, log = FakeTracker(), Log()
    return TrackRefiner(tracker, refine, log_fn=log, **kwargs), tracker, log


def test_default_gain_is_sixteen_pixels_of_face_or_a_standing_frame():
    assert GAIN == 0.04
    assert face_tracker_mod.SCORE_WEIGHT_SIZE * 16.0 / face_tracker_mod.SCORE_SIZE_NORM_PX == pytest.approx(GAIN)


def test_better_frame_goes_to_the_gallery_of_the_same_record_in_place_of_the_track_vector():
    refine = FakeRefine()
    refiner, tracker, log = _refiner(refine)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)

    tracker.show(1, 0.50 + GAIN - 0.001, CLOSE, 64.0)
    refiner.step()
    assert refine.calls == [] and tracker.snapshots == 0, 'кадр лучше, но незаметно: снимок трека не строится'

    tracker.show(1, 0.60, CLOSE, 90.0)
    refiner.step()

    assert len(refine.calls) == 1
    person_id, embedding, replaces = refine.calls[0]
    assert person_id == MATCH.person_id and embedding is CLOSE and replaces is FAR
    assert '🎯 Эталон уточнён: Фёдор Иванович (person=98518eae face=50->90px sim=0.900 replaced)' in log.text('info')
    assert log.text('error') == '', 'без замены снимков о снимке ничего не пишется'
    assert refiner.stats() == {'refine_replaced_total': 1, 'refine_enrolled_total': 0, 'refine_rejected_total': 0, 'refine_snapshots_total': 0}


def test_after_a_refinement_the_bar_and_the_vector_of_the_track_move():
    refine = FakeRefine()
    refiner, tracker, log = _refiner(refine)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, CLOSE, 90.0)
    refiner.step()
    refiner.step()
    assert len(refine.calls) == 1, 'тот же кадр второй раз не несут'

    closer = _toward(0.99)
    tracker.show(1, 0.60 + GAIN, closer, 110.0)
    refiner.step()

    assert len(refine.calls) == 2
    assert refine.calls[1][1] is closer and refine.calls[1][2] is CLOSE, 'заменяется вектор прошлого уточнения'
    assert 'face=50->90px' in log.text('info') and 'face=90->110px' in log.text('info')


def test_enrolled_vector_becomes_the_vector_of_the_track_too():
    refine = FakeRefine(verdict=ENROLLED)
    refiner, tracker, log = _refiner(refine)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, CLOSE, 90.0)
    refiner.step()
    tracker.show(1, 0.70, _toward(0.99), 120.0)
    refiner.step()

    assert refine.calls[1][2] is CLOSE
    assert 'enrolled' in log.text('info')
    assert refiner.stats() == {'refine_replaced_total': 0, 'refine_enrolled_total': 2, 'refine_rejected_total': 0, 'refine_snapshots_total': 0}


@pytest.mark.parametrize('verdict', [NOT_THIS_PERSON, NOT_ENROLLED, NO_GALLERY])
def test_refusal_keeps_the_vector_of_the_track_and_is_not_repeated_every_frame(verdict):
    refine = FakeRefine(verdict=verdict, similarity=0.31)
    refiner, tracker, log = _refiner(refine)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, OTHER, 90.0)
    refiner.step()
    refiner.step()
    refiner.step()

    assert len(refine.calls) == 1, 'отказ хранилища не повторяется на каждом кадре'
    assert f'Эталон не уточнён: Фёдор Иванович (person=98518eae face=90px sim=0.310 {verdict})' in log.text('info')
    assert '🎯' not in log.text('info')
    assert refiner.stats() == {'refine_replaced_total': 0, 'refine_enrolled_total': 0, 'refine_rejected_total': 1, 'refine_snapshots_total': 0}

    refine.verdict = REPLACED
    tracker.show(1, 0.60 + GAIN, CLOSE, 100.0)
    refiner.step()
    assert refine.calls[1][2] is FAR, 'после отказа заменять по-прежнему вектор Встречи'
    assert 'face=50->100px' in log.text('info')


def test_closed_track_is_forgotten():
    refine = FakeRefine()
    refiner, tracker, _log = _refiner(refine)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    del tracker.scores[1]
    refiner.step()

    tracker.show(1, 0.90, CLOSE, 150.0)   # трекер id не переиспользует; запись о старом треке уйти обязана
    refiner.step()
    assert refine.calls == []


def test_best_frame_without_a_vector_is_not_offered():
    refine = FakeRefine()
    refiner, tracker, _log = _refiner(refine)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, FAR, 90.0, best_has_vector=False)
    refiner.step()
    assert refine.calls == []


def test_failure_of_the_store_is_logged_and_does_not_break_the_frame():
    refine = FakeRefine(error=OSError('диск'))
    refiner, tracker, log = _refiner(refine)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, CLOSE, 90.0)

    refiner.step()

    assert 'refine_gallery failed' in log.text('error')
    assert refiner.stats() == {'refine_replaced_total': 0, 'refine_enrolled_total': 0, 'refine_rejected_total': 0, 'refine_snapshots_total': 0}
    refine.error = None
    tracker.show(1, 0.60 + GAIN, CLOSE, 100.0)
    refiner.step()
    assert refine.calls[-1][2] is FAR, 'вектор трека после сбоя прежний'


def test_without_a_refine_function_nothing_is_tracked():
    refiner, tracker, log = _refiner(None)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.90, CLOSE, 150.0)
    refiner.step()
    assert tracker.snapshots == 0 and log.rows == []


def test_only_a_real_store_gets_the_refinement(tmp_path):
    """Уточнение пишет в галерею ``FaceStore``; подставному хранилищу и выключенному флагу - ``None``."""
    store = FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
    person = store.record_encounter(FAR).person_id

    refine = face_refine_mod.refine_for(store)

    assert refine(person, CLOSE, replaces=FAR) == (REPLACED, pytest.approx(0.85, abs=1e-3))
    assert np.allclose(store.gallery(person)[0], CLOSE)
    assert face_refine_mod.refine_for(store, enabled=False) is None
    assert face_refine_mod.refine_for(SimpleNamespace(identify=None, record_encounter=None)) is None


def test_custom_gain_is_respected():
    refine = FakeRefine()
    refiner, tracker, _log = _refiner(refine, min_score_gain=0.2)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, CLOSE, 90.0)
    refiner.step()
    assert refine.calls == []
    tracker.show(1, 0.71, CLOSE, 130.0)
    refiner.step()
    assert len(refine.calls) == 1


# ============================================================================
# 3. FaceRecognizer целиком: подъезд 50 -> 90 px
# ============================================================================

#: Шаблон ArcFace 112x112 (анфас): незнакомца по нефронтальной Встрече не пишут (ADR-0130 §10.4).
_FRONTAL_112 = ((38.2946, 51.6963), (73.5318, 51.5014), (56.0252, 71.7366), (41.5493, 92.3655), (70.7299, 92.2041))
FRAME_PX = 1000


def _frame() -> np.ndarray:
    rng = np.random.RandomState(20261214)
    return rng.randint(0, 256, size=(FRAME_PX, FRAME_PX, 3)).astype(np.uint8)


def _face(face_px: float) -> Dict[str, Any]:
    """Детекция лица ``face_px`` в центре кадра с точками анфаса."""
    side = face_px / FRAME_PX
    landmarks: List[float] = []
    for x, y in _FRONTAL_112:
        landmarks += [0.5 - side / 2 + side * x / 112.0, 0.5 - side / 2 + side * y / 112.0]
    return {'bbox_cx': 0.5, 'bbox_cy': 0.5, 'bbox_w': side, 'bbox_h': side, 'confidence': 0.9,
            'source_camera': 'main_camera', 'landmarks': landmarks}


class ScriptedEmbedder:
    """Вектор на каждый кадр - по сценарию теста (в кадре одно лицо)."""

    def __init__(self) -> None:
        self.next_vector: Any = None

    def embed(self, crops: List[Any]) -> List[Any]:
        assert len(crops) == 1, 'сценарий - одно годное лицо в кадре'
        return [self.next_vector]


class Scene:
    """Робот и один человек: настоящие ``FaceTracker``, ``FaceStore`` и ``FaceRecognizer``."""

    def __init__(self, tmp_path, refined: bool = True, best_n: int = 1) -> None:
        self.store = FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
        self.embedder, self.log, self.frame = ScriptedEmbedder(), Log(), _frame()
        tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=2.0, best_n=best_n)
        self.recognizer = FaceRecognizer(embedder=self.embedder, store=self.store, tracker=tracker,
                                         refine_templates=refined, log_fn=self.log)
        self.markers: List[Dict[str, Any]] = []

    def see(self, now: float, face_px: float, vector: Any) -> None:
        self.embedder.next_vector = vector
        for det in self.recognizer.process([_face(face_px)], self.frame, now=now):
            attrs = json.loads(det.get('attributes_json') or '{}')
            if attrs.get('encounter') == 'start':
                self.markers.append(attrs)

    def nobody(self, now: float) -> None:
        self.recognizer.process([], self.frame, now=now)

    def approach(self, start: float, vector: Any) -> None:
        """Подъезд до Встречи: три кадра лица 50 px за секунду."""
        for step in range(3):
            self.see(start + 0.5 * step, 50.0, vector)


def test_track_growing_from_50_to_90_px_leaves_the_vector_of_the_90_px_frame(tmp_path):
    scene = Scene(tmp_path)
    scene.approach(0.0, FAR)
    assert len(scene.markers) == 1 and scene.markers[0]['is_new'] is True
    person = scene.markers[0]['person_id']
    assert np.allclose(scene.store.gallery(person)[0], FAR), 'на Встрече в галерее вектор кадра порога'

    scene.see(1.5, 60.0, FAR)
    assert np.allclose(scene.store.gallery(person)[0], FAR), '+10 px - кадр лучше незаметно'
    scene.see(2.0, 90.0, CLOSE)

    gallery = scene.store.gallery(person)
    assert len(gallery) == 1 and np.allclose(gallery[0], CLOSE), 'в галерее вектор кадра 90 px - вместо кадра порога'
    assert f'🎯 Эталон уточнён: незнакомец (person={person[:8]} face=50->90px sim=0.850 replaced)' in scene.log.text('info')
    stats = scene.recognizer.stats()
    assert (stats['refine_replaced_total'], stats['refine_enrolled_total'], stats['refine_rejected_total']) == (1, 0, 0)


def test_refinement_is_silent_for_the_dialogue(tmp_path):
    """Уточнение - не Встреча: второго маркера ``encounter=start`` и второй записи встречи нет."""
    scene = Scene(tmp_path)
    scene.approach(0.0, FAR)
    scene.see(1.5, 90.0, CLOSE)
    scene.see(2.0, 120.0, CLOSE)

    assert len(scene.markers) == 1
    stats = scene.recognizer.stats()
    assert stats['encounters_total'] == 1 and stats['new_people_total'] == 1 and stats['recognized_total'] == 0
    assert [p['encounter_count'] for p in scene.store.people()] == [1]


@pytest.mark.parametrize('refined, similarity', [(True, 0.85), (False, 0.64)])
def test_next_approach_is_recognised_by_the_close_frame_not_by_the_threshold_frame(tmp_path, refined, similarity):
    """Тот же человек, следующий подъезд (снова 50 px). С уточнением сходство считается с чистым вектором кадра 90 px
    (0,85); без него - с таким же шумным кадром порога (0,64: на стенде 0,639 при пороге 0,6)."""
    scene = Scene(tmp_path, refined=refined)
    scene.approach(0.0, FAR)
    scene.see(1.5, 90.0, CLOSE)
    scene.nobody(10.0)

    scene.approach(20.0, FAR_AGAIN)

    assert len(scene.markers) == 2
    again = scene.markers[1]
    assert again['person_id'] == scene.markers[0]['person_id'] and again['is_new'] is False
    assert again['similarity'] == pytest.approx(similarity, abs=5e-3)
    assert len(scene.store.people()) == 1


def test_track_that_jumped_to_another_face_does_not_rewrite_the_record(tmp_path):
    """Трекер склеил с треком человека соседнее лицо крупнее (IoU): вектор чужой - запись остаётся прежней."""
    scene = Scene(tmp_path)
    scene.approach(0.0, FAR)
    person = scene.markers[0]['person_id']

    scene.see(1.5, 90.0, OTHER)

    assert np.allclose(scene.store.gallery(person)[0], FAR)
    assert f'Эталон не уточнён: незнакомец (person={person[:8]} face=90px sim=0.000 not_this_person)' in scene.log.text('info')
    assert scene.recognizer.stats()['refine_rejected_total'] == 1
    assert len(scene.store.people()) == 1, 'и новой записи уточнение не заводит'


def test_default_three_best_frames_pull_the_template_toward_the_close_frames(tmp_path):
    """Вектор Встречи - среднее трёх лучших кадров трека (ADR-0123 §3). По мере подъезда в тройке всё больше кадров
    вблизи, и эталон с каждым уточнением ближе к чистому вектору."""
    scene = Scene(tmp_path, best_n=3)
    scene.approach(0.0, FAR)
    person = scene.markers[0]['person_id']

    scene.see(1.5, 70.0, CLOSE)
    after_one = _cos(scene.store.gallery(person)[0], CLOSE)
    scene.see(2.0, 90.0, CLOSE)
    after_two = _cos(scene.store.gallery(person)[0], CLOSE)

    assert len(scene.store.gallery(person)) == 1
    assert 0.85 < after_one < after_two < 1.0
    assert scene.recognizer.stats()['refine_replaced_total'] == 2


def test_recognizer_without_refine_keeps_the_threshold_frame_as_before(tmp_path):
    scene = Scene(tmp_path, refined=False)
    scene.approach(0.0, FAR)
    scene.see(1.5, 90.0, CLOSE)

    person = scene.markers[0]['person_id']
    assert np.allclose(scene.store.gallery(person)[0], FAR)
    stats = scene.recognizer.stats()
    assert (stats['refine_replaced_total'], stats['refine_enrolled_total'], stats['refine_rejected_total']) == (0, 0, 0)


# ============================================================================
# 4. Снимок встречи - тем же кадром, что стал эталоном
# ============================================================================

FAR_JPEG, CLOSE_JPEG, LATER_JPEG = b'jpeg-of-the-50px-frame', b'jpeg-of-the-90px-frame', b'jpeg-of-the-next-visit'


def _files(tmp_path, person: str) -> Dict[str, bytes]:
    """Снимки записи на диске: имя файла -> байты (эталон и встречи)."""
    root = Path(tmp_path) / person
    found = {path.name: path.read_bytes() for path in sorted((root / 'encounters').glob('*.jpg'))}
    if (root / 'reference.jpg').exists():
        found['reference.jpg'] = (root / 'reference.jpg').read_bytes()
    return found


def _encounter_px(tmp_path, person: str) -> List[Any]:
    meta = json.loads((Path(tmp_path) / person / 'meta.json').read_text(encoding='utf-8'))
    return [entry['meta'].get('max_face_px') for entry in meta['encounters']]


def test_snapshot_of_the_encounter_that_made_the_record_and_its_reference_are_replaced(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG, meta={'max_face_px': 50.0}).person_id
    assert _files(tmp_path, person) == {'000001_face.jpg': FAR_JPEG, 'reference.jpg': FAR_JPEG}

    assert refine_snapshot(store, person, 1, CLOSE_JPEG, 90.0) is True

    assert _files(tmp_path, person) == {'000001_face.jpg': CLOSE_JPEG, 'reference.jpg': CLOSE_JPEG}
    assert face_store_mod.best_snapshot_bytes(store, person) == CLOSE_JPEG, 'карточка человека - кадр получше'
    assert _encounter_px(tmp_path, person) == [90.0], 'размер лица в журнале встречи - нового кадра, и он на диске'
    assert [p['encounter_count'] for p in store.people()] == [1], 'встречей это не считается'


def test_later_encounter_changes_only_its_own_snapshot(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG, meta={'max_face_px': 50.0}).person_id
    assert store.record_encounter(FAR, snapshot=LATER_JPEG, meta={'max_face_px': 52.0}).encounter_count == 2

    assert refine_snapshot(store, person, 2, CLOSE_JPEG, 90.0) is True

    assert _files(tmp_path, person) == {
        '000001_face.jpg': FAR_JPEG, '000002_face.jpg': CLOSE_JPEG, 'reference.jpg': FAR_JPEG,
    }, 'эталонный снимок - первой встречи: вторая его не трогает'
    assert _encounter_px(tmp_path, person) == [50.0, 90.0]


def test_first_encounter_without_a_reference_does_not_invent_one(tmp_path):
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG).person_id
    (Path(tmp_path) / person / 'reference.jpg').unlink()
    store._records[person].has_reference_snapshot = False

    assert refine_snapshot(store, person, 1, CLOSE_JPEG, 90.0) is True

    assert _files(tmp_path, person) == {'000001_face.jpg': CLOSE_JPEG}


@pytest.mark.parametrize('encounter_no, snapshot', [(1, b''), (2, CLOSE_JPEG), (99, CLOSE_JPEG)])
def test_nothing_is_written_without_a_snapshot_or_without_that_encounter(tmp_path, encounter_no, snapshot):
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG, meta={'max_face_px': 50.0}).person_id

    assert refine_snapshot(store, person, encounter_no, snapshot, 90.0) is False

    assert _files(tmp_path, person) == {'000001_face.jpg': FAR_JPEG, 'reference.jpg': FAR_JPEG}
    assert _encounter_px(tmp_path, person) == [50.0]


def test_unknown_record_gets_no_directory(tmp_path):
    store = _store(tmp_path)
    assert refine_snapshot(store, 'no-such-person', 1, CLOSE_JPEG, 90.0) is False
    assert list(Path(tmp_path).iterdir()) == []


def test_encounter_that_was_recorded_without_a_snapshot_stays_without_one(tmp_path):
    """Режим или кадр не дали снимка на Встрече - замена его не создаёт."""
    store = _store(tmp_path)
    person = store.record_encounter(FAR).person_id

    assert refine_snapshot(store, person, 1, CLOSE_JPEG, 90.0) is False

    assert _files(tmp_path, person) == {}


def test_snapshot_gone_from_the_disk_is_not_recreated(tmp_path):
    """Встреча ушла ротацией или файл стёрли руками: запись в журнале без файла снимком не становится."""
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG).person_id
    (Path(tmp_path) / person / 'encounters' / '000001_face.jpg').unlink()

    assert refine_snapshot(store, person, 1, CLOSE_JPEG, 90.0) is False

    assert _files(tmp_path, person) == {'reference.jpg': FAR_JPEG}, 'и эталонный снимок без встречи не меняется'


def test_file_that_the_journal_does_not_know_is_left_alone(tmp_path):
    """Файл с именем встречи лежит, а в журнале записи такой встречи нет (остаток неудачной уборки): не наш."""
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG).person_id
    stray = Path(tmp_path) / person / 'encounters' / '000002_face.jpg'
    stray.write_bytes(b'stray')

    assert refine_snapshot(store, person, 2, CLOSE_JPEG, 90.0) is False

    assert stray.read_bytes() == b'stray'


def test_frame_that_did_not_become_a_jpeg_changes_nothing(tmp_path, monkeypatch):
    """Нет cv2 - ``encode_jpeg`` отдаёт ``None``: снимок встречи остаётся прежним."""
    monkeypatch.setattr(face_refine_mod, 'encode_jpeg', lambda crop: None)
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG).person_id

    assert face_refine_mod.resnap_for(store)(person, 1, 'кроп', 90.0) is False

    assert _files(tmp_path, person) == {'000001_face.jpg': FAR_JPEG, 'reference.jpg': FAR_JPEG}


def test_rotated_encounter_is_not_brought_back(tmp_path):
    store = _store(tmp_path, keep_encounters=1)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG).person_id
    store.record_encounter(FAR, snapshot=LATER_JPEG)

    assert refine_snapshot(store, person, 1, CLOSE_JPEG, 90.0) is False

    assert _files(tmp_path, person) == {'000002_face.jpg': LATER_JPEG, 'reference.jpg': FAR_JPEG}


def test_modes_that_keep_no_snapshot_get_none_from_a_refinement(tmp_path):
    """``exhibition`` не пишет незнакомца на диск, ``strict`` при переходе стирает снимки и журнал встреч: замена
    там ничего не находит и ничего не создаёт."""
    exhibition = FaceStore(root=str(tmp_path / 'exhibition'), mode=face_store_mod.MODE_EXHIBITION)
    stranger = exhibition.record_encounter(FAR, snapshot=FAR_JPEG).person_id
    assert refine_snapshot(exhibition, stranger, 1, CLOSE_JPEG, 90.0) is False
    assert list((tmp_path / 'exhibition').iterdir()) == []

    strict = _store(tmp_path / 'strict')
    named = strict.record_encounter(FAR, snapshot=FAR_JPEG).person_id
    assert strict.attach_name(named, 'Фёдор Иванович')
    strict.set_mode(face_store_mod.MODE_STRICT)
    assert refine_snapshot(strict, named, 1, CLOSE_JPEG, 90.0) is False
    assert _files(tmp_path / 'strict', named) == {}


class FakeResnap:
    def __init__(self, answer: bool = True, error: Any = None) -> None:
        self.calls: List[Any] = []
        self.answer, self.error = answer, error

    def __call__(self, person_id: str, encounter_no: int, crop: Any, face_px: float) -> bool:
        self.calls.append((person_id, encounter_no, crop, face_px))
        if self.error is not None:
            raise self.error
        return self.answer


def _refiner_with_snapshots(refine, resnap):
    tracker, log = FakeTracker(), Log()
    return TrackRefiner(tracker, refine, resnap=resnap, log_fn=log), tracker, log


def test_taken_refinement_retakes_the_snapshot_of_that_encounter_with_the_same_frame():
    refine, resnap = FakeRefine(), FakeResnap()
    refiner, tracker, _log = _refiner_with_snapshots(refine, resnap)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, CLOSE, 90.0, crop='кроп кадра 90 px')

    refiner.step()

    assert resnap.calls == [(MATCH.person_id, 3, 'кроп кадра 90 px', 90.0)]
    assert refiner.stats()['refine_snapshots_total'] == 1


@pytest.mark.parametrize('verdict', [NOT_THIS_PERSON, NOT_ENROLLED, NO_GALLERY])
def test_refused_frame_does_not_become_the_snapshot_of_the_record(verdict):
    refine, resnap = FakeRefine(verdict=verdict), FakeResnap()
    refiner, tracker, _log = _refiner_with_snapshots(refine, resnap)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, OTHER, 90.0)

    refiner.step()

    assert resnap.calls == [] and refiner.stats()['refine_snapshots_total'] == 0


def test_frame_without_a_crop_and_a_store_that_declined_are_not_counted():
    refine, resnap = FakeRefine(), FakeResnap(answer=False)
    refiner, tracker, _log = _refiner_with_snapshots(refine, resnap)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, CLOSE, 90.0, crop=None)
    refiner.step()
    assert resnap.calls == [], 'кропа нет - кодировать нечего'

    tracker.show(1, 0.60 + GAIN, CLOSE, 100.0)
    refiner.step()
    assert len(resnap.calls) == 1 and refiner.stats()['refine_snapshots_total'] == 0, 'хранилище снимок не взяло'
    assert refiner.stats()['refine_replaced_total'] == 2, 'вектор при этом уточнён оба раза'


def test_failure_of_the_snapshot_is_logged_and_the_vector_stays_refined():
    refine, resnap = FakeRefine(), FakeResnap(error=OSError('диск'))
    refiner, tracker, log = _refiner_with_snapshots(refine, resnap)
    refiner.started(tracker.show(1, 0.50, FAR, 50.0), MATCH)
    tracker.show(1, 0.60, CLOSE, 90.0)

    refiner.step()

    assert 'refine_snapshot failed' in log.text('error')
    assert refiner.stats()['refine_replaced_total'] == 1 and refiner.stats()['refine_snapshots_total'] == 0
    tracker.show(1, 0.60 + GAIN, _toward(0.99), 100.0)
    refiner.step()
    assert refine.calls[1][2] is CLOSE, 'вектор трека - уже уточнённый'


def _rgb(side: int) -> np.ndarray:
    rng = np.random.RandomState(side)
    return rng.randint(0, 256, size=(side, side, 3)).astype(np.uint8)


def test_only_a_real_store_that_keeps_snapshots_gets_them_retaken(tmp_path):
    cv2 = pytest.importorskip('cv2')
    store = _store(tmp_path)
    person = store.record_encounter(FAR, snapshot=FAR_JPEG).person_id

    resnap = face_refine_mod.resnap_for(store)
    assert resnap(person, 1, _rgb(162), 90.0) is True

    written = _files(tmp_path, person)
    assert written['000001_face.jpg'] == written['reference.jpg'] != FAR_JPEG
    decoded = cv2.imdecode(np.frombuffer(written['reference.jpg'], np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (162, 162, 3), 'на диске - JPEG того самого кропа'
    assert face_refine_mod.resnap_for(store, enabled=False) is None
    assert face_refine_mod.resnap_for(store, snapshots=False) is None, 'узнавание снимков не пишет (strict)'
    assert face_refine_mod.resnap_for(SimpleNamespace(identify=None)) is None


def test_approach_from_50_to_90_px_leaves_the_snapshot_of_the_90_px_frame(tmp_path):
    """Узнавание целиком: вместе с вектором на диск ложится кроп кадра вблизи - и эталонным снимком, и снимком
    встречи. Кроп с запасом 40 % по краям: у лица 50 px он 90 px, у лица 90 px - 162 px."""
    cv2 = pytest.importorskip('cv2')
    scene = Scene(tmp_path)
    scene.approach(0.0, FAR)
    person = scene.markers[0]['person_id']
    at_the_threshold = _files(tmp_path, person)
    assert set(at_the_threshold) == {'000001_face.jpg', 'reference.jpg'}

    scene.see(1.5, 90.0, CLOSE)

    close = _files(tmp_path, person)
    assert close['000001_face.jpg'] == close['reference.jpg'] != at_the_threshold['reference.jpg']
    sides = [cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR).shape[0]
             for data in (at_the_threshold['reference.jpg'], close['reference.jpg'])]
    assert sides[1] > 1.5 * sides[0], f'снимок вблизи крупнее снимка порога: {sides}'
    assert _encounter_px(tmp_path, person) == [90.0]
    assert scene.recognizer.stats()['refine_snapshots_total'] == 1
    assert len(scene.markers) == 1 and [p['encounter_count'] for p in scene.store.people()] == [1]


def test_recognizer_that_keeps_no_snapshots_refines_the_vector_only(tmp_path, monkeypatch):
    """``store_snapshots=False`` (узел в ``strict``): снимков нет, и кадр ради замены в JPEG не кодируется."""
    encoded: List[Any] = []
    monkeypatch.setattr(face_refine_mod, 'encode_jpeg', lambda crop: encoded.append(crop) or b'jpeg')
    store = FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
    embedder = ScriptedEmbedder()
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=2.0, best_n=1)
    recognizer = FaceRecognizer(embedder=embedder, store=store, tracker=tracker, store_snapshots=False)
    frame = _frame()
    for now, face_px, vector in ((0.0, 50.0, FAR), (0.5, 50.0, FAR), (1.0, 50.0, FAR), (1.5, 90.0, CLOSE)):
        embedder.next_vector = vector
        recognizer.process([_face(face_px)], frame, now=now)

    person = store.people()[0]['person_id']
    assert np.allclose(store.gallery(person)[0], CLOSE)
    assert _files(tmp_path, person) == {}
    assert encoded == []
    stats = recognizer.stats()
    assert stats['refine_replaced_total'] == 1 and stats['refine_snapshots_total'] == 0

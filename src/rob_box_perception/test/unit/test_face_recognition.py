"""Unit-тесты для ``FaceRecognizer`` (ADR-0123 §3/§4/§6, issue #2599 PR-B).

Запуск:
    python -m pytest src/rob_box_perception/test/unit/test_face_recognition.py -q

``FaceRecognizer`` — чистая оркестрация: ни ROS, ни Hailo, ни файловой
системы. Он склеивает эмбеддер (``ArcFaceEmbedder``), хранилище
(``FaceStore``) и трекер (``FaceTracker``), поэтому тестируется подставными
объектами — фейковым эмбеддером и фейковым хранилищем; реальный
``FaceTracker`` используем как есть (это его контракт мы и опираем на
промоушн-тесты). Время — только через ``now=`` (никаких sleep).

Что покрываем (см. докстринг face_recognition.py):
  1. Пустые детекции / отсутствие кадра — трек всё равно стареет (expire),
     хранилище не трогается.
  2. Покадровое узнавание: ``identify`` вызывается, ``record_encounter`` —
     нет (запись — событие уровня Встречи, не кадра).
  3. Промоушн Встречи: ``record_encounter`` вызывается РОВНО ОДИН раз,
     маркер ``encounter=start`` появляется ровно на одной детекции кадра.
  4. Долгое удержание лица после Встречи не плодит вторых записей/маркеров.
  5. Лица мельче ``min_embed_px`` не эмбеддятся вовсе.
  6. Падение эмбеддера — детекции живы, имени нет, счётчик ошибок растёт,
     нода не падает.
  7. Встреча без эмбеддинга (мелкое лицо) не пишется в хранилище —
     "выдумка не доезжает до Личности" (ADR-0089 §2.2).
  8. Слияние с голосом (ADR-0123 §6) — самая ценная группа тестов.
  9. ``stats()`` — форма и устойчивость к падению ``store.stats()``.
  10. Ворота качества кропа (issue #2749): почти чёрный кроп не доезжает
      до эмбеддера, не создаёт запись в ``FaceStore`` даже если трек
      промоутится геометрией (воспроизводит фантомную запись из 130
      "встреч" тени в тёмной комнате), счётчик ``crop_rejected_total``
      растёт, пороги настраиваемы через параметры конструктора.
  11. Ворота геометрии клампа (issue #2774): кроп, обрубленный верхним
      краем кадра (живой пример — запись без единого глаза), или с
      низким общим покрытием запроса, отбраковывается ДО эмбеддера
      причиной ``'clipped'``; пороги настраиваемы.
  12. Выравнивание по точкам лица (issue #2773): при наличии
      ``det['landmarks']`` эмбеддер получает результат ``align_face``, а
      снимок встречи — обычный ``crop_face``; при ``landmarks=None``, при
      возврате ``None`` или при исключении внутри неё — фолбек на
      ``crop_face``, виден в ``align_fallback_total``.

По каким пикселям и с какими порогами решают ворота качества (яркость,
контраст, резкость, «деталь») — ``test_face_quality.py``.
"""

from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
import pytest

# ---------- import target under test (тот же приём, что test_face_tracker.py) --

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

face_recognition_mod = importlib.import_module('rob_box_perception.face_recognition')
face_tracker_mod = importlib.import_module('rob_box_perception.face_tracker')
face_store_mod = importlib.import_module('rob_box_perception.face_store')
binding_mod = importlib.import_module('rob_box_perception.face_voice_binding')

FaceRecognizer = face_recognition_mod.FaceRecognizer
FaceTracker = face_tracker_mod.FaceTracker
FaceMatch = face_store_mod.FaceMatch


# ============================================================================
# Фейки
# ============================================================================

class FakeEmbedder:
    """Подставной эмбеддер: не трогает Hailo, отдаёт заранее заданные векторы.

    ``embed_calls`` — сколько кропов было запрошено на каждый вызов
    ``embed()`` (для проверки, что мелкие лица отфильтрованы ДО эмбеддера).
    """

    def __init__(self, vector_fn: Optional[Any] = None, raise_exc: Optional[BaseException] = None) -> None:
        self.embed_calls: List[int] = []
        self._vector_fn = vector_fn or (lambda i: np.array([1.0, 0.0, 0.0], dtype=np.float32))
        self._raise_exc = raise_exc

    def embed(self, crops: List[Any]) -> List[Any]:
        self.embed_calls.append(len(crops))
        if self._raise_exc is not None:
            raise self._raise_exc
        return [self._vector_fn(i) for i in range(len(crops))]


class FakeStore:
    """Подставное хранилище — полный контроль над ответами без косинусов.

    Реализует ровно тот контракт, которым пользуется ``FaceRecognizer``:
    ``identify``, ``record_encounter``, ``attach_name``, ``find_by_speaker``,
    ``stats``, атрибут ``mode``.
    """

    def __init__(self, mode: str = 'workshop') -> None:
        self.mode = mode
        self.identify_calls: List[Any] = []
        self.identify_return: Optional[FaceMatch] = None
        self.record_encounter_calls: List[Dict[str, Any]] = []
        self.record_encounter_return: Any = None  # FaceMatch | Exception
        self.attach_name_calls: List[Any] = []
        self.attach_name_return: bool = True
        self.find_by_speaker_map: Dict[str, str] = {}
        self.binding_map: Dict[str, Any] = {}
        self.seen_person_ids: set = set()  # записи, которые «узнал» identify (галерея people())
        self.stats_return: Dict[str, Any] = {'people': 0}
        self.stats_raises: bool = False

    def identify(self, embedding: Any) -> Optional[FaceMatch]:
        self.identify_calls.append(embedding)
        return self.identify_return

    def record_encounter(self, embedding: Any, *, snapshot=None, meta=None) -> FaceMatch:
        self.record_encounter_calls.append({'embedding': embedding, 'snapshot': snapshot, 'meta': meta})
        if isinstance(self.record_encounter_return, BaseException):
            raise self.record_encounter_return
        return self.record_encounter_return

    def attach_name(self, person_id: str, name: str, *, speaker_id: Optional[str] = None) -> bool:
        self.attach_name_calls.append((person_id, name, speaker_id))
        return self.attach_name_return

    def find_by_speaker(self, speaker_id: str) -> Optional[str]:
        return self.find_by_speaker_map.get(speaker_id)

    def people(self) -> List[Dict[str, Any]]:
        """Записи галереи: ``binding_map`` — ``person_id → (имя, speaker_id)``; по умолчанию любая встреченная
        запись безымянная и без голоса (issue #4357)."""
        known = {pid for pid in self.binding_map}
        known.update(c[0] for c in self.attach_name_calls)
        known.update(self.seen_person_ids)
        return [
            {'person_id': pid, 'name': self.binding_map.get(pid, (None, None))[0],
             'speaker_id': self.binding_map.get(pid, (None, None))[1]}
            for pid in sorted(known)
        ]

    def stats(self) -> Dict[str, Any]:
        if self.stats_raises:
            raise RuntimeError('face_store.stats() упал (тестовый сбой)')
        return self.stats_return


class RecordingLog:
    """Собирает лог-вызовы ``(level, msg)`` для проверки предупреждений."""

    def __init__(self) -> None:
        self.entries: List[Any] = []

    def __call__(self, level: str, msg: str) -> None:
        self.entries.append((level, msg))

    def has(self, level: str, substring: str = '') -> bool:
        return any(lvl == level and substring in msg for lvl, msg in self.entries)


# ============================================================================
# Хелперы
# ============================================================================

def make_frame(size: int = 200) -> np.ndarray:
    """RGB uint8 кадр size x size с детерминированным шумом.

    Раньше это был чистый чёрный кадр (``np.zeros``) — годился, пока
    ``FaceRecognizer`` не смотрел в пиксели кропа вообще. После ворот
    качества кропа (issue #2749) чёрный кроп
    отбраковывается ПО ЗАМЫСЛУ (это и есть фильтруемый случай) — чёрный
    кадр как "нейтральный" фикстур больше не годится, иначе он ломает
    все тесты, не имеющие отношения к воротам качества.

    Шум с фиксированным seed — не ``np.zeros`` и не случайный: даёт
    высокую яркость/контраст в ЛЮБОМ кропе кадра независимо от его
    размера и положения (в отличие, например, от плавного градиента,
    где узкий кроп у края мог бы случайно оказаться низкоконтрастным), и
    при этом воспроизводим между запусками тестов.
    """
    rng = np.random.RandomState(20260922)
    return rng.randint(0, 256, size=(size, size, 3)).astype(np.uint8)


def make_black_frame(size: int = 200) -> np.ndarray:
    """RGB uint8 кадр size x size, полностью чёрный.

    Имитирует фантомную детекцию issue #2749 (тень/забитая экспозиция в
    тёмной комнате). Живые цифры на Vision Pi 22.09.2026: mean 6.4-7.4 из
    255, контраст (p95-p5) 28-31 — здесь используется предельный случай
    0/0, который заведомо дальше за обоими порогами по умолчанию
    (``DEFAULT_MIN_CROP_MEAN=20``, ``DEFAULT_MIN_CROP_CONTRAST=25``) и не
    требует точной имитации шумового пола матрицы.
    """
    return np.zeros((size, size, 3), dtype=np.uint8)


def make_detection(
    cx: float = 0.5,
    cy: float = 0.5,
    w: float = 0.5,
    h: float = 0.5,
    confidence: float = 0.9,
    source_camera: str = 'main_camera',
) -> Dict[str, Any]:
    """Детекция VisionEvent-полей, как отдаёт ``vision_face_loader``."""
    return {
        'bbox_cx': cx,
        'bbox_cy': cy,
        'bbox_w': w,
        'bbox_h': h,
        'confidence': confidence,
        'source_camera': source_camera,
    }


def make_match(
    person_id: str = 'p1', name: str = '', is_new: bool = False,
    similarity: float = 0.9, encounter_count: int = 1,
) -> FaceMatch:
    return FaceMatch(
        person_id=person_id, name=name, similarity=similarity, is_new=is_new,
        encounter_count=encounter_count,
    )


# ============================================================================
# 1. Пустые детекции / нет кадра — треки стареют, хранилище не трогается
# ============================================================================

def test_empty_detections_ages_tracks_without_touching_store():
    tracker = FaceTracker(min_track_sec=10.0, min_face_px=10.0, max_gap_sec=1.0)
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store, tracker=tracker)
    frame = make_frame()

    # Стартуем трек крупным лицом.
    rec.process([make_detection(w=0.5, h=0.5)], frame, now=0.0)
    assert tracker.active_track_count() == 1

    # Пустые детекции при разрыве > max_gap_sec — трек обязан истечь.
    out = rec.process([], frame, now=2.0)
    assert out == []
    assert tracker.active_track_count() == 0
    assert store.record_encounter_calls == []


def test_none_image_ages_tracks_without_touching_store():
    tracker = FaceTracker(min_track_sec=10.0, min_face_px=10.0, max_gap_sec=1.0)
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store, tracker=tracker)
    frame = make_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    rec.process(dets, frame, now=0.0)
    assert tracker.active_track_count() == 1
    identify_calls_before = len(store.identify_calls)

    # image=None — тот же путь раннего выхода, что и пустые детекции.
    dets2 = [make_detection(w=0.5, h=0.5)]
    result = rec.process(dets2, None, now=2.0)
    assert result is dets2  # тот же список вернулся как есть, немутированный
    assert tracker.active_track_count() == 0
    assert len(store.identify_calls) == identify_calls_before, 'без кадра узнавание не запускается'
    assert store.record_encounter_calls == []


# ============================================================================
# 2. Покадровое узнавание: identify() да, record_encounter() нет
# ============================================================================

def test_per_frame_identification_calls_identify_not_record_encounter():
    embedder = FakeEmbedder()
    store = FakeStore()
    store.identify_return = make_match(person_id='denis-1', name='Денис', encounter_count=5)
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    out = rec.process(dets, frame, now=0.0)

    assert out[0]['embedding_id'] == 'denis-1'
    assert out[0]['display_name'] == 'Денис'
    assert json.loads(out[0]['attributes_json'])['track_id'] == 1
    assert len(store.identify_calls) == 1
    assert store.record_encounter_calls == [], (
        'запись в хранилище — событие уровня Встречи, а не кадра'
    )


def test_per_frame_no_match_leaves_fields_unset():
    embedder = FakeEmbedder()
    store = FakeStore()
    store.identify_return = None  # незнакомец / не узнан
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    out = rec.process(dets, frame, now=0.0)

    assert 'embedding_id' not in out[0]
    assert 'display_name' not in out[0]
    assert store.record_encounter_calls == []


# ============================================================================
# 3. Промоушн Встречи: запись ровно один раз, маркер ровно на одной детекции
# ============================================================================

def test_encounter_promotion_records_once_and_marks_one_detection():
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    embedder = FakeEmbedder()
    store = FakeStore()
    store.identify_return = None  # ещё не знаем, кто это, до Встречи
    store.record_encounter_return = make_match(
        person_id='new-person-1', name='', is_new=True, similarity=1.0, encounter_count=1
    )
    rec = FaceRecognizer(embedder=embedder, store=store, tracker=tracker)
    frame = make_frame()

    last_out: List[Dict[str, Any]] = []
    for t in (0.0, 0.5, 1.0):
        dets = [make_detection(w=0.5, h=0.5)]
        # Анфас: незнакомца по нефронтальной Встрече не пишут (ADR-0130 §10.4).
        dets[0]['landmarks'] = _landmarks()
        last_out = rec.process(dets, frame, now=t)

    assert len(store.record_encounter_calls) == 1

    marked = [d for d in last_out if 'encounter' in d.get('attributes_json', '')]
    assert len(marked) == 1
    payload = json.loads(marked[0]['attributes_json'])
    assert payload['encounter'] == 'start'
    assert payload['person_id'] == 'new-person-1'
    assert payload['track_id'] == 1
    assert payload['is_new'] is True

    assert rec.stats()['encounters_total'] == 1
    assert rec.stats()['new_people_total'] == 1


def test_holding_face_longer_does_not_produce_second_encounter_or_marker():
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    embedder = FakeEmbedder()
    store = FakeStore()
    store.identify_return = None
    store.record_encounter_return = make_match(person_id='p1', is_new=True)
    rec = FaceRecognizer(embedder=embedder, store=store, tracker=tracker)
    frame = make_frame()

    # Доводим трек до Встречи (анфас — иначе незнакомца не пишут, ADR-0130 §10.4).
    for t in (0.0, 0.5, 1.0):
        det = make_detection(w=0.5, h=0.5)
        det['landmarks'] = _landmarks()
        rec.process([det], frame, now=t)
    assert len(store.record_encounter_calls) == 1

    # Держим лицо в кадре ещё много кадров.
    for t in (1.5, 2.0, 2.5, 3.0, 3.5, 4.0):
        out = rec.process([make_detection(w=0.5, h=0.5)], frame, now=t)
        attrs = json.loads(out[0].get('attributes_json') or '{}')
        assert attrs.get('encounter') != 'start', 'второй маркер encounter=start недопустим'
        assert attrs.get('track_id') == 1

    assert len(store.record_encounter_calls) == 1, 'вторая запись Встречи недопустима'
    assert rec.stats()['encounters_total'] == 1


# ============================================================================
# 5. Лица мельче min_embed_px не эмбеддятся
# ============================================================================

def test_small_face_alone_never_reaches_embedder():
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store, min_embed_px=32.0)
    frame = make_frame()

    # face_px = min(0.05*200, 0.05*200) = 10 < 32
    dets = [make_detection(w=0.05, h=0.05)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [], 'эмбеддер вообще не должен вызываться'


def test_mixed_small_and_large_face_only_large_goes_to_embedder():
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store, min_embed_px=32.0)
    frame = make_frame()

    dets = [
        # face_px=10 — мелкое, отфильтровано бюджетом ДО геометрии/качества.
        make_detection(cx=0.1, w=0.05, h=0.05),
        # face_px=100 — крупное, но по центру кадра: с margin=0.4 запрошенный
        # прямоугольник (bw*1.8=0.9) не задевает границы 200x200 кадра,
        # поэтому геометрические ворота issue #2774 его не касаются — тест
        # проверяет именно бюджетный отбор, а не клампинг по краю.
        make_detection(cx=0.5, w=0.5, h=0.5),
    ]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [1], 'в ArcFace должен уйти только один кроп из двух'


# ============================================================================
# 6. Падение эмбеддера — не роняет ноду, детекции живы, счётчик растёт
# ============================================================================

def test_embedder_failure_is_swallowed_and_counted():
    embedder = FakeEmbedder(raise_exc=RuntimeError('HailoRT boom'))
    store = FakeStore()
    log = RecordingLog()
    rec = FaceRecognizer(embedder=embedder, store=store, log_fn=log)
    frame = make_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    out = rec.process(dets, frame, now=0.0)

    assert out is dets  # детекции продолжают публиковаться
    assert 'embedding_id' not in out[0]
    assert 'display_name' not in out[0]
    assert rec.stats()['embed_failures'] == 1
    assert store.identify_calls == []  # эмбеддинга нет — identify не вызывался
    assert log.has('error')

    # Второй сбой — счётчик растёт дальше, нода по-прежнему не падает.
    rec.process([make_detection(w=0.5, h=0.5)], frame, now=1.0)
    assert rec.stats()['embed_failures'] == 2


# ============================================================================
# 7. Встреча без эмбеддинга не пишется в хранилище
# ============================================================================

def test_encounter_without_embedding_does_not_record():
    # min_embed_px выше, чем размер лица, который всё же промоутит трекер:
    # трек становится Встречей по геометрии, а эмбеддинга у него нет.
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    embedder = FakeEmbedder()
    store = FakeStore()
    log = RecordingLog()
    rec = FaceRecognizer(embedder=embedder, store=store, tracker=tracker, min_embed_px=200.0, log_fn=log)
    frame = make_frame()  # 200x200 -> face_px=100 при w=h=0.5, ниже min_embed_px=200

    for t in (0.0, 0.5, 1.0):
        rec.process([make_detection(w=0.5, h=0.5)], frame, now=t)

    assert store.record_encounter_calls == [], 'без эмбеддинга запись — выдумка, недопустимо'
    assert rec.stats()['encounters_total'] == 1  # счётчик встреч растёт, но без записи
    assert log.has('warn')


# ============================================================================
# 8. Слияние с голосом (ADR-0123 §6)
# ============================================================================

def _prime_last_frame(
    rec: FaceRecognizer, store: FakeStore, person_ids: List[Optional[str]],
    now: float, frame=None,
) -> None:
    """Прогнать один кадр так, чтобы ``_last_frame_person_ids`` стал ``person_ids``.

    Каждой детекции соответствует один person_id (``None`` — не узнан).
    Хелпер настраивает ``store.identify`` через побочный список ответов.
    """
    frame = frame if frame is not None else make_frame()
    # cx=0.3/0.7, w=h=0.2: с margin=0.4 (по умолчанию) запрошенный
    # прямоугольник (0.2*1.8=0.36 по стороне) укладывается в кадр без
    # клампа по краю (issue #2774 ворота геометрии этого не касаются) —
    # раньше здесь было w=h=0.5 с cx от 0.1, что при 2+ лицах неизбежно
    # упиралось в границу кадра и давало coverage < DEFAULT_MIN_CROP_
    # COVERAGE. face_px = 0.2*200 = 40 >= DEFAULT_MIN_EMBED_PX (32).
    dets = [make_detection(cx=0.3 + 0.4 * i, w=0.2, h=0.2) for i in range(len(person_ids))]
    answers = iter(
        make_match(person_id=pid) if pid is not None else None for pid in person_ids
    )
    original_identify = store.identify

    def fake_identify(embedding):
        store.identify_calls.append(embedding)
        return next(answers)

    store.identify = fake_identify  # type: ignore[method-assign]
    rec.process(dets, frame, now=now)
    store.identify = original_identify  # type: ignore[method-assign]


def _speaking_landmarks(cx: float, cy: float, mouth_half: float) -> List[float]:
    """5 точек лица (глаза, нос, углы рта), normalized: глаза на 0.08 друг от друга, рот шириной 2*mouth_half."""
    return [
        cx - 0.04, cy - 0.03, cx + 0.04, cy - 0.03, cx, cy,
        cx - mouth_half, cy + 0.04, cx + mouth_half, cy + 0.04,
    ]


#: Ширина половины рта по кадрам: говорит — гуляет на десятки процентов; фото — стоит (issue #4357).
SPEAKING_MOUTH = (0.025, 0.035, 0.028, 0.038, 0.026, 0.034)
PHOTO_MOUTH = (0.030,) * 6


def _speak_window(rec: FaceRecognizer, store: FakeStore, person_id: Optional[str], t0: float,
                  mouth=SPEAKING_MOUTH, landmarks: bool = True) -> float:
    """Окно фразы: кадры раз в 0.5 с, одно лицо ``person_id`` с ртом ``mouth``; вернуть время конца окна."""
    frame = make_frame()
    original_identify = store.identify

    def fake_identify(embedding):
        store.identify_calls.append(embedding)
        return make_match(person_id=person_id) if person_id is not None else None

    if person_id is not None:
        store.seen_person_ids.add(person_id)
    store.identify = fake_identify  # type: ignore[method-assign]
    ts = t0
    for half in mouth:
        det = make_detection(cx=0.5, w=0.2, h=0.2)
        det['landmarks'] = _speaking_landmarks(0.5, 0.5, half) if landmarks else None
        rec.process([det], frame, now=ts)
        ts += 0.5
    store.identify = original_identify  # type: ignore[method-assign]
    return ts


def test_voice_merge_speaking_face_attaches_name_after_three_phrases():
    """Issue #4357: одно лицо всё окно, рот двигался, три фразы подряд — только тогда имя."""
    tracker = FaceTracker(min_track_sec=1000.0)  # промоушн не мешает тесту
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_window_sec=6.0)

    results = []
    for t0 in (10.0, 20.0, 30.0):
        end = _speak_window(rec, store, 'p1', t0)
        results.append(rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end))

    assert results == [None, None, 'p1']
    assert store.attach_name_calls == [('p1', 'Денис', 'spk-1')]
    assert rec.stats()['voice_merge_pending'] == 2


def test_voice_merge_photo_with_still_mouth_never_gets_name():
    """Живой случай 04.11 (#4357): фото на кресле — единственное лицо, голос Дэнчика рядом. Рот фото не меняется —
    имя не привязывается, сколько бы фраз ни прозвучало."""
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    log = RecordingLog()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, log_fn=log)

    for t0 in (10.0, 20.0, 30.0, 40.0, 50.0):
        end = _speak_window(rec, store, '566331d3', t0, mouth=PHOTO_MOUTH)
        assert rec.note_voice_identification(speaker_id='1ae4b0ac', name='Дэнчик', now=end) is None

    assert store.attach_name_calls == []
    assert rec.stats()['voice_merge_skip_not_speaking'] == 5
    assert log.has('info', 'лицо не говорило')


def test_voice_merge_without_mouth_landmarks_is_no_evidence():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_confirmations=1)

    end = _speak_window(rec, store, 'p1', 10.0, landmarks=False)

    assert rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end) is None
    assert store.attach_name_calls == []
    assert rec.stats()['voice_merge_skip_not_speaking'] == 1


def test_voice_merge_same_window_counts_once():
    """Два результата голоса в одном окне — одно доказательство, а не два."""
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_confirmations=2)

    end = _speak_window(rec, store, 'p1', 10.0)
    assert rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end) is None
    assert rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end + 0.1) is None
    end = _speak_window(rec, store, 'p1', 20.0)

    assert rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end) == 'p1'


def test_voice_merge_other_face_resets_confirmations():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_confirmations=2)

    for t0, pid in ((10.0, 'p1'), (20.0, 'p2'), (30.0, 'p1')):
        end = _speak_window(rec, store, pid, t0)
        assert rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end) is None

    assert store.attach_name_calls == []


def test_voice_merge_two_people_in_turns_within_window_no_merge():
    """В каждом кадре одно лицо, но в окне фразы их было двое по очереди — это не «одно лицо»."""
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_confirmations=1)

    _speak_window(rec, store, 'p1', 10.0)
    end = _speak_window(rec, store, 'p2', 13.0)

    assert rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end - 0.5) is None
    assert rec.stats()['voice_merge_skip_multi_face'] == 1


def test_voice_merge_does_not_overwrite_other_name():
    """Шифу переименовал фото в «Литвин» (speaker_id снят) — голос Дэнчика имя не перетирает (#4357)."""
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    store.binding_map = {'566331d3': ('Литвин', None)}
    log = RecordingLog()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, log_fn=log,
                         voice_merge_confirmations=1)

    end = _speak_window(rec, store, '566331d3', 10.0)

    assert rec.note_voice_identification(speaker_id='1ae4b0ac', name='Дэнчик', now=end) is None
    assert store.attach_name_calls == []
    assert rec.stats()['voice_merge_skip_named_other'] == 1
    assert log.has('warn', 'не перетираю')


#: Рты по замеру #4538: фото — разброс ≈0.026 (≤ 0.042), живое лицо — ≈0.075 (как окно «Иван», 0.076).
PHOTO_LIKE_MOUTH = tuple(r / 25 for r in (0.75, 0.76, 0.77, 0.78, 0.75, 0.77))
LIVE_MOUTH = tuple(r / 25 for r in (0.70, 0.77, 0.83, 0.88, 0.80, 0.80))


def _register_rec(store: FakeStore, **kw) -> FaceRecognizer:
    return FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=FaceTracker(min_track_sec=1000.0), **kw)


def test_voice_merge_register_phrase_binds_on_first_confirmation():
    """Issue #4538: фраза регистрации + одно говорящее лицо — имя с первого раза."""
    store = FakeStore()
    rec = _register_rec(store)
    end = _speak_window(rec, store, 'p1', 10.0, mouth=LIVE_MOUTH)

    assert rec.note_voice_identification(speaker_id='spk-1', name='Иван', now=end, self_introduced=True) == 'p1'
    assert store.attach_name_calls == [('p1', 'Иван', 'spk-1')]


def test_voice_merge_register_phrase_with_photo_mouth_does_not_bind():
    store = FakeStore()
    rec = _register_rec(store)
    end = _speak_window(rec, store, 'p1', 10.0, mouth=PHOTO_LIKE_MOUTH)

    assert rec.note_voice_identification(speaker_id='spk-1', name='Иван', now=end, self_introduced=True) is None
    assert store.attach_name_calls == []
    assert rec.stats()['voice_merge_skip_not_speaking'] == 1


def test_voice_merge_register_phrase_with_two_faces_does_not_bind():
    store = FakeStore()
    rec = _register_rec(store)
    _speak_window(rec, store, 'p1', 10.0, mouth=LIVE_MOUTH)
    end = _speak_window(rec, store, 'p2', 13.0, mouth=LIVE_MOUTH)

    assert rec.note_voice_identification(
        speaker_id='spk-1', name='Иван', now=end - 0.5, self_introduced=True) is None
    assert store.attach_name_calls == []
    assert rec.stats()['voice_merge_skip_multi_face'] == 1


def test_voice_merge_ordinary_recognition_still_needs_three_confirmations():
    store = FakeStore()
    rec = _register_rec(store)
    results = []
    for t0 in (10.0, 20.0, 30.0):
        end = _speak_window(rec, store, 'p1', t0, mouth=LIVE_MOUTH)
        results.append(rec.note_voice_identification(speaker_id='spk-1', name='Иван', now=end))

    assert results == [None, None, 'p1']


def test_voice_merge_register_phrase_does_not_overwrite_other_name():
    store = FakeStore()
    store.binding_map = {'566331d3': ('Литвин', None)}
    rec = _register_rec(store)
    end = _speak_window(rec, store, '566331d3', 10.0, mouth=LIVE_MOUTH)

    assert rec.note_voice_identification(speaker_id='1ae4b0ac', name='Иван', now=end, self_introduced=True) is None
    assert store.attach_name_calls == []
    assert rec.stats()['voice_merge_skip_named_other'] == 1


def test_voice_merge_same_name_same_voice_is_allowed():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    store.binding_map = {'p1': ('денис', 'spk-1')}
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_confirmations=1)

    end = _speak_window(rec, store, 'p1', 10.0)

    assert rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end) == 'p1'


def test_voice_merge_two_faces_in_frame_no_merge():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    _prime_last_frame(rec, store, ['p1', 'p2'], now=10.0)

    result = rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=11.0)

    assert result is None
    assert store.attach_name_calls == []


def test_voice_merge_zero_faces_no_merge():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    rec.process([], make_frame(), now=10.0)

    result = rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=11.0)

    assert result is None
    assert store.attach_name_calls == []


def test_voice_merge_stale_frame_no_merge():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_window_sec=6.0)

    _prime_last_frame(rec, store, ['p1'], now=10.0)

    # 100с спустя — кадр давно устарел (окно 6с).
    result = rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=110.0)

    assert result is None
    assert store.attach_name_calls == []


def test_voice_merge_empty_speaker_id_no_merge():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    _prime_last_frame(rec, store, ['p1'], now=10.0)

    result = rec.note_voice_identification(speaker_id='', name='Денис', now=11.0)

    assert result is None
    assert store.attach_name_calls == []


def test_voice_merge_speaker_bound_to_different_person_no_merge_and_warns():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    store.find_by_speaker_map = {'spk-1': 'other-person'}
    log = RecordingLog()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, log_fn=log,
                         voice_merge_confirmations=1)

    end = _speak_window(rec, store, 'p1', 10.0)

    result = rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end)

    assert result is None
    assert store.attach_name_calls == []
    assert log.has('warn')


# ============================================================================
# 8a. Голос без имени (ADR-0164 §4.2, #3781): то же доказательство, лицу - только связь
# ============================================================================


class GalleryStore(face_store_mod.FaceStore):
    """Настоящая галерея: связь с голосом без имени ложится в саму запись. Лишнее - только то, что ведёт
    ``_speak_window``."""

    def __init__(self, root: Path) -> None:
        super().__init__(root=str(root), mode='workshop')
        self.identify_calls: List[Any] = []
        self.seen_person_ids: set = set()

    def meet(self, face: int) -> str:
        embedding = np.zeros(8, dtype=np.float32)
        embedding[face] = 1.0
        return self.record_encounter(embedding).person_id

    def record(self, person_id: str) -> Dict[str, Any]:
        return next(p for p in self.people() if p['person_id'] == person_id)


def _namer_knowing(*speaker_ids: str) -> Any:
    """Неймер, которому голос прислал список своих профилей; остальные голоса - удалены."""
    namer = type(face_recognition_mod.NO_NAMER)()
    namer.voices = type(namer.voices)()
    speakers = [{'speaker_id': speaker_id, 'epithet': None} for speaker_id in speaker_ids]
    assert namer.voices.feed(json.dumps({'version': 1, 'speakers': speakers})) == ''
    return namer


def _say(rec: FaceRecognizer, store: Any, person_id: str, phrases: int, *, t0: float, speaker_id: str = 'spk-1',
         name: str = '', mouth=SPEAKING_MOUTH) -> List[Optional[str]]:
    """``phrases`` фраз голоса ``speaker_id`` подряд, в кадре одно лицо; ответ распознавателя на каждую."""
    out = []
    for i in range(phrases):
        end = _speak_window(rec, store, person_id, t0 + 10.0 * i, mouth=mouth)
        out.append(rec.note_voice_identification(speaker_id=speaker_id, name=name, now=end))
    return out


def test_unnamed_voice_links_after_three_phrases_and_the_face_stays_unnamed(tmp_path):
    store, log = GalleryStore(tmp_path), RecordingLog()
    face = store.meet(0)
    rec = _register_rec(store, log_fn=log)

    assert _say(rec, store, face, 3, t0=10.0) == [None, None, face]

    record = store.record(face)
    assert (record['name'], record['speaker_id'], record['unnamed_voice']) == (None, None, 'spk-1')
    assert log.has('info', f'🔗 Лицо {face[:8]} и голос spk-1 без имени — один человек')
    assert log.has('info', f'голос spk-1 без имени и лицо {face[:8]}: ждём ещё фраз')

    assert _say(rec, store, face, 3, t0=100.0) == [None, None, None], 'связь уже есть - второй раз не пишем'
    assert rec.stats()['voice_merges_total'] == 1


def test_unnamed_voice_does_not_link_to_a_silent_face(tmp_path):
    store, log = GalleryStore(tmp_path), RecordingLog()
    photo = store.meet(0)
    rec = _register_rec(store, log_fn=log)

    assert _say(rec, store, photo, 5, t0=10.0, mouth=PHOTO_MOUTH) == [None] * 5

    assert store.record(photo)['unnamed_voice'] is None
    assert log.has('info', 'лицо не говорило')


def test_name_given_later_makes_the_link_full(tmp_path):
    """Человек представился: имя пришло тем же голосом, связь с безымянным становится полной."""
    store = GalleryStore(tmp_path)
    face = store.meet(0)
    rec = _register_rec(store)
    _say(rec, store, face, 3, t0=10.0)

    assert _say(rec, store, face, 3, t0=100.0, name='Иван')[-1] == face

    record = store.record(face)
    assert (record['name'], record['speaker_id'], record['unnamed_voice']) == ('Иван', 'spk-1', None)


def test_unnamed_voice_follows_the_last_proof(tmp_path):
    store = GalleryStore(tmp_path)
    first, second = store.meet(0), store.meet(1)
    rec = _register_rec(store)
    _say(rec, store, first, 3, t0=10.0)

    assert _say(rec, store, second, 3, t0=100.0)[-1] == second

    assert store.record(first)['unnamed_voice'] is None and store.record(second)['unnamed_voice'] == 'spk-1'


def test_unnamed_voice_does_not_push_out_a_living_voice(tmp_path):
    store, log = GalleryStore(tmp_path), RecordingLog()
    face = store.meet(0)
    store.attach_name(face, 'Иван', speaker_id='spk-ivan')
    rec = _register_rec(store, log_fn=log, namer=_namer_knowing('spk-ivan', 'spk-1'))

    assert _say(rec, store, face, 3, t0=10.0) == [None] * 3

    assert store.record(face)['unnamed_voice'] is None
    assert rec.stats()['voice_merge_skip_named_other'] == 1
    assert log.has('warn', 'голос spk-1 без имени не связываю')


def test_deleted_voice_does_not_hold_the_face(tmp_path):
    """Профиль «Иван» удалён («забудь меня»), человек говорит снова: лицо связывается с его новым голосом."""
    store = GalleryStore(tmp_path)
    face = store.meet(0)
    store.attach_name(face, 'Иван', speaker_id='spk-ivan')
    rec = _register_rec(store, namer=_namer_knowing('spk-1'))

    assert _say(rec, store, face, 3, t0=10.0)[-1] == face
    assert store.record(face)['unnamed_voice'] == 'spk-1'
    assert _say(rec, store, face, 3, t0=100.0, name='Иван')[-1] == face

    record = store.record(face)
    assert (record['name'], record['speaker_id'], record['unnamed_voice']) == ('Иван', 'spk-1', None)


@pytest.mark.parametrize('name, face, deleted, refused', [
    # Голос с именем.
    ('Иван', {}, (), False),
    ('Иван', {'name': 'иван', 'speaker_id': 'spk-1'}, (), False),
    ('Иван', {'name': 'Литвин'}, (), True),
    ('Иван', {'name': 'Литвин', 'speaker_id': 'spk-2'}, ('spk-2',), True),
    ('Иван', {'name': 'Иван', 'speaker_id': 'spk-2'}, (), True),
    ('Иван', {'name': 'Иван', 'speaker_id': 'spk-2'}, ('spk-2',), False),
    ('Иван', {'unnamed_voice': 'spk-2'}, (), False),
    # Голос без имени.
    ('', {}, (), False),
    ('', {'name': 'Литвин'}, (), False),
    ('', {'name': 'Иван', 'speaker_id': 'spk-1'}, (), False),
    ('', {'name': 'Иван', 'speaker_id': 'spk-2'}, (), True),
    ('', {'name': 'Иван', 'speaker_id': 'spk-2'}, ('spk-2',), False),
    ('', {'unnamed_voice': 'spk-1'}, (), False),
    ('', {'unnamed_voice': 'spk-2'}, (), True),
    ('', {'unnamed_voice': 'spk-2'}, ('spk-2',), False),
])
def test_whose_voice_the_face_already_has(name, face, deleted, refused):
    store = FakeStore()
    store.people = lambda: [{'person_id': 'p1', **face}]  # type: ignore[method-assign]

    veto = binding_mod.store_veto(store, 'p1', 'spk-1', name, gone=lambda voice: voice in deleted)

    assert (veto is not None) == refused
    assert veto is None or veto[0] == binding_mod.NAMED_OTHER


@pytest.mark.parametrize('name', ['Иван', ''])
def test_voice_of_another_face_and_a_missing_record_are_refused(name):
    store = FakeStore()
    alive = {'gone': lambda voice: False}
    assert binding_mod.store_veto(store, 'p1', 'spk-1', name, **alive)[0] == binding_mod.NAMED_OTHER, 'записи нет'
    store.find_by_speaker_map = {'spk-1': 'p2'}
    assert binding_mod.store_veto(store, 'p1', 'spk-1', name, **alive)[0] == binding_mod.CONFLICT


# ============================================================================
# 8b. Причины пропуска слияния — issue #2748 («слияний=0» само по себе не
#     говорит, ПОЧЕМУ). Каждый ранний return из note_voice_identification()
#     обязан инкрементировать СВОЙ, отдельный счётчик в stats().
# ============================================================================


def test_voice_merge_skip_counted_as_multi_face():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)
    _prime_last_frame(rec, store, ['p1', 'p2'], now=10.0)

    rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=11.0)

    s = rec.stats()
    assert s['voice_merge_skip_multi_face'] == 1
    assert s['voice_merge_skip_no_face'] == 0
    assert s['voice_merge_skip_stale'] == 0
    assert s['voice_merge_skip_conflict'] == 0


def test_voice_merge_skip_counted_as_no_face():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)
    rec.process([], make_frame(), now=10.0)

    rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=11.0)

    s = rec.stats()
    assert s['voice_merge_skip_no_face'] == 1
    assert s['voice_merge_skip_multi_face'] == 0


def test_voice_merge_skip_counted_as_stale():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_window_sec=6.0)
    _prime_last_frame(rec, store, ['p1'], now=10.0)

    rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=110.0)

    s = rec.stats()
    assert s['voice_merge_skip_stale'] == 1
    assert s['voice_merge_skip_no_face'] == 0


def test_voice_merge_skip_counted_as_conflict():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    store.find_by_speaker_map = {'spk-1': 'other-person'}
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_confirmations=1)
    end = _speak_window(rec, store, 'p1', 10.0)

    rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end)

    s = rec.stats()
    assert s['voice_merge_skip_conflict'] == 1


def test_voice_merge_skip_counters_accumulate_across_calls():
    """Несколько пропусков ПОДРЯД суммируются, а не перезаписываются —
    иначе periodic-сводка (раз в 60с) видела бы только последнюю причину."""
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    rec.process([], make_frame(), now=10.0)
    rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=11.0)
    rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=11.5)

    assert rec.stats()['voice_merge_skip_no_face'] == 2


def test_successful_merge_does_not_touch_skip_counters():
    tracker = FaceTracker(min_track_sec=1000.0)
    store = FakeStore()
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker, voice_merge_window_sec=6.0,
                         voice_merge_confirmations=1)
    end = _speak_window(rec, store, 'p1', 10.0)

    result = rec.note_voice_identification(speaker_id='spk-1', name='Денис', now=end)

    assert result == 'p1'
    s = rec.stats()
    assert s['voice_merges_total'] == 1
    assert s['voice_merge_skip_no_face'] == 0
    assert s['voice_merge_skip_multi_face'] == 0
    assert s['voice_merge_skip_stale'] == 0
    assert s['voice_merge_skip_conflict'] == 0


# ============================================================================
# 9. stats() — форма и устойчивость к падению store.stats()
# ============================================================================

def test_stats_shape():
    store = FakeStore()
    store.stats_return = {'mode': 'workshop', 'people': 3}
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store)

    s = rec.stats()

    expected_keys = {
        'encounters_total', 'recognized_total', 'new_people_total',
        'voice_merges_total', 'embed_failures', 'active_tracks', 'store',
    }
    assert expected_keys <= set(s.keys())
    assert s['store'] == {'mode': 'workshop', 'people': 3}
    assert s['encounters_total'] == 0
    assert s['embed_failures'] == 0


def test_stats_survives_store_stats_exception():
    store = FakeStore()
    store.stats_raises = True
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store)

    s = rec.stats()  # не должно бросить исключение наружу

    assert s['store'] == {}
    assert 'active_tracks' in s


# ============================================================================
# 10. Ворота качества кропа (issue #2749)
# ============================================================================
#
# Контекст: на живом Vision Pi 22.09.2026 RetinaFace полчаса детектировал
# тень в тёмной комнате (confidence/размер бокса в норме, сам кроп
# почти чёрный) — ArcFace на таком входе стабильно отдавал один и тот же
# вырожденный эмбеддинг, и в базу легла запись из 130 "встреч" с попарной
# близостью эмбеддингов 0.90+ (настоящий человек в той же базе — 0.17-0.81).
# Ворота ``face_quality.judge`` ловят это ДО эмбеддера, на живом numpy-массиве
# кропа, не трогая границу ``FaceStore`` (ADR-0123 §5).

def test_black_crop_rejected_before_embedder():
    pytest.importorskip('cv2')  # без cv2 пиксельные ворота открыты (degraded)
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_black_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [], 'почти чёрный кроп не должен доезжать до ArcFace'
    assert rec.stats()['crop_rejected_total'] == 1


def test_normal_crop_not_rejected_by_quality_gate():
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()  # шумный кадр — по умолчанию проходит ворота

    dets = [make_detection(w=0.5, h=0.5)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [1], 'годный кроп обязан дойти до ArcFace'
    assert rec.stats()['crop_rejected_total'] == 0


def test_phantom_shadow_track_never_records_encounter():
    """Прямое воспроизведение issue #2749: трек промоутится геометрией
    (Встреча состоялась по правилам ADR-0123 §3), но ни один кроп трека
    не проходит ворота качества -> эмбеддинга у Встречи нет -> запись в
    FaceStore не создаётся ("выдумка не доезжает до Личности").
    """
    pytest.importorskip('cv2')  # без cv2 пиксельные ворота открыты (degraded)
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    embedder = FakeEmbedder()
    store = FakeStore()
    log = RecordingLog()
    rec = FaceRecognizer(embedder=embedder, store=store, tracker=tracker, log_fn=log)
    frame = make_black_frame()

    for t in (0.0, 0.5, 1.0):
        rec.process([make_detection(w=0.5, h=0.5)], frame, now=t)

    assert store.record_encounter_calls == [], (
        'фантом issue #2749: почти чёрный кроп не должен родить запись в базе'
    )
    assert rec.stats()['encounters_total'] == 1, 'трек всё же промоутнулся геометрией'
    assert rec.stats()['crop_rejected_total'] >= 1
    assert log.has('warn')


def test_crop_rejected_total_accumulates_across_frames():
    pytest.importorskip('cv2')  # без cv2 пиксельные ворота открыты (degraded)
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_black_frame()

    for t in (0.0, 0.5, 1.0):
        rec.process([make_detection(w=0.5, h=0.5)], frame, now=t)

    assert rec.stats()['crop_rejected_total'] == 3


def test_crop_quality_thresholds_are_configurable_not_hardcoded():
    """Пороги — параметры конструктора (issue #2749), а не константа в
    коде: выставив их в 0, даже чёрный кроп обязан пройти ворота.

    ``min_sharpness=0.0`` обязателен здесь наравне с mean/contrast: чёрный
    кадр даёт sharpness=0.0 (variance-of-Laplacian константы — ноль), и
    без явного отключения ворота резкости (issue #2774) отбраковали бы
    этот кроп по ДРУГОЙ причине, даже когда яркость/контраст открыты.
    """
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(
        embedder=embedder, store=store,
        min_crop_mean=0.0, min_crop_contrast=0.0, min_sharpness=0.0,
    )
    frame = make_black_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [1], 'при всех порогах=0 ворота открыты'
    assert rec.stats()['crop_rejected_total'] == 0


def test_black_crop_rejected_reason_is_dark():
    """Причина отказа чёрного кропа — 'dark' (mean ниже порога), не другая."""
    pytest.importorskip('cv2')  # без cv2 пиксельные ворота открыты (degraded)
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_black_frame()

    rec.process([make_detection(w=0.5, h=0.5)], frame, now=0.0)

    reasons = rec.stats()['crop_rejected_by_reason']
    assert reasons['dark'] == 1
    assert reasons['flat'] == 0
    assert reasons['clipped_coverage'] == 0
    assert reasons['clipped_top'] == 0
    assert reasons['blurry'] == 0


# ============================================================================
# 11. Ворота геометрии клампа (issue #2774): обрезанный краем кадра кроп
# ============================================================================
#
# Живой пример: запись b49470e1-..., встреча №19 — бокс упёрся в верхний
# край кадра, crop_face честно склампил его к границе и отдал кроп с
# подбородком/ртом/шеей, но без единого глаза. Яркость/контраст у такого
# кропа в норме — старые ворота issue #2749 его пропускали. Новые ворота
# считают долю запрошенного (bbox+margin) прямоугольника, реально
# попавшую в кадр, ДО вызова crop_face — по формуле из его докстринга.

def test_top_clipped_crop_rejected_as_clipped():
    """Лицо у самого верхнего края кадра: запрошенный прямоугольник
    обрубается сверху сильнее DEFAULT_MAX_TOP_CLIP_FRAC — кроп
    отбраковывается ДО эмбеддера, причина 'clipped'.
    """
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()  # шумный — будь кроп геометрически цел, прошёл бы

    # cy=0.05, h=0.3, margin=0.4 -> exp_h=0.54, запрошенный top = cy-exp_h/2
    # = 0.05-0.27 = -0.22 (22% высоты кадра выше границы) -> верх срезан
    # намного сильнее DEFAULT_MAX_TOP_CLIP_FRAC=0.05.
    dets = [make_detection(cx=0.5, cy=0.05, w=0.3, h=0.3)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [], 'кроп, обрубленный сверху, не должен доезжать до ArcFace'
    s = rec.stats()
    assert s['crop_rejected_total'] == 1
    assert s['crop_rejected_by_reason']['clipped_top'] == 1
    assert s['crop_rejected_by_reason']['dark'] == 0


def test_side_clipped_low_coverage_crop_rejected_as_clipped():
    """Лицо у самого края кадра сбоку: общее покрытие (coverage) запроса
    падает ниже DEFAULT_MIN_CROP_COVERAGE, даже если верх не тронут.
    """
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()

    # cx=0.95, w=0.3, margin=0.4 -> exp_w=0.54, правая граница запроса
    # 0.95+0.27=1.22 — далеко за кадром, coverage << 0.85.
    dets = [make_detection(cx=0.95, cy=0.5, w=0.3, h=0.3)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [], 'кроп с низким покрытием не должен доезжать до ArcFace'
    assert rec.stats()['crop_rejected_by_reason']['clipped_coverage'] == 1


def test_fully_visible_face_not_rejected_by_geometry_gate():
    """Контроль: лицо по центру кадра ворота геометрии не трогают."""
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()

    dets = [make_detection(cx=0.5, cy=0.5, w=0.3, h=0.3)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [1]
    r = rec.stats()['crop_rejected_by_reason']
    assert r['clipped_coverage'] == 0 and r['clipped_top'] == 0


# Issue #4544: лицо у края кадра, но глаза в кадре по точкам RetinaFace.
# Порядок точек: глаза, нос, углы рта (10 чисел, normalized).
LM_INSIDE = [0.45, 0.04, 0.55, 0.04, 0.50, 0.08, 0.46, 0.12, 0.54, 0.12]
LM_EYES_ABOVE_FRAME = [0.45, -0.02, 0.55, -0.02, 0.50, 0.04, 0.46, 0.08, 0.54, 0.08]


def _edge_det(landmarks=None, cx=0.5, cy=0.05):
    det = make_detection(cx=cx, cy=cy, w=0.3, h=0.3)
    if landmarks is not None:
        det['landmarks'] = landmarks
    return det


def test_top_edge_face_with_landmarks_inside_frame_kept_4544():
    embedder = FakeEmbedder()
    rec = FaceRecognizer(embedder=embedder, store=FakeStore())
    rec.process([_edge_det(LM_INSIDE)], make_frame(), now=0.0)

    assert embedder.embed_calls == [1], 'глаза в кадре: кроп не отбракован, эмбеддинг считается'
    s = rec.stats()
    assert s['crop_rejected_total'] == 0
    assert s['crop_kept_by_landmarks'] == 1


def test_top_edge_face_without_landmarks_rejected_clipped_top_4544():
    embedder = FakeEmbedder()
    rec = FaceRecognizer(embedder=embedder, store=FakeStore())
    rec.process([_edge_det()], make_frame(), now=0.0)

    assert embedder.embed_calls == []
    s = rec.stats()
    assert s['crop_rejected_by_reason']['clipped_top'] == 1
    assert s['crop_kept_by_landmarks'] == 0


def test_top_edge_face_with_eyes_above_frame_rejected_clipped_top_4544():
    embedder = FakeEmbedder()
    rec = FaceRecognizer(embedder=embedder, store=FakeStore())
    rec.process([_edge_det(LM_EYES_ABOVE_FRAME)], make_frame(), now=0.0)

    assert embedder.embed_calls == []
    s = rec.stats()
    assert s['crop_rejected_by_reason']['clipped_top'] == 1
    assert s['crop_kept_by_landmarks'] == 0


def test_top_edge_face_with_degenerate_landmarks_rejected_clipped_top_4544():
    embedder = FakeEmbedder()
    rec = FaceRecognizer(embedder=embedder, store=FakeStore())
    rec.process([_edge_det([0.5, 0.1] * 5)], make_frame(), now=0.0)

    assert embedder.embed_calls == [], 'совпадающие точки не доказывают наличие глаз в кропе'
    s = rec.stats()
    assert s['crop_rejected_by_reason']['clipped_top'] == 1
    assert s['crop_kept_by_landmarks'] == 0


def test_low_coverage_without_landmarks_rejected_clipped_coverage_4544():
    embedder = FakeEmbedder()
    rec = FaceRecognizer(embedder=embedder, store=FakeStore())
    rec.process([_edge_det(cx=0.95, cy=0.5)], make_frame(), now=0.0)

    assert embedder.embed_calls == []
    r = rec.stats()['crop_rejected_by_reason']
    assert r['clipped_coverage'] == 1 and r['clipped_top'] == 0


def test_crop_geometry_thresholds_are_configurable():
    """min_crop_coverage/max_top_clip_frac — параметры конструктора, не
    константы: ослабив их до предела, даже сильно обрубленный сверху
    кроп обязан пройти ворота геометрии.
    """
    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(
        embedder=embedder, store=store,
        min_crop_coverage=0.0, max_top_clip_frac=1.0,
    )
    frame = make_frame()

    dets = [make_detection(cx=0.5, cy=0.05, w=0.3, h=0.3)]
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [1], 'при min_crop_coverage=0/max_top_clip_frac=1 ворота открыты'
    r = rec.stats()['crop_rejected_by_reason']
    assert r['clipped_coverage'] == 0 and r['clipped_top'] == 0


# ============================================================================
# 12. Выравнивание по точкам лица (issue #2773)
# ============================================================================
#
# ``face_recognition_mod.align_face`` здесь подменена: проверяется, что с её
# ответом делает узнавание. Сама функция — ``test_face_embedding.py``, она же
# на кадре с воротами качества — ``test_face_quality.py``.

def test_landmarks_present_embedder_gets_aligned_crop_store_gets_plain_crop(monkeypatch):
    """Контракт issue #2773/#2774: при наличии landmarks эмбеддер получает
    выровненный кроп (то, что вернула align_face), а FaceStore/снимок
    встречи — обычный прямоугольный кроп crop_face, НЕ выровненный квадрат.
    """
    aligned_sentinel = make_frame(size=112)  # пёстрый: ворота качества его пропускают

    def fake_align_face(frame_rgb, landmarks, *, output_size=112):
        assert landmarks == _landmarks()
        return aligned_sentinel

    monkeypatch.setattr(face_recognition_mod, 'align_face', fake_align_face)

    received_crops: List[Any] = []

    class RecordingEmbedder(FakeEmbedder):
        def embed(self, crops):
            received_crops.extend(crops)
            return super().embed(crops)

    encode_jpeg_calls: List[Any] = []
    real_encode_jpeg = face_recognition_mod.encode_jpeg

    def recording_encode_jpeg(rgb, quality=85):
        encode_jpeg_calls.append(rgb)
        return real_encode_jpeg(rgb, quality=quality)

    monkeypatch.setattr(face_recognition_mod, 'encode_jpeg', recording_encode_jpeg)

    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    embedder = RecordingEmbedder()
    store = FakeStore()
    store.record_encounter_return = make_match(person_id='p1', is_new=True)
    rec = FaceRecognizer(embedder=embedder, store=store, tracker=tracker)
    frame = make_frame()

    for t in (0.0, 0.5, 1.0):
        dets = [make_detection(w=0.5, h=0.5)]
        # Анфас: незнакомца по нефронтальной Встрече не пишут (ADR-0130 §10.4).
        dets[0]['landmarks'] = _landmarks()
        rec.process(dets, frame, now=t)

    # Эмбеддер видел ИМЕННО выровненный кроп — не обычный crop_face.
    assert any(np.array_equal(c, aligned_sentinel) for c in received_crops if c is not None)

    # Снимок встречи (JPEG для FaceStore) получил ДРУГОЙ массив — не
    # aligned_sentinel, то есть прошёл через crop_face, а не через
    # align_face.
    assert store.record_encounter_calls, 'встреча обязана была записаться'
    assert encode_jpeg_calls, 'снимок встречи обязан был закодироваться'
    for snap_input in encode_jpeg_calls:
        assert not np.array_equal(snap_input, aligned_sentinel), (
            'снимок встречи не должен быть выровненным 112x112 квадратом '
            'эмбеддера (ADR-0123 §8) — только человекочитаемый crop_face'
        )

    s = rec.stats()
    assert s['align_used_total'] >= 1
    assert s['align_fallback_total'] == 0


def test_landmarks_none_falls_back_to_crop_face_and_counts_metric(monkeypatch):
    """Контракт: landmarks=None -> фолбек на crop_face, виден в метрике
    align_fallback_total (не в align_used_total).
    """
    calls = {'count': 0}

    def fake_align_face(frame_rgb, landmarks, *, output_size=112):
        calls['count'] += 1
        return np.zeros((112, 112, 3), dtype=np.uint8)

    monkeypatch.setattr(face_recognition_mod, 'align_face', fake_align_face)

    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    assert dets[0].get('landmarks') is None
    rec.process(dets, frame, now=0.0)

    assert calls['count'] == 0, 'align_face не должна вызываться без landmarks'
    assert embedder.embed_calls == [1], 'фолбек на crop_face всё равно должен дойти до ArcFace'
    s = rec.stats()
    assert s['align_fallback_total'] == 1
    assert s['align_used_total'] == 0


def test_align_face_returning_none_falls_back_and_counts(monkeypatch):
    """Контракт: align_face(...) -> None (битые точки/cv2 нет) -> фолбек,
    не исключение, не пустой кроп.
    """
    monkeypatch.setattr(face_recognition_mod, 'align_face', lambda frame_rgb, landmarks, **kw: None)

    embedder = FakeEmbedder()
    store = FakeStore()
    rec = FaceRecognizer(embedder=embedder, store=store)
    frame = make_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    dets[0]['landmarks'] = [0.1] * 10
    rec.process(dets, frame, now=0.0)

    assert embedder.embed_calls == [1]
    assert rec.stats()['align_fallback_total'] == 1


def test_align_face_exception_is_swallowed_and_falls_back(monkeypatch):
    """align_face не имеет права ронять весь кадр — один плохой набор
    landmarks не должен стоить эмбеддинга остальным лицам (тот же принцип
    capability-honest, что и у _embed_all для сбоя ArcFace).
    """
    def raising_align_face(frame_rgb, landmarks, **kw):
        raise ValueError('битые landmarks')

    monkeypatch.setattr(face_recognition_mod, 'align_face', raising_align_face)

    embedder = FakeEmbedder()
    store = FakeStore()
    log = RecordingLog()
    rec = FaceRecognizer(embedder=embedder, store=store, log_fn=log)
    frame = make_frame()

    dets = [make_detection(w=0.5, h=0.5)]
    dets[0]['landmarks'] = [0.1] * 10
    out = rec.process(dets, frame, now=0.0)

    assert out is dets  # нода не падает
    assert embedder.embed_calls == [1], 'после сбоя align_face фолбек всё равно доезжает до ArcFace'
    assert rec.stats()['align_fallback_total'] == 1
    assert log.has('warn')


# ============================================================================
# ADR-0130 §10.4 п.2: новую запись не заводить по нефронтальной Встрече
# или по кадрам без лица; узнавание известных — как раньше
# ============================================================================

#: Шаблон ArcFace 112x112 (анфас), вписанный в bbox make_detection().
_FRONTAL_112 = (
    (38.2946, 51.6963), (73.5318, 51.5014), (56.0252, 71.7366),
    (41.5493, 92.3655), (70.7299, 92.2041),
)


def _landmarks(nose_dx: float = 0.0) -> List[float]:
    """5 точек в normalized координатах кадра; nose_dx — сдвиг носа (px шаблона)."""
    out: List[float] = []
    for k, (x, y) in enumerate(_FRONTAL_112):
        if k == 2:
            x += nose_dx
        out += [0.25 + 0.5 * x / 112.0, 0.25 + 0.5 * y / 112.0]
    return out


def _run_to_encounter(rec, landmarks) -> List[Dict[str, Any]]:
    frame = make_frame()
    out: List[Dict[str, Any]] = []
    for t in (0.0, 0.5, 1.0):
        det = make_detection(w=0.5, h=0.5)
        det['landmarks'] = landmarks
        out = rec.process([det], frame, now=t)
    return out


@pytest.mark.parametrize(
    'landmarks, known, recorded',
    [
        (_landmarks(), False, True),              # анфас незнакомца — заводим
        (_landmarks(nose_dx=20.0), False, False),  # поворот головы, незнакомец
        (None, False, False),                     # точек нет — лицо не подтверждено
        (_landmarks(nose_dx=20.0), True, True),   # поворот, но человек известен
        (None, True, True),
    ],
)
def test_encounter_reaches_store_only_if_frontal_or_known(landmarks, known, recorded):
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    store = FakeStore()
    store.identify_return = make_match(person_id='p1') if known else None
    store.record_encounter_return = make_match(person_id='p1', is_new=not known)
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    _run_to_encounter(rec, landmarks)

    assert len(store.record_encounter_calls) == (1 if recorded else 0)
    assert rec.stats()['new_record_suppressed_total'] == (0 if recorded else 1)


def test_nonfrontal_stranger_creates_no_record(tmp_path):
    """Живой FaceStore: профиль незнакомца — ни записи, ни маркера Встречи."""
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    store = face_store_mod.FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    out = _run_to_encounter(rec, _landmarks(nose_dx=20.0))

    assert store.people() == []
    assert all('encounter' not in (d.get('attributes_json') or '') for d in out)
    assert rec.stats()['new_record_suppressed_total'] == 1
    assert rec.stats()['new_people_total'] == 0


def test_frontal_stranger_still_creates_record(tmp_path):
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    store = face_store_mod.FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    _run_to_encounter(rec, _landmarks())

    assert len(store.people()) == 1
    assert rec.stats()['new_people_total'] == 1


def test_nonfrontal_known_person_still_recognized(tmp_path):
    """Отсекается только рождение: известного узнаём и в профиль."""
    store = face_store_mod.FaceStore(root=str(tmp_path), mode=face_store_mod.MODE_WORKSHOP)
    known = store.record_encounter(np.array([1.0, 0.0, 0.0], dtype=np.float32))
    tracker = FaceTracker(min_track_sec=1.0, min_face_px=48.0, max_gap_sec=5.0)
    rec = FaceRecognizer(embedder=FakeEmbedder(), store=store, tracker=tracker)

    _run_to_encounter(rec, _landmarks(nose_dx=20.0))

    assert [p['person_id'] for p in store.people()] == [known.person_id]
    assert rec.stats()['recognized_total'] == 1
    assert rec.stats()['new_record_suppressed_total'] == 0

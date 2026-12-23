"""Перемена во внешности знакомого (rob_box_project#6101): прошлый снимок лица против нынешнего.

Шифу 17.12 10:07Z: для всех знакомых, когда что-то поменялось — причёска, очки, усы. Без сети: vision-LLM —
подставная функция, хранилище — настоящий ``FaceStore`` во временной папке, фоновый поток — синхронный.
"""

from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Dict, List

import numpy as np
import pytest

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

fs = importlib.import_module('rob_box_perception.face_store')
fe = importlib.import_module('rob_box_perception.face_epithet')
fl = importlib.import_module('rob_box_perception.face_look')
fr = importlib.import_module('rob_box_perception.face_recognition')

LANDMARKS = [0.4, 0.4, 0.6, 0.4, 0.5, 0.5, 0.42, 0.6, 0.58, 0.6]
HOUR = 3600.0
CHANGED = json.dumps({"changed": True, "what": "очки", "remark": "Новые очки — отлично смотрятся!", "sure": True},
                     ensure_ascii=False)


class Clock:
    def __init__(self, now: float = 1_000_000.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


class Describer:
    def __init__(self, answer: Any = CHANGED) -> None:
        self.answer = answer
        self.calls: List[Dict[str, Any]] = []

    def __call__(self, jpeg: bytes, prompt: str, schema: Dict[str, Any]) -> Any:
        self.calls.append({'jpeg': jpeg, 'prompt': prompt, 'schema': schema})
        if isinstance(self.answer, BaseException):
            raise self.answer
        return self.answer


def _vec() -> np.ndarray:
    v = np.zeros(8, dtype=np.float32)
    v[0] = 1.0
    return v


@pytest.fixture()
def stitched(monkeypatch):
    """Склейка «было | сейчас» без cv2: пара кропов видна в вызове модели."""
    monkeypatch.setattr(fe, 'before_after_jpeg', lambda before, now: b'|'.join((before, now)))


def _known(tmp_path, clock, *, first=b'jpeg-before', name='Денис'):
    store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP, clock=clock)
    match = store.record_encounter(_vec(), snapshot=first)
    store.attach_name(match.person_id, name)
    return store, match.person_id


def _namer(store, clock, describer):
    lines: List[str] = []
    namer = fe.FaceEpithetNamer(store, describer=describer, runner=lambda fn: fn(), clock=clock, session_id='s1',
                                log_fn=lambda level, msg: lines.append(msg))
    return namer, lines


def test_previous_snapshot_is_the_last_one_old_enough(tmp_path):
    clock = Clock()
    store, pid = _known(tmp_path, clock)
    clock.now += 2 * HOUR
    store.record_encounter(_vec(), snapshot=b'jpeg-two-hours')
    clock.now += 7 * HOUR
    store.record_encounter(_vec(), snapshot=b'jpeg-now')
    ts, data = fs.previous_face_snapshot(store, pid, clock.now - fl.LOOK_MIN_GAP_S)
    assert data == b'jpeg-two-hours' and ts == clock.now - 7 * HOUR
    assert fs.previous_face_snapshot(store, pid, clock.now - 100 * HOUR) is None
    assert fs.previous_face_snapshot(store, 'nobody', clock.now) is None


def test_known_meeting_after_six_hours_queues_one_remark(tmp_path, stitched):
    clock = Clock()
    store, pid = _known(tmp_path, clock)
    clock.now += 7 * HOUR
    store.record_encounter(_vec(), snapshot=b'jpeg-now')
    describer = Describer()
    namer, lines = _namer(store, clock, describer)
    assert namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-now', landmarks=LANDMARKS, face_px=120.0)
    (call,) = describer.calls
    assert call['jpeg'] == b'jpeg-before|jpeg-now'
    assert call['schema'] is fl.LOOK_SCHEMA and 'кожу, вес, здоровье' in call['prompt']
    assert namer.drain_remarks() == [(pid, 'Денис', 'Новые очки — отлично смотрятся!')]
    assert namer.drain_remarks() == []
    assert any('наряд' in line and 'Новые очки' in line for line in lines)
    clock.now += HOUR
    assert not namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-later', landmarks=LANDMARKS, face_px=120.0)
    assert len(describer.calls) == 1, 'тот же снимок «было» второй раз не сравниваем'
    assert namer._counts['look_skip_compared'] == 1


def test_the_meeting_asks_about_the_look_before_the_epithet(tmp_path, stitched):
    """Реплика о перемене живёт секунды - пока идёт приветствие, а кличка подождёт. Робот 19.12.2026 08:43Z: сравнение
    заняло 2,8 с, но стояло за кличкой (10,8 с) - человек успел ответить, и робот промолчал."""
    clock = Clock()
    store, _ = _known(tmp_path, clock)
    clock.now += 7 * HOUR
    match = store.record_encounter(_vec(), snapshot=b'jpeg-now')
    describer = Describer()
    namer, _ = _namer(store, clock, describer)
    encounter = SimpleNamespace(best=(SimpleNamespace(landmarks=LANDMARKS),), max_face_px=120.0)
    namer.on_encounter(match, encounter, b'jpeg-now')
    assert [call['schema'] is fl.LOOK_SCHEMA for call in describer.calls] == [True, False]


def test_too_recent_unnamed_bad_snapshot_or_no_cloud_is_no_call(tmp_path, stitched):
    clock = Clock()
    store, pid = _known(tmp_path, clock)
    clock.now += 2 * HOUR
    describer = Describer()
    namer, lines = _namer(store, clock, describer)
    assert not namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-now', landmarks=LANDMARKS, face_px=120.0)
    assert any('не сравниваю' in line for line in lines)
    clock.now += 7 * HOUR
    assert not namer.on_known_look(pid, '', snapshot=b'jpeg-now', landmarks=LANDMARKS, face_px=120.0)
    assert not namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-now', landmarks=None, face_px=120.0)
    assert not namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-now', landmarks=LANDMARKS, face_px=10.0)
    no_cloud, _ = _namer(store, clock, None)
    assert not no_cloud.on_known_look(pid, 'Денис', snapshot=b'jpeg-now', landmarks=LANDMARKS, face_px=120.0)
    assert describer.calls == []


@pytest.mark.parametrize('answer', [
    json.dumps({"changed": False, "what": "нет", "remark": ""}),
    json.dumps({"changed": True, "what": "кожа", "remark": "Кожа сияет!"}, ensure_ascii=False),
    json.dumps({"changed": True, "what": "очки", "remark": "Похудел, очки новые!"}, ensure_ascii=False),
    '{"changed": true, "what": "очки", "remark": "Новые оч',
    '',
    RuntimeError('quota'),
])
def test_no_change_taboo_broken_or_failed_answer_gives_no_remark(tmp_path, stitched, answer):
    clock = Clock()
    store, pid = _known(tmp_path, clock)
    clock.now += 7 * HOUR
    namer, _ = _namer(store, clock, Describer(answer))
    namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-now', landmarks=LANDMARKS, face_px=120.0)
    assert namer.drain_remarks() == []


def test_a_new_baseline_is_compared_again_and_a_failed_call_is_retried(tmp_path, stitched):
    """Снимок «было» сравнивается один раз (стенд HIL 17–18.12.2026: «Без шапки…» у Денчика 7 раз за день). Новый
    снимок «было» (прошлая встреча старше 6 ч сменилась) — сравниваем снова; сеть или модель упала — повтор на
    следующей встрече."""
    clock = Clock()
    store, pid = _known(tmp_path, clock)
    clock.now += 7 * HOUR
    store.record_encounter(_vec(), snapshot=b'jpeg-day-two')
    failing = Describer(RuntimeError('quota'))
    namer, _ = _namer(store, clock, failing)
    assert namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-day-two', landmarks=LANDMARKS, face_px=120.0)
    namer._describer = Describer()
    assert namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-day-two', landmarks=LANDMARKS, face_px=120.0), \
        'после ошибки снимок «было» свободен'
    assert not namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-day-two', landmarks=LANDMARKS, face_px=120.0)
    clock.now += 7 * HOUR
    assert namer.on_known_look(pid, 'Денис', snapshot=b'jpeg-day-three', landmarks=LANDMARKS, face_px=120.0)
    assert [call['jpeg'] for call in namer._describer.calls] == [b'jpeg-before|jpeg-day-two',
                                                                   b'jpeg-day-two|jpeg-day-three']


def test_recognizer_publishes_the_remark_as_a_marker_without_a_box():
    class Namer:
        def __init__(self) -> None:
            self.ready = [('p1', 'Денис', 'Новые очки — отлично смотрятся!')]

        def drain_remarks(self):
            ready, self.ready = self.ready, []
            return ready

    recognizer = fr.FaceRecognizer(embedder=None, store=None, namer=Namer())
    events = recognizer.process([{'source_camera': 'oak_d', 'event_type': 'face'}], None)
    marker = events[-1]
    assert marker['bbox_w'] < 0 and marker['confidence'] == 1.0 and marker['source_camera'] == 'oak_d'
    assert json.loads(marker['attributes_json']) == {
        'encounter': 'remark', 'person_id': 'p1', 'name': 'Денис', 'remark': 'Новые очки — отлично смотрятся!'}
    assert recognizer.process([], None) == []  # реплика одна


def test_parse_and_prompt_say_no_skin_weight_health():
    assert fl.parse_look(CHANGED) == 'Новые очки — отлично смотрятся!'
    assert fl.parse_look({"changed": True, "what": "причёска", "remark": "Новая стрижка — тебе идёт!", "sure": True})
    assert fl.parse_look({"changed": True, "what": "причёска", "remark": "Новая стрижка — тебе идёт!"}) is None
    assert fl.parse_look({"changed": True, "what": "причёска", "remark": "Стрижка!", "sure": False}) is None
    assert fl.LOOK_SCHEMA["required"][-1] == "sure" and "Сомневаешься — перемены нет" in fl.LOOK_PROMPT
    assert fl.parse_look({"changed": True, "what": "нет", "remark": "Ничего"}) is None
    assert fl.parse_look({"changed": "yes", "what": "очки", "remark": "Очки!"}) is None
    assert "кожу, вес, здоровье" in fl.LOOK_PROMPT and fl.LOOK_MIN_GAP_S == 6 * HOUR


def test_before_after_is_one_picture_of_both_crops():
    cv2 = pytest.importorskip('cv2')
    before = cv2.imencode('.jpg', np.full((100, 80, 3), 40, np.uint8))[1].tobytes()
    after = cv2.imencode('.jpg', np.full((150, 120, 3), 200, np.uint8))[1].tobytes()
    picture = cv2.imdecode(np.frombuffer(fl.before_after_jpeg(before, after), np.uint8), cv2.IMREAD_COLOR)
    assert picture.shape[0] == fl.LOOK_HEIGHT_PX and picture.shape[1] > 2 * fl.LOOK_HEIGHT_PX * 0.7
    assert fl.before_after_jpeg(b'not a jpeg', after) is None

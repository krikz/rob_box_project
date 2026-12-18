"""Приметы лица (``look``): раздел «внешность» описания персонажа записи — наружу, чтобы описать человека без имени.

Слово владельца 18.12.2026 (ТГ 18:13Z): «он мог бы описать его, как он выглядит: приметы, во что одет, усы, причёска».
Описание внешности ``face_epithet`` получает от vision-LLM вместе с кличкой и хранит в ``persona`` записи, но наружу
оно не шло: ни в ``FaceStore.people()`` (пульт, ``people_list``), ни в маркер Встречи (контекст восприятия, мостик).
"""

from __future__ import annotations

import importlib
import json
import sys
import types
from pathlib import Path

import numpy as np

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

fs = importlib.import_module('rob_box_perception.face_store')
fr = importlib.import_module('rob_box_perception.face_recognition')
ps = importlib.import_module('rob_box_perception.people_service')
persona = importlib.import_module('rob_box_core.persona')

LOOK = 'Рыжие усы, короткая стрижка, красная кепка, синяя рабочая куртка'


def _vec(i: int) -> np.ndarray:
    v = np.zeros(8, dtype=np.float32)
    v[i % 8] = 1.0
    return v


def _described(tmp_path):
    store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    pid = store.record_encounter(_vec(0)).person_id
    meta = persona.PersonaDescription(session_id='s1', appearance=LOOK, ts=1797617879.0).to_meta()
    assert store.set_epithet(pid, 'Красный усач', 'persona', persona_meta=meta)
    return store, pid


def test_people_carry_the_look_and_when_it_was_described(tmp_path):
    store, pid = _described(tmp_path)
    (row,) = store.people()
    assert row['look'] == LOOK and row['look_ts'] == 1797617879.0
    again = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    assert again.people()[0]['look'] == LOOK, 'приметы живут в meta.json записи'


def test_record_without_description_has_no_look(tmp_path):
    store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    store.record_encounter(_vec(1))
    (row,) = store.people()
    assert row['look'] is None and row['look_ts'] == 0.0


def test_persona_look_normalizes_and_refuses_overlong_text():
    assert fs.persona_look({'appearance': '  Борода,\n синий   свитер ', 'ts': 5}) == ('Борода, синий свитер', 5.0)
    assert fs.persona_look({'appearance': 'х' * (persona.SECTION_MAX_LEN + 1)}) == (None, 0.0)
    assert fs.persona_look({'appearance': ''}) == (None, 0.0)
    assert fs.persona_look(None) == (None, 0.0)
    assert fs.persona_look({'appearance': 'очки', 'ts': 'вчера'}) == ('Очки', 0.0)


def test_look_fields_of_a_record_and_of_a_fake_store(tmp_path):
    store, pid = _described(tmp_path)
    assert fs.look_fields_of(store, pid) == {'look': LOOK, 'look_ts': 1797617879.0}
    assert fs.look_fields_of(store, 'нет-такой-записи') == {}
    assert fs.look_fields_of(object(), pid) == {}, 'подставное хранилище тестов узнавания'


def test_people_list_row_has_the_look(tmp_path):
    store, pid = _described(tmp_path)
    row = ps._row(store.people()[0])
    assert row['look'] == LOOK and row['id'] == pid[:8]


def test_encounter_marker_carries_the_look(tmp_path):
    store, pid = _described(tmp_path)
    best = types.SimpleNamespace(bbox_cx=0.5, bbox_cy=0.5, bbox_w=0.1, bbox_h=0.1)
    encounter = types.SimpleNamespace(best=[best], max_face_px=64.0)
    match = types.SimpleNamespace(person_id=pid, name=None, is_new=False, similarity=0.95, encounter_count=16)
    detections = [{'bbox_cx': 0.5, 'bbox_cy': 0.5, 'bbox_w': 0.1, 'bbox_h': 0.1}]
    recognizer = types.SimpleNamespace(
        _store=store, _best_matching_detection=fr.FaceRecognizer._best_matching_detection,
    )
    fr.FaceRecognizer._mark_encounter_start(recognizer, encounter, detections, match, 'Красный усач')
    marker = json.loads(detections[0]['attributes_json'])
    assert marker['encounter'] == 'start' and marker['epithet'] == 'Красный усач'
    assert marker['look'] == LOOK and marker['look_ts'] == 1797617879.0


def test_encounter_marker_without_description_has_no_look_key(tmp_path):
    store = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    pid = store.record_encounter(_vec(2)).person_id
    best = types.SimpleNamespace(bbox_cx=0.5, bbox_cy=0.5, bbox_w=0.1, bbox_h=0.1)
    encounter = types.SimpleNamespace(best=[best], max_face_px=64.0)
    match = types.SimpleNamespace(person_id=pid, name=None, is_new=True, similarity=1.0, encounter_count=1)
    detections = [{'bbox_cx': 0.5, 'bbox_cy': 0.5, 'bbox_w': 0.1, 'bbox_h': 0.1}]
    recognizer = types.SimpleNamespace(
        _store=store, _best_matching_detection=fr.FaceRecognizer._best_matching_detection,
    )
    fr.FaceRecognizer._mark_encounter_start(recognizer, encounter, detections, match, '')
    assert 'look' not in json.loads(detections[0]['attributes_json'])


def test_look_drops_words_about_the_shot():
    """Мостик 18.12.2026 (стенд №83): «Крупный план лица…», «Руки в кадр не попали» съедали половину двух строк
    примет на карточке шлема. Это слова о снимке, а не о человеке. Примеры - описания живого робота и сима."""
    cases = {
        'Крупный план лица в три четверти. Длинные волосы отведены назад. Надета тёмная одежда с высоким воротом; '
        'руки и предметы в них не видны.': 'Длинные волосы отведены назад. Надета тёмная одежда с высоким воротом.',
        'Крупный план лица вполоборота. Короткие тёмно-русые волосы, лёгкая щетина. Очков нет. Руки в кадр не попали.':
            'Короткие тёмно-русые волосы, лёгкая щетина. Очков нет.',
        'Крупный план: короткие тёмные волосы, усы, красная кепка.': 'Короткие тёмные волосы, усы, красная кепка.',
        'Носит тёмную куртку с капюшоном, в руках ничего не видно.': 'Носит тёмную куртку с капюшоном.',
        'Лицо снято вполоборота, рыжие усы, синяя куртка.': 'Рыжие усы, синяя куртка.',
        'Светлые волосы, короткая стрижка; лицо частично закрыто; в руках белый лист.':
            'Светлые волосы, короткая стрижка; лицо частично закрыто; в руках белый лист.',
        'В кадре мужчина в красной куртке, шапка снята.': 'В кадре мужчина в красной куртке, шапка снята.',
    }
    for raw, clean in cases.items():
        assert fs.clean_look(raw) == clean, raw


def test_look_of_only_shot_words_is_none():
    assert fs.persona_look({'appearance': 'Крупный план лица. Руки не видны.', 'ts': 1.0}) == (None, 0.0)
    assert fs.persona_look({'appearance': 'Крупный план: усы, очки', 'ts': 2.0}) == ('Усы, очки', 2.0)

"""Дела человека для описания и клички лица (``face_deeds``; ADR-0164 §4.1 «Отжиг клички», слово владельца 18.12.2026).

Без ROS и сети: разбор сообщения темы, разрешение id лица, файл дел в папке записи.
"""

from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

fd = importlib.import_module('rob_box_perception.face_deeds')

PID = '8de909a7-1111-2222-3333-444455556666'
OTHER = '98518eae-aaaa-bbbb-cccc-ddddeeeeffff'


def _msg(person_id=PID[:8], text='курил в санузле', ts=1797594825.0):
    return json.dumps({'person_id': person_id, 'text': text, 'ts': ts}, ensure_ascii=False)


def test_parse_deed_accepts_short_id_and_cleans_text():
    deed, reason = fd.parse_deed(_msg(text='  курил   в санузле \n'))
    assert reason is None
    assert deed == fd.Deed(person_ref=PID[:8], text='курил в санузле', ts=1797594825.0)


def test_parse_deed_rejects_bad_payloads():
    assert fd.parse_deed('не json')[1] == fd.REJECT_JSON
    assert fd.parse_deed(json.dumps([1, 2]))[1] == fd.REJECT_JSON
    assert fd.parse_deed(_msg(person_id='8de9'))[1] == fd.REJECT_PERSON
    assert fd.parse_deed(_msg(text='   '))[1] == fd.REJECT_TEXT


def test_parse_deed_caps_text_length():
    deed, _ = fd.parse_deed(_msg(text='х' * 500))
    assert len(deed.text) == fd.DEED_MAX_LEN


def test_resolve_person_by_unique_prefix_only():
    assert fd.resolve_person(PID[:8], [PID, OTHER]) == (PID, None)
    assert fd.resolve_person(PID, [PID, OTHER]) == (PID, None)
    assert fd.resolve_person('00000000', [PID, OTHER]) == (None, fd.REJECT_UNKNOWN)
    twin = PID[:8] + '-9999-0000-0000-000000000000'
    assert fd.resolve_person(PID[:8], [PID, twin]) == (None, fd.REJECT_AMBIGUOUS)


def test_append_and_load_keep_order_dedupe_and_cap(tmp_path):
    folder = tmp_path / PID
    folder.mkdir()
    deed, _ = fd.parse_deed(_msg())
    assert fd.append_deed(folder, deed)
    assert fd.append_deed(folder, deed)  # повтор последнего дела не пишется
    assert fd.load_deeds(folder) == ('курил в санузле',)
    for index in range(fd.DEEDS_MAX + 3):
        fd.append_deed(folder, fd.Deed(person_ref=PID, text=f'дело {index}', ts=float(index)))
    deeds = fd.load_deeds(folder)
    assert len(deeds) == fd.DEEDS_MAX and deeds[-1] == f'дело {fd.DEEDS_MAX + 2}'
    assert not list(folder.glob('.deeds-*.tmp'))  # запись атомарная, хвостов нет


def test_append_needs_record_folder_and_load_survives_bad_file(tmp_path):
    deed, _ = fd.parse_deed(_msg())
    assert fd.append_deed(tmp_path / 'нет-такой-папки', deed) is False
    folder = tmp_path / PID
    folder.mkdir()
    (folder / fd.DEEDS_FILE).write_text('{испорчено', encoding='utf-8')
    assert fd.load_deeds(folder) == ()
    assert fd.append_deed(folder, deed)  # испорченный файл заменяется
    assert fd.load_deeds(folder) == ('курил в санузле',)


def test_save_deed_reports_each_refusal(tmp_path):
    (tmp_path / PID).mkdir()

    def folder_of(pid):
        return tmp_path / pid

    assert fd.save_deed(_msg(), [PID, OTHER], folder_of, allowed=True) == (PID, 'курил в санузле')
    assert fd.save_deed(_msg(), [PID], folder_of, allowed=False) == (None, fd.REJECT_MODE)
    assert fd.save_deed(_msg(person_id='00000000'), [PID], folder_of, allowed=True) == (None, fd.REJECT_UNKNOWN)
    assert fd.save_deed('мусор', [PID], folder_of, allowed=True) == (None, fd.REJECT_JSON)
    assert fd.save_deed(_msg(person_id=OTHER[:8]), [OTHER], folder_of, allowed=True) == (None, fd.REJECT_NOT_PERSISTED)


def test_neutral_deeds_drop_face_id_and_old_epithet():
    """Наблюдение vector3 18.12: «…без имени (Красный усач), id 8de909a7…» — якорь на прежнюю кличку."""
    raw = ('В санузле около 18:43 застал курящего человека из базы без имени (Красный усач), id 8de909a7, '
           'попросил потушить сигарету')
    assert fd.neutral_deeds([raw], epithet='Красный усач') == (
        'В санузле около 18:43 застал курящего человека из базы без имени, попросил потушить сигарету',
    )
    assert fd.neutral_deeds(['красный усач снова курил'], epithet='Красный усач') == ('этот человек снова курил',)
    assert fd.neutral_deeds([f'id {PID} курил'], epithet=None) == ('курил',)
    assert fd.neutral_deeds(['  ', 'id 8de909a7'], epithet=None) == ()

"""В записи с именем смешаны разные лица - это видно в сводке узла и в отчёте ``list`` (issue #5803).

Робот, чтение ``/data/faces`` 14.12.2026: попарное сходство векторов внутри галереи одного человека.

    запись     имя      векторов   медиана / минимум
    566331d3   Литвин      20        0,93 / 0,82
    372658fd   Денчик      20        0,83 / 0,72
    5a118c1d   Иван        16        0,76 / 0,55
    c9e72ad7   Михаил      16        0,52 / 0,01      <- в записи не один человек
    77fd27a6   Виктор      10        0,47 / 0,17      <- то же

Сводка узла печатала одно число ``gallery_cohesion`` на всю базу, а ``face_store_admin.py list`` помечал запись
только при медиане ниже 0,5 - «Михаил» с медианой 0,52 проходил без пометки. 13.12 робот «узнал Михаила» при
сходстве 0,639, когда в мастерской были гости.

Слои: ``face_store.gallery_floor`` / ``mixed_named`` (подставное и настоящее хранилище), пометка отчёта ``list``.
Строка предупреждения узла - в ``test_vision_face_log_stats.py`` (ему нужен ``std_msgs``).
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import pytest

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
_REPO_ROOT = _HERE.parents[4]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

import rob_box_perception.face_store as fs  # noqa: E402

_SCRIPT_PATH = _REPO_ROOT / 'scripts' / 'maintenance' / 'face_store_admin.py'
_SPEC = importlib.util.spec_from_file_location('face_store_admin_5803', _SCRIPT_PATH)
assert _SPEC is not None and _SPEC.loader is not None
admin = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = admin
_SPEC.loader.exec_module(admin)  # type: ignore[union-attr]

DIM = 512


def _basis(index: int) -> np.ndarray:
    vec = np.zeros(DIM, dtype=np.float32)
    vec[index] = 1.0
    return vec


def _same_person(count: int, cosine: float, core: int = 0, first: int = 10) -> List[np.ndarray]:
    """``count`` векторов одного человека: общий стержень ``core`` и у каждого свой остаток - попарный косинус
    ровно ``cosine``."""
    return [
        (math.sqrt(cosine) * _basis(core) + math.sqrt(1.0 - cosine) * _basis(first + index)).astype(np.float32)
        for index in range(count)
    ]


# ============================================================================
# 1. Минимум попарного сходства галереи
# ============================================================================

def test_floor_of_a_gallery_is_its_worst_pair():
    vectors = _same_person(4, 0.8) + [_basis(300)]  # четыре кадра одного человека и один чужой
    assert fs.gallery_floor(vectors) == pytest.approx(0.0, abs=1e-6)
    assert fs.gallery_floor(_same_person(4, 0.8)) == pytest.approx(0.8, abs=1e-5)


@pytest.mark.parametrize('vectors', [[], [_basis(0)]], ids=['empty', 'one'])
def test_floor_needs_a_pair(vectors):
    assert fs.gallery_floor(vectors) is None


# ============================================================================
# 2. Кто смешан: подставное хранилище (только публичные people() и gallery())
# ============================================================================

class _Store:
    def __init__(self, records: Dict[str, Any]) -> None:
        self._records = records

    def people(self) -> List[Dict[str, Any]]:
        return [{'person_id': person_id, 'name': name, 'embeddings': len(vectors)}
                for person_id, (name, vectors) in self._records.items()]

    def gallery(self, person_id: str) -> List[np.ndarray]:
        return list(self._records[person_id][1])


MIKHAIL = _same_person(15, 0.6) + [_basis(300)]           # медиана 0,6, минимум 0,0 - как «Михаил»
VIKTOR = _same_person(9, 0.6) + [(math.sqrt(0.17) * _same_person(1, 0.6)[0]
                                  + math.sqrt(1 - 0.17) * _basis(301)).astype(np.float32)]
IVAN = _same_person(16, 0.55)                              # здоровая запись с разными ракурсами


def test_named_records_with_a_foreign_face_are_listed_worst_first():
    store = _Store({
        '5a118c1d': ('Иван', IVAN),
        '77fd27a6': ('Виктор', VIKTOR),
        'c9e72ad7': ('Михаил', MIKHAIL),
    })
    mixed = fs.mixed_named(store)
    assert [(person_id, name, count) for person_id, name, _low, count in mixed] == [
        ('c9e72ad7', 'Михаил', 16), ('77fd27a6', 'Виктор', 10)]
    assert mixed[0][2] == pytest.approx(0.0, abs=1e-6) and 0.0 < mixed[1][2] < 0.3


def test_record_without_a_name_is_not_listed_however_mixed():
    """Только записи с именем: по ним робот называет человека вслух. Незнакомец - «не знаю тебя», это не ложь."""
    assert fs.mixed_named(_Store({'0d81db5f': (None, MIKHAIL), '6f610b4e': ('', MIKHAIL)})) == []


def test_record_with_one_vector_has_no_pairs_to_judge():
    assert fs.mixed_named(_Store({'41506f26': ('Кирилл', []), '23a41401': ('Литвин', [_basis(0)])})) == []


def test_pair_exactly_on_the_floor_is_not_mixed(monkeypatch):
    """Порог строгий. Косинус двух настоящих векторов ровно в порог не попадает (округление), поэтому минимум
    галереи подставлен: ровно порог - не смешана, на волос ниже - смешана."""
    store = _Store({'a': ('На пороге', IVAN)})
    monkeypatch.setattr(fs, 'gallery_floor', lambda vectors: fs.MIXED_GALLERY_FLOOR)
    assert fs.mixed_named(store) == []
    monkeypatch.setattr(fs, 'gallery_floor', lambda vectors: fs.MIXED_GALLERY_FLOOR - 1e-9)
    assert [row[0] for row in fs.mixed_named(store)] == ['a']


def test_floor_is_the_measured_one_and_can_be_moved():
    """0,5: ниже здоровых записей робота (0,55 / 0,72 / 0,82) и выше смешанных (0,01 / 0,17)."""
    assert fs.MIXED_GALLERY_FLOOR == 0.5
    store = _Store({'5a118c1d': ('Иван', IVAN)})
    assert fs.mixed_named(store) == [] and [row[0] for row in fs.mixed_named(store, floor=0.6)] == ['5a118c1d']


# ============================================================================
# 3. Настоящее хранилище: stats() несёт смешанные записи
# ============================================================================

def _person_on_disk(store: 'fs.FaceStore', root: Path, name: Any, vectors: List[np.ndarray]) -> str:
    """Запись через настоящий API (первая встреча, имя), затем галерея подменяется на диске - как на роботе, где
    чужие векторы попали в запись прежними ошибками слияния; хранилище потом перечитывается."""
    match = store.record_encounter(vectors[0], snapshot=b'fake-jpeg', meta={})
    assert match is not None
    if name:
        store.attach_name(match.person_id, name)
    np.save(root / match.person_id / 'embeddings.npy', np.stack(vectors).astype(np.float32))
    return match.person_id


@pytest.fixture()
def robot_like(tmp_path):
    """Хранилище с тремя записями: «Михаил» (смешан), «Иван» (здоров), незнакомец (смешан, без имени)."""
    seed = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    ids = {
        'mikhail': _person_on_disk(seed, tmp_path, 'Михаил', _same_person(15, 0.6, core=0, first=10) + [_basis(300)]),
        'ivan': _person_on_disk(seed, tmp_path, 'Иван', _same_person(16, 0.55, core=1, first=40)),
        'stranger': _person_on_disk(seed, tmp_path, None, _same_person(8, 0.6, core=2, first=70) + [_basis(301)]),
    }
    return fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP), ids


def test_stats_of_the_store_name_the_mixed_named_record(robot_like):
    store, ids = robot_like
    stats = store.stats()
    [(person_id, name, low, count)] = stats['mixed_named']
    assert (person_id, name, count) == (ids['mikhail'], 'Михаил', 16) and low == pytest.approx(0.0, abs=1e-6)
    assert stats['named'] == 2 and stats['people'] == 3, 'остальная сводка - как была'


def test_one_median_did_not_show_this_record(robot_like):
    """Почему понадобился минимум: медиана смешанной записи - выше порога пометки по медиане."""
    store, ids = robot_like
    median = {person['person_id']: person['gallery_cohesion'] for person in store.people()}[ids['mikhail']]
    assert median == pytest.approx(0.6, abs=1e-3) and median > 0.5


def test_store_without_mixed_records_says_so_with_an_empty_list(tmp_path):
    seed = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    _person_on_disk(seed, tmp_path, 'Иван', _same_person(16, 0.55))
    assert fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP).stats()['mixed_named'] == []
    assert fs.FaceStore(root=str(tmp_path / 'empty'), mode=fs.MODE_WORKSHOP).stats()['mixed_named'] == []


# ============================================================================
# 4. Отчёт ``face_store_admin.py list``
# ============================================================================

@pytest.mark.parametrize('median,low,encounters,mark', [
    (0.52, 0.01, 37, 'СМЕШАНА'),       # «Михаил»: медиана выше 0,5 - раньше без пометки
    (0.47, 0.17, 10, 'ОТРАВЛЕНА'),     # «Виктор»: ловится и медианой - пометка прежняя
    (0.76, 0.55, 45, ''),              # «Иван»: здоров
    (0.93, 0.82, 232, ''),             # «Литвин»: здоров, встреч много, но галерея не «ровная»
    (0.60, 0.50, 5, ''),               # ровно на пороге минимума - не смешана
    (0.95, 0.94, 100, 'ФАНТОМ'),       # прежнее правило фантома не тронуто
])
def test_list_marks_a_record_by_its_worst_pair_too(median, low, encounters, mark):
    flag = admin._cohesion_flag({'median': median, 'min': low, 'pairs': 10}, encounters)
    assert (mark in flag) if mark else flag == ''


def test_list_uses_the_same_floor_as_the_node():
    assert admin.MIXED_GALLERY_FLOOR == fs.MIXED_GALLERY_FLOOR


def test_list_of_the_robot_like_store_marks_the_mixed_record_only(robot_like, tmp_path, capsys):
    _store, ids = robot_like
    assert admin.cmd_list(admin.build_parser().parse_args(['--root', str(tmp_path), 'list'])) == 0
    rows = {line.split()[0]: line for line in capsys.readouterr().out.splitlines() if line[:8] in
            {person_id[:8] for person_id in ids.values()}}
    assert 'СМЕШАНА' in rows[ids['mikhail']] and 'СМЕШАНА' in rows[ids['stranger']], 'отчёт помечает и незнакомца'
    assert '⚠' not in rows[ids['ivan']]

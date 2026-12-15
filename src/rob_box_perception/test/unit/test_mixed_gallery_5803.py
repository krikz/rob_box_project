"""В записи с именем смешаны разные лица - это видно в сводке узла и в отчёте ``list`` (issue #5803).

Первое правило (14.12.2026) - минимум попарного сходства галереи ниже 0,5 - пометило «Михаила» (минимум 0,01) и
«Виктора» (0,17). Разбор 15.12 по снимкам встреч той же сетью: в обеих галереях по одному человеку, а низкие пары
дают позы - профиль у «Михаила», запрокинутая голова и пол-оборота у «Виктора». Галерея робота 15.12.2026:

    запись     имя      группы векторов    сходство групп между собой
    c9e72ad7   Михаил      9 и 7                0,36   (анфас и профиль одного человека)
    77fd27a6   Виктор      8 + два одиночных    0,36-0,47 (одиночные в счёт не идут)
    склейка двух разных людей той же базы       от -0,05 до 0,14

Правило теперь: две группы по ``MIN_FOREIGN_GROUP`` векторов и больше, похожие друг на друга меньше
``FOREIGN_GROUPS_CEILING`` (0,2), - похоже, разные люди. Слои: ``face_store.gallery_groups`` /
``foreign_groups_similarity`` / ``mixed_named`` (подставное и настоящее хранилище), пометка отчёта ``list``.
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


def _person(count: int, cosine: float, core: int, first: int) -> List[np.ndarray]:
    """``count`` векторов одного человека в одной позе: общий стержень ``core`` и у каждого свой остаток - попарный
    косинус ровно ``cosine``."""
    return [
        (math.sqrt(cosine) * _basis(core) + math.sqrt(1.0 - cosine) * _basis(first + index)).astype(np.float32)
        for index in range(count)
    ]


def _profile(count: int, core: int, pose: int, first: int, shared: float = 0.25, own_pose: float = 0.4):
    """Тот же человек в профиль: часть стержня ``core`` общая с анфасом, часть - своя ``pose``. С анфасом
    (``_person(.., 0.6, core)``) сходство ``sqrt(0.6 * shared)`` = 0,39 - как группа профиля «Михаила» (0,36);
    внутри профиля - ``shared + own_pose`` = 0,65."""
    rest = 1.0 - shared - own_pose
    return [
        (math.sqrt(shared) * _basis(core) + math.sqrt(own_pose) * _basis(pose)
         + math.sqrt(rest) * _basis(first + index)).astype(np.float32)
        for index in range(count)
    ]


#: «Михаил» 15.12: 9 векторов анфаса и 7 профиля одного человека.
MIKHAIL_POSES = _person(9, 0.6, core=0, first=10) + _profile(7, core=0, pose=1, first=30)
#: «Виктор» 15.12: 8 векторов основной позы и два одиночных (запрокинутая голова, пол-оборота).
VIKTOR_POSES = (_person(8, 0.6, core=2, first=50) + _profile(1, core=2, pose=3, first=70)
                + _profile(1, core=2, pose=4, first=71))
#: Склейка двух разных людей: 12 векторов одного и 4 другого.
TWO_PEOPLE = _person(12, 0.6, core=5, first=100) + _person(4, 0.6, core=6, first=130)
#: Здоровая запись с разными ракурсами.
IVAN = _person(16, 0.55, core=7, first=160)


# ============================================================================
# 1. Группы галереи и сходство самых непохожих
# ============================================================================

def test_groups_of_a_pose_spread_gallery_are_its_poses():
    groups = sorted(fs.gallery_groups(MIKHAIL_POSES), key=len, reverse=True)
    assert [sorted(group) for group in groups] == [list(range(9)), list(range(9, 16))]


def test_groups_of_a_healthy_gallery_are_one():
    assert [len(group) for group in fs.gallery_groups(IVAN)] == [16]
    assert fs.gallery_groups([]) == []


def test_pose_groups_of_one_person_are_not_foreign():
    between = fs.foreign_groups_similarity(MIKHAIL_POSES)
    assert between == pytest.approx(math.sqrt(0.6 * 0.25), abs=1e-5) and between > fs.FOREIGN_GROUPS_CEILING


def test_single_vectors_do_not_make_a_group():
    """Одиночный вектор не отличить от редкой позы того же человека: «Виктор» - групп по два вектора меньше двух."""
    assert fs.foreign_groups_similarity(VIKTOR_POSES) is None


def test_two_people_are_foreign_groups():
    assert fs.foreign_groups_similarity(TWO_PEOPLE) == pytest.approx(0.0, abs=1e-6)


def test_the_most_unlike_pair_of_groups_decides():
    """Три группы: анфас и профиль одного человека (0,39 между собой) и чужой человек. Решает худшая пара - 0,0."""
    vectors = MIKHAIL_POSES + _person(4, 0.6, core=11, first=400)
    assert sorted(len(group) for group in fs.gallery_groups(vectors)) == [4, 7, 9]
    assert fs.foreign_groups_similarity(vectors) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('vectors', [[], [_basis(0)], IVAN], ids=['empty', 'one', 'healthy'])
def test_no_two_groups_is_none(vectors):
    assert fs.foreign_groups_similarity(vectors) is None


def test_ceiling_sits_between_poses_and_people():
    """0,2: выше склеек разных людей той же базы (до 0,14) и ниже групп поз одного человека (от 0,36)."""
    assert fs.FOREIGN_GROUPS_CEILING == 0.2 and fs.MIN_FOREIGN_GROUP == 2 and fs.GALLERY_GROUP_LINK == 0.45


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


def test_only_a_record_with_two_people_is_listed():
    store = _Store({
        '5a118c1d': ('Иван', IVAN),
        '77fd27a6': ('Виктор', VIKTOR_POSES),
        'c9e72ad7': ('Михаил', MIKHAIL_POSES),
        'f00dbabe': ('Склейка', TWO_PEOPLE),
    })
    mixed = fs.mixed_named(store)
    assert [(person_id, name, count) for person_id, name, _between, count in mixed] == [('f00dbabe', 'Склейка', 16)]
    assert mixed[0][2] == pytest.approx(0.0, abs=1e-6)


def test_worst_record_first():
    """Вторая группа чуть похожа на первую (0,17 - всё ещё ниже порога): эта запись идёт после полной склейки."""
    closer = _person(12, 0.6, core=8, first=200) + _profile(4, core=8, pose=9, first=230, shared=0.05, own_pose=0.55)
    assert fs.foreign_groups_similarity(closer) == pytest.approx(math.sqrt(0.6 * 0.05), abs=1e-5)
    mixed = fs.mixed_named(_Store({'a': ('Ближе', closer), 'b': ('Дальше', TWO_PEOPLE)}))
    assert [row[0] for row in mixed] == ['b', 'a']


def test_record_without_a_name_is_not_listed_however_mixed():
    """Только записи с именем: по ним робот называет человека вслух. Незнакомец - «не знаю тебя», это не ложь."""
    assert fs.mixed_named(_Store({'0d81db5f': (None, TWO_PEOPLE), '6f610b4e': ('', TWO_PEOPLE)})) == []


def test_record_with_one_vector_has_nothing_to_judge():
    assert fs.mixed_named(_Store({'41506f26': ('Кирилл', []), '23a41401': ('Литвин', [_basis(0)])})) == []


def test_groups_exactly_on_the_ceiling_are_not_mixed(monkeypatch):
    """Порог строгий: ровно порог - не смешана, на волос ниже - смешана."""
    store = _Store({'a': ('На пороге', IVAN)})
    monkeypatch.setattr(fs, 'foreign_groups_similarity', lambda vectors: fs.FOREIGN_GROUPS_CEILING)
    assert fs.mixed_named(store) == []
    monkeypatch.setattr(fs, 'foreign_groups_similarity', lambda vectors: fs.FOREIGN_GROUPS_CEILING - 1e-9)
    assert [row[0] for row in fs.mixed_named(store)] == ['a']


def test_ceiling_can_be_moved():
    store = _Store({'c9e72ad7': ('Михаил', MIKHAIL_POSES)})
    assert fs.mixed_named(store) == [] and [row[0] for row in fs.mixed_named(store, ceiling=0.5)] == ['c9e72ad7']


# ============================================================================
# 3. Настоящее хранилище: stats() несёт смешанные записи
# ============================================================================

def _person_on_disk(store: 'fs.FaceStore', root: Path, name: Any, vectors: List[np.ndarray]) -> str:
    """Запись через настоящий API (первая встреча, имя), затем галерея подменяется на диске - как на роботе, где
    векторы набирались встречами и склейками; хранилище потом перечитывается."""
    match = store.record_encounter(vectors[0], snapshot=b'fake-jpeg', meta={})
    assert match is not None
    if name:
        store.attach_name(match.person_id, name)
    np.save(root / match.person_id / 'embeddings.npy', np.stack(vectors).astype(np.float32))
    return match.person_id


@pytest.fixture()
def robot_like(tmp_path):
    """«Михаил» (позы одного человека), «Иван» (здоров), «Склейка» (двое), незнакомец (двое, без имени)."""
    seed = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    ids = {
        'mikhail': _person_on_disk(seed, tmp_path, 'Михаил', MIKHAIL_POSES),
        'ivan': _person_on_disk(seed, tmp_path, 'Иван', IVAN),
        'glued': _person_on_disk(seed, tmp_path, 'Склейка', TWO_PEOPLE),
        'stranger': _person_on_disk(seed, tmp_path, None,
                                    _person(5, 0.6, core=9, first=300) + _person(3, 0.6, core=10, first=320)),
    }
    return fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP), ids


def test_stats_of_the_store_name_the_record_with_two_people(robot_like):
    store, ids = robot_like
    stats = store.stats()
    [(person_id, name, between, count)] = stats['mixed_named']
    assert (person_id, name, count) == (ids['glued'], 'Склейка', 16) and between == pytest.approx(0.0, abs=1e-6)
    assert stats['named'] == 3 and stats['people'] == 4, 'остальная сводка - как была'


def test_pose_spread_record_has_a_low_worst_pair_but_is_not_mixed(robot_like):
    """Почему отказались от минимума пары: у «Михаила» он ниже прежнего порога 0,5, а человек один."""
    store, ids = robot_like
    vectors = store.gallery(ids['mikhail'])
    worst = min(float(np.dot(a, b)) for i, a in enumerate(vectors) for b in vectors[i + 1:])
    assert worst < 0.5 and ids['mikhail'] not in [row[0] for row in store.stats()['mixed_named']]


def test_store_without_mixed_records_says_so_with_an_empty_list(tmp_path):
    seed = fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP)
    _person_on_disk(seed, tmp_path, 'Иван', IVAN)
    assert fs.FaceStore(root=str(tmp_path), mode=fs.MODE_WORKSHOP).stats()['mixed_named'] == []
    assert fs.FaceStore(root=str(tmp_path / 'empty'), mode=fs.MODE_WORKSHOP).stats()['mixed_named'] == []


# ============================================================================
# 4. Отчёт ``face_store_admin.py list``
# ============================================================================

@pytest.mark.parametrize('median,low,encounters,between,mark', [
    (0.52, 0.01, 37, 0.36, ''),            # «Михаил»: позы одного человека - без пометки
    (0.47, 0.17, 10, None, ''),            # «Виктор»: одиночные позы, групп меньше двух - без пометки
    (0.30, -0.01, 40, 0.02, 'СМЕШАНА'),    # двое в одной записи
    (0.76, 0.55, 45, None, ''),            # «Иван»: здоров
    (0.95, 0.94, 100, None, 'ФАНТОМ'),     # прежнее правило фантома не тронуто
])
def test_list_marks_a_record_by_its_groups(median, low, encounters, between, mark):
    flag = admin._cohesion_flag({'median': median, 'min': low, 'pairs': 10}, encounters, between)
    assert (mark in flag) if mark else flag == ''


def test_list_mark_names_how_alike_the_groups_are():
    flag = admin._cohesion_flag({'median': 0.3, 'min': 0.0, 'pairs': 10}, 40, 0.0234)
    assert 'похожи друг на друга на 0.02' in flag and 'снимкам встреч' in flag


def test_list_uses_the_same_ceiling_as_the_node():
    assert admin.FOREIGN_GROUPS_CEILING == fs.FOREIGN_GROUPS_CEILING


def test_list_of_the_robot_like_store_marks_two_people_only(robot_like, tmp_path, capsys):
    _store, ids = robot_like
    assert admin.cmd_list(admin.build_parser().parse_args(['--root', str(tmp_path), 'list'])) == 0
    rows = {line.split()[0]: line for line in capsys.readouterr().out.splitlines() if line[:8] in
            {person_id[:8] for person_id in ids.values()}}
    assert 'СМЕШАНА' in rows[ids['glued']] and 'СМЕШАНА' in rows[ids['stranger']], 'отчёт помечает и незнакомца'
    assert '⚠' not in rows[ids['ivan']] and '⚠' not in rows[ids['mikhail']]

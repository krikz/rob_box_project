"""Вкладка «КАНДИДАТЫ» экрана «ЛИЦА» (rob_box_project#6103): группы похожих лиц по всей базе у владельца лиц.

Настоящий ``FaceStore`` во временной папке; эмбеддинги - смеси базисных векторов с известным косинусом (как в
``test_face_merge_4469.py``). Записи в тестах похожи меньше порога узнавания хранилища (0,6) - иначе встреча
приписалась бы прежней записи, - но не меньше порога кандидатов (0,40).
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rob_box_perception.face_candidates import GROUP_MAX, candidate_groups
from rob_box_perception.face_store import FaceStore

from rob_box_perception import people_service as ps

DIM = 512
NOON = 1_762_000_000.0


def _vec(*parts: tuple) -> np.ndarray:
    v = np.zeros(DIM, dtype=np.float32)
    for index, weight in parts:
        v[index] = weight
    return v / np.linalg.norm(v)


def _store(tmp_path) -> FaceStore:
    return FaceStore(root=str(tmp_path / "faces"), mode="workshop", clock=lambda: NOON)


def _met(store: FaceStore, emb: np.ndarray, times: int = 1) -> str:
    match = None
    for _ in range(times):
        match = store.record_encounter(emb, snapshot=b"jpeg")
    return match.person_id


def test_chain_does_not_merge_groups_and_namesakes_pair_at_any_similarity(tmp_path):
    store = _store(tmp_path)
    a = _met(store, _vec((0, 1.0)))
    b = _met(store, _vec((0, 1.0), (1, 1.5)))  # с a: 0,555
    c = _met(store, _vec((1, 1.0), (2, 1.5)))  # с b: 0,462, с a: 0 - цепочка a-b-c
    d = _met(store, _vec((3, 1.0)))
    e = _met(store, _vec((3, 1.0), (4, 1.6)))  # с d: 0,530
    f = _met(store, _vec((6, 1.0)))
    g = _met(store, _vec((7, 1.0)))  # с f: 0, но тёзки
    store.attach_name(f, "Вася")
    store.attach_name(g, "вася")
    _met(store, _vec((8, 1.0)))  # чужой всем

    groups = candidate_groups(store)

    assert [{m.person_id for m in group} for group in groups] == [{a, b}, {d, e}, {f, g}]
    assert c not in {m.person_id for group in groups for m in group}
    assert all(0.55 < m.similarity < 0.56 for m in groups[0])
    assert [m.same_name for m in groups[2]] == [True, True]
    assert groups[2][0].similarity == 0.0


def test_third_face_joins_only_when_similar_to_everyone_in_group(tmp_path):
    store = _store(tmp_path)
    a = _met(store, _vec((0, 1.0)))
    b = _met(store, _vec((0, 1.0), (1, 1.5)))
    c = _met(store, _vec((0, 1.0), (1, 0.6), (2, 1.4)))  # с b: 0,578, с a: 0,549

    groups = candidate_groups(store)

    assert len(groups) == 1 and {m.person_id for m in groups[0]} == {a, b, c}
    small = candidate_groups(store, group_max=2)
    assert len(small) == 1 and {m.person_id for m in small[0]} == {b, c}  # лучшая пара - b и c
    assert GROUP_MAX == 13


def test_owner_lists_candidates_in_pages_with_group_similarity_and_most_met_first(tmp_path):
    store = _store(tmp_path)
    a = _met(store, _vec((0, 1.0)))
    b = _met(store, _vec((0, 1.0), (1, 1.5)), times=3)
    d = _met(store, _vec((3, 1.0)), times=2)
    e = _met(store, _vec((3, 1.0), (4, 1.6)))
    _met(store, _vec((8, 1.0)))
    service = ps.PeopleService(store, lambda: NOON, backup_root=tmp_path / "backup")

    reply = service.handle(ps.OP_LIST, filter=ps.CANDIDATES_FILTER)

    assert reply.ok and reply.data["filter"] == "candidates" and reply.data["groups"] == 2
    rows = reply.data["people"]
    assert [row["id"] for row in rows] == [b[:8], a[:8], d[:8], e[:8]]  # в группе первым - кого встречали чаще
    assert [row["group"] for row in rows] == [1, 1, 2, 2]
    assert rows[0]["encounters"] == 3 and 0.55 < rows[0]["similarity"] < 0.56 and rows[0]["same_name"] is False
    assert reply.data["total"] == 4 and reply.data["offset"] == 0

    page = service.handle(ps.OP_LIST, filter=f"{ps.CANDIDATES_FILTER}{ps.PAGE_SEPARATOR}2")
    assert page.ok and [row["id"] for row in page.data["people"]] == [d[:8], e[:8]] and page.data["offset"] == 2
    assert service.handle(ps.OP_LIST, filter="candidates@x").reason == "bad_filter"


def test_empty_base_and_no_pairs_give_empty_candidates(tmp_path):
    store = _store(tmp_path)
    service = ps.PeopleService(store, lambda: NOON, backup_root=tmp_path / "backup")
    assert service.handle(ps.OP_LIST, filter="candidates").data == {
        "people": [], "total": 0, "shown": 0, "offset": 0, "filter": "candidates", "groups": 0}
    _met(store, _vec((0, 1.0)))
    _met(store, _vec((5, 1.0)))
    assert service.handle(ps.OP_LIST, filter="candidates").data["groups"] == 0

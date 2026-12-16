"""«ПОХОЖИЕ» для экрана «ЛИЦА» в шлеме: ``OP_SIMILAR`` с фильтром ``list`` - кандидаты без коллажа.

Настоящий ``FaceStore`` во временной папке; эмбеддинги - смеси базисных векторов с известным косинусом (как в
``test_face_merge_4469.py``): ``b0 + w*bi`` даёт косинус с ``b0``, равный ``1/sqrt(1+w^2)``.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rob_box_perception.face_store import MODE_EXHIBITION, FaceStore

from rob_box_perception import people_service as ps

DIM = 512
NOON = 1_762_000_000.0


def _vec(*parts: tuple) -> np.ndarray:
    v = np.zeros(DIM, dtype=np.float32)
    for index, weight in parts:
        v[index] = weight
    return v / np.linalg.norm(v)


def _store(tmp_path, mode="workshop") -> FaceStore:
    return FaceStore(root=str(tmp_path / "faces"), mode=mode, clock=lambda: NOON)


def _met(store: FaceStore, emb: np.ndarray, times: int = 1, snapshot=b"jpeg") -> str:
    match = None
    for _ in range(times):
        match = store.record_encounter(emb, snapshot=snapshot)
    return match.person_id


def _service(store: FaceStore, tmp_path) -> ps.PeopleService:
    return ps.PeopleService(store, lambda: NOON, backup_root=tmp_path / "backup")


def test_list_only_gives_candidates_with_their_rows_and_builds_no_collage(tmp_path):
    store = _store(tmp_path)
    target = _met(store, _vec((0, 1.0)))
    store.attach_name(target, "Литвин")
    closer = _met(store, _vec((0, 1.0), (5, 1.8)), times=3)  # косинус 0.486
    farther = _met(store, _vec((0, 1.0), (1, 2.0)), snapshot=None)  # косинус 0.447, без снимка
    _met(store, _vec((9, 1.0)))  # чужой: под порог не проходит
    service = _service(store, tmp_path)

    reply = service.handle(ps.OP_SIMILAR, person_id=target[:8], filter=ps.SIMILAR_LIST_ONLY)

    assert reply.ok and reply.jpeg == b"" and reply.data["id"] == target[:8] and reply.data["name"] == "Литвин"
    assert "size" not in reply.data
    candidates = reply.data["candidates"]
    assert [c["id"] for c in candidates] == [closer[:8], farther[:8]]
    assert [c["n"] for c in candidates] == [1, 2]
    assert candidates[0]["encounters"] == 3 and candidates[0]["has_snapshot"] is True
    assert candidates[1]["has_snapshot"] is False
    assert 0.48 < candidates[0]["similarity"] < 0.49 and candidates[0]["same_name"] is False
    assert candidates[0]["last_encounter_ts"] == NOON
    # Коллажа нет: экрану он не нужен, а «последний коллаж» пульта Telegram не подменён.
    assert service.handle(ps.OP_COLLAGE, person_id=target[:8]).reason == "no_collage"


def test_without_the_filter_the_answer_is_as_before_for_the_bot(tmp_path):
    store = _store(tmp_path)
    target = _met(store, _vec((0, 1.0)))
    _met(store, _vec((0, 1.0), (5, 1.8)))
    service = _service(store, tmp_path)

    reply = service.handle(ps.OP_SIMILAR, person_id=target[:8])

    # Снимки «jpeg» - не картинки: коллаж с серыми плитками всё равно собирается, как у пульта.
    assert reply.ok and "size" in reply.data
    assert set(reply.data["candidates"][0]) == {"n", "id", "name", "similarity", "same_name"}


def test_list_only_respects_exhibition_mode_and_unknown_ids(tmp_path):
    store = _store(tmp_path, mode=MODE_EXHIBITION)
    target = _met(store, _vec((0, 1.0)))
    service = _service(store, tmp_path)
    assert service.handle(ps.OP_SIMILAR, person_id=target[:8], filter="list").reason == "exhibition_mode"
    workshop = _service(_store(tmp_path / "w"), tmp_path)
    assert workshop.handle(ps.OP_SIMILAR, person_id="deadbeef", filter="list").reason == "person_not_found"

"""Кандидаты на склейку по всей базе: группы похожих лиц для вкладки «КАНДИДАТЫ» экрана «ЛИЦА» (rob_box_project#6103).

Слово владельца 17.12: «можно добавить таб, в котором мне предложат кандидатов». Группы собирает владелец лиц, экран в
шлеме только показывает их; склеивает то, что отметил оператор (``OP_MERGE``).

Сходство - косинус медоидов галерей, как у :func:`face_merge.similar_people`, порог - тот же
:data:`face_merge.SIMILAR_THRESHOLD`. Группа растёт только лицом, похожим на каждого в ней (полная связь): цепочка
«A похож на B, B - на C» в одну группу не сливается, иначе на низком пороге вся база ушла бы в одну группу. Тёзки
(одно имя без учёта регистра) - пара при любом сходстве, как у ``similar_people``. Группы - по убыванию лучшего
сходства пары; лицо попадает не больше чем в одну группу.

Модуль не знает про ROS и не правит хранилище: только читает галереи под его замком.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .face_merge import MERGE_MAX, SIMILAR_THRESHOLD, _same_name
from .face_store import FaceStore, _medoid

#: Лиц в группе не больше: столько склеивает ``OP_MERGE`` за раз (цель и до :data:`face_merge.MERGE_MAX` источников).
GROUP_MAX = MERGE_MAX + 1


@dataclass(frozen=True)
class CandidateMember:
    """Лицо в группе: полный id, наибольшее сходство с другими в группе, есть ли в группе тёзка."""

    person_id: str
    similarity: float
    same_name: bool


def _similarities(store: FaceStore) -> Tuple[List[str], List[Optional[str]], np.ndarray]:
    """Id, имена и матрица косинусов медоидов всех записей с эмбеддингами."""
    with store._lock:
        records = [(rec.person_id, rec.name, _medoid(rec.embeddings)) for rec in store._records.values()
                   if rec.embeddings]
    if not records:
        return [], [], np.zeros((0, 0))
    matrix = np.stack([np.asarray(medoid, dtype=np.float64).ravel() for _, _, medoid in records])
    norms = np.linalg.norm(matrix, axis=1, keepdims=True)
    matrix = matrix / np.where(norms > 0, norms, 1.0)
    return [pid for pid, _, _ in records], [name for _, name, _ in records], matrix @ matrix.T


def _pairs(sim: np.ndarray, names: Sequence[Optional[str]], threshold: float) -> List[Tuple[float, int, int]]:
    """Пары-кандидаты: сходство не ниже порога или тёзки; по убыванию сходства (при равенстве - по индексам)."""
    rows, cols = np.triu_indices(sim.shape[0], k=1)
    keep = sim[rows, cols] >= threshold
    pairs = {(int(i), int(j)) for i, j in zip(rows[keep], cols[keep])}
    by_name: Dict[str, List[int]] = {}
    for index, name in enumerate(names):
        if name and str(name).strip():
            by_name.setdefault(str(name).strip().casefold(), []).append(index)
    for members in by_name.values():
        pairs.update((a, b) for pos, a in enumerate(members) for b in members[pos + 1:])
    return sorted(((float(sim[i, j]), i, j) for i, j in pairs), key=lambda p: (-p[0], p[1], p[2]))


def _joins(sim: np.ndarray, names: Sequence[Optional[str]], new: int, members: Sequence[int], threshold: float) -> bool:
    """Лицо ``new`` похоже на каждого в группе (или тёзка ему)."""
    return all(sim[new, k] >= threshold or _same_name(names[new], names[k]) for k in members)


def _member(sim: np.ndarray, names: Sequence[Optional[str]], ids: Sequence[str], index: int,
            members: Sequence[int]) -> CandidateMember:
    others = [k for k in members if k != index]
    best = max(float(sim[index, k]) for k in others)
    same = any(_same_name(names[index], names[k]) for k in others)
    return CandidateMember(ids[index], max(0.0, min(1.0, best)), same)


def candidate_groups(store: FaceStore, threshold: float = SIMILAR_THRESHOLD,
                     group_max: int = GROUP_MAX) -> List[List[CandidateMember]]:
    """Группы похожих лиц по всей базе: в каждой не меньше двух и не больше ``group_max`` лиц."""
    ids, names, sim = _similarities(store)
    group_of: Dict[int, int] = {}
    groups: List[List[int]] = []
    for _, i, j in _pairs(sim, names, threshold):
        gi, gj = group_of.get(i), group_of.get(j)
        if gi is None and gj is None:
            group_of[i] = group_of[j] = len(groups)
            groups.append([i, j])
            continue
        if (gi is None) == (gj is None):
            continue  # оба уже в группах: группы не сливаются
        target, new = (gi, j) if gi is not None else (gj, i)
        members = groups[target]
        if len(members) < group_max and _joins(sim, names, new, members, threshold):
            members.append(new)
            group_of[new] = target
    return [[_member(sim, names, ids, index, members) for index in members] for members in groups]


__all__ = ["GROUP_MAX", "CandidateMember", "candidate_groups"]

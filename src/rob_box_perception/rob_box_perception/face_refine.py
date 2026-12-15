#!/usr/bin/env python3
"""face_refine.py — эталон лица по лучшему кадру трека, а не по кадру порога (issue #5802).

Встреча (``face_tracker``, ADR-0123 §3) срабатывает один раз за жизнь трека: трек прожил ``min_track_sec`` и лицо
впервые стало не мельче ``min_face_px``. Поздороваться надо сразу, поэтому в этот же момент ``FaceRecognizer`` пишет
вектор в галерею. Замер на стенде этажа 14.12.2026 (настоящие RetinaFace и ArcFace на Hailo, робот подъезжает к
людям): у всех десяти новых людей Встреча на 48-54 px, на остановке те же лица 54-61 px, ближе - 70-87 px. Повторная
встреча на подъезде (48 px) дала сходство с записью 0,639 при пороге узнавания 0,6; кадр 87 px - 0,925.

Трек после Встречи живёт дальше и копит лучшие кадры (``FaceTracker.snapshot``). Этот модуль следит, не стал ли
лучший кадр трека заметно лучше записанного, и несёт его вектор в галерею той же записи. Сама запись - функция
хранилища ``face_store.refine_gallery`` (тот же человек, те же правила дозаписи, замена вектора этого трека на
месте): ни диска, ни режимов приватности здесь нет. Подставным хранилищам тестов она не подходит - для них
уточнения нет (:func:`refine_for`).

Вместе с вектором меняется и снимок этой встречи (``face_store.refine_snapshot``): карточка человека показывает
кадр, по которому робот его теперь узнаёт, а не кадр порога.

Это не Встреча: счётчик встреч, приветствие и маркер ``encounter=start`` не трогаются.
"""

from __future__ import annotations

import functools
from dataclasses import dataclass
from typing import Any, Callable, Dict, Optional, Tuple

from rob_box_perception.face_embedding import encode_jpeg
from rob_box_perception.face_store import (
    REFINE_ENROLLED,
    REFINE_REPLACED,
    FaceStore,
    refine_gallery,
    refine_snapshot,
)

#: Насколько скор лучшего кадра трека (``face_tracker._observation_score``: размер, резкость, confidence) должен
#: превысить скор записанного кадра, чтобы эталон уточнился. 0,04 - это +16 px лица (0,5 · 16 / 200) либо +67 единиц
#: резкости (0,3 · 67 / 500): кадр на остановке против кадра на ходу. Мельче - разброс соседних кадров, а каждое
#: уточнение - запись галереи на карту памяти.
DEFAULT_MIN_SCORE_GAIN = 0.04

#: ``refine(person_id, embedding, replaces=...) -> (исход, сходство)`` - ``face_store.refine_gallery`` с хранилищем.
Refine = Callable[..., Tuple[str, float]]
#: ``resnap(person_id, encounter_no, crop, face_px) -> заменён ли снимок`` - кроп лучшего кадра (RGB) в JPEG и в
#: ``face_store.refine_snapshot``.
Resnap = Callable[[str, int, Any, float], bool]


def refine_for(store: Any, enabled: bool = True) -> Optional[Refine]:
    """Запись уточнения для хранилища узнавания: ``refine_gallery`` настоящего ``FaceStore``; иначе ``None`` -
    выключено (``enabled``) либо хранилище подставное и галерей у него нет."""
    if not enabled or not isinstance(store, FaceStore):
        return None
    return functools.partial(refine_gallery, store)


def resnap_for(store: Any, enabled: bool = True, snapshots: bool = True) -> Optional[Resnap]:
    """Замена снимка встречи для хранилища узнавания; ``None`` - уточнение выключено (``enabled``), узнавание
    снимков не пишет (``snapshots``: режим ``strict``) либо хранилище подставное."""
    if not (enabled and snapshots) or not isinstance(store, FaceStore):
        return None
    return functools.partial(_resnap, store)


def _resnap(store: FaceStore, person_id: str, encounter_no: int, crop: Any, face_px: float) -> bool:
    """Кроп лучшего кадра - в JPEG и на место снимка встречи. Кадр, не ставший JPEG (нет cv2), хранилище не берёт."""
    return refine_snapshot(store, person_id, encounter_no, encode_jpeg(crop), face_px)


@dataclass
class _Written:
    """Что трек уже положил в галерею своей записи и с какого кадра."""

    person_id: str
    name: str
    #: Номер встречи записи, которой стал этот трек: под ним лежит её снимок.
    encounter_no: int
    embedding: Any
    score: float
    face_px: float


class TrackRefiner:
    """Ведёт треки после Встречи и уточняет эталон их записей лучшим кадром.

    Args:
        tracker: ``FaceTracker`` узнавания - у него спрашивают скор лучшего кадра и снимок трека.
        refine: запись в хранилище (:data:`Refine`, см. :func:`refine_for`). ``None`` - уточнения нет вовсе.
        resnap: замена снимка встречи (:data:`Resnap`, см. :func:`resnap_for`). ``None`` - снимки остаются как есть.
        min_score_gain: см. :data:`DEFAULT_MIN_SCORE_GAIN`.
        log_fn: ``callable(level, msg)``; исключений не бросает (``FaceRecognizer._log``).
    """

    def __init__(
        self,
        tracker: Any,
        refine: Optional[Refine] = None,
        *,
        resnap: Optional[Resnap] = None,
        min_score_gain: float = DEFAULT_MIN_SCORE_GAIN,
        log_fn: Optional[Callable[[str, str], None]] = None,
    ) -> None:
        self._tracker = tracker
        self._refine = refine
        self._resnap = resnap
        self._min_score_gain = float(min_score_gain)
        self._log = log_fn if log_fn is not None else (lambda level, msg: None)
        self._tracks: Dict[int, _Written] = {}
        #: Принятые уточнения по исходу хранилища; отказы - одним числом (исход отказа - в строке журнала).
        self._taken = {REFINE_REPLACED: 0, REFINE_ENROLLED: 0}
        self._rejected_total = 0
        self._snapshots_total = 0

    def started(self, encounter: Any, match: Any) -> None:
        """Встреча записана: трек ``encounter`` принадлежит записи ``match`` и положил в неё свой вектор."""
        score = self._tracker.best_score(encounter.track_id)
        if self._refine is None or score is None:
            return
        self._tracks[encounter.track_id] = _Written(
            person_id=match.person_id,
            name=match.name or '',
            encounter_no=int(match.encounter_count),
            embedding=encounter.embedding,
            score=score,
            face_px=float(encounter.max_face_px),
        )

    def step(self) -> None:
        """Раз в кадр: закрытые треки забыть, у живых проверить, не появился ли кадр заметно лучше записанного."""
        for track_id, written in list(self._tracks.items()):
            score = self._tracker.best_score(track_id)
            if score is None:
                del self._tracks[track_id]
            elif score >= written.score + self._min_score_gain:
                self._offer(written, self._tracker.snapshot(track_id), score)

    def _offer(self, written: _Written, snapshot: Any, score: float) -> None:
        """Отнести вектор лучшего кадра в галерею записи. Планка ``written.score`` поднимается при любом исходе:
        отказ хранилища не повторяется на каждом кадре, следующая попытка - когда кадр станет ещё лучше."""
        written.score = score
        if snapshot is None or not snapshot.best or snapshot.best[0].embedding is None:
            return  # лучший кадр без вектора (бюджет эмбеддера, сбой): уточнять нечем
        try:
            verdict, similarity = self._refine(written.person_id, snapshot.embedding, replaces=written.embedding)
        except Exception as exc:  # noqa: BLE001 — сбой диска не роняет кадр, как и запись Встречи
            self._log('error', f'refine_gallery failed: {exc!r}')
            return
        who = written.name or 'незнакомец'
        face_px = float(snapshot.max_face_px)
        if verdict not in self._taken:
            self._rejected_total += 1
            self._log('info', f'Эталон не уточнён: {who} (person={written.person_id[:8]} '
                              f'face={face_px:.0f}px sim={similarity:.3f} {verdict})')
            return
        self._taken[verdict] += 1
        self._log('info', f'🎯 Эталон уточнён: {who} (person={written.person_id[:8]} '
                          f'face={written.face_px:.0f}->{face_px:.0f}px sim={similarity:.3f} {verdict})')
        written.embedding = snapshot.embedding
        written.face_px = face_px
        self._retake(written, snapshot.best[0].crop)

    def _retake(self, written: _Written, crop: Any) -> None:
        """Снимок встречи - тем же кадром, что стал эталоном. Только после принятого вектора: кадр, не узнанный как
        эта запись, её снимком не становится."""
        if self._resnap is None or crop is None:
            return
        try:
            retaken = self._resnap(written.person_id, written.encounter_no, crop, written.face_px)
        except Exception as exc:  # noqa: BLE001 — сбой диска не роняет кадр
            self._log('error', f'refine_snapshot failed: {exc!r}')
            return
        if retaken:
            self._snapshots_total += 1

    def stats(self) -> Dict[str, int]:
        """Счётчики для ``FaceRecognizer.stats``: сколько эталонов заменено, дописано, сколько отказов и сколько
        снимков встреч заменено лучшим кадром."""
        return {
            'refine_replaced_total': self._taken[REFINE_REPLACED],
            'refine_enrolled_total': self._taken[REFINE_ENROLLED],
            'refine_rejected_total': self._rejected_total,
            'refine_snapshots_total': self._snapshots_total,
        }


__all__ = ['DEFAULT_MIN_SCORE_GAIN', 'TrackRefiner', 'refine_for', 'resnap_for']

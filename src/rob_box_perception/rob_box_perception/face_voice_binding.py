"""Доказательство «этот голос — это лицо в кадре» (issue #4357, ADR-0123 §6).

Правило ADR-0123 §6 было «голос опознан + в ПОСЛЕДНЕМ кадре ровно одно лицо → имя голоса этому лицу». На роботе
04.11.2026 оно отдало имя «Дэнчик» и ``speaker_id`` его голоса напечатанному фото на кресле (запись ``566331d3``):
Дэнчик говорил рядом, вне кадра, а единственным лицом в кадре было фото. Одно лицо в кадре — не доказательство, что
говорит оно.

Здесь решение принимает код по наблюдениям кадра, а не по одному снимку. Привязка — только когда сошлись все три
признака:

1. **Одно лицо всё окно фразы.** Во ВСЕХ кадрах окна ``window_sec`` перед результатом голоса — не больше одного лица,
   и все узнанные — одна запись; таких кадров не меньше ``min_frames``. Два человека по очереди — не «одно лицо».
2. **Лицо говорит.** Рот этого лица менялся за окно: отношение ширины рта к расстоянию между глазами (5 точек
   RetinaFace, ``det['landmarks']``) гуляет не меньше чем на ``min_mouth_spread``. Отношение не зависит от масштаба,
   сдвига и (в первом приближении) поворота головы — фото, которое качается вместе с роботом, его не меняет, а речь
   меняет. Точек нет — доказательства нет, привязки нет.
3. **Повторилось.** Пункты 1–2 выполнились для той же пары «голос — лицо» в ``confirmations`` разных фразах,
   разнесённых не меньше чем на окно (окна не перекрываются — наблюдения независимы). Та же проверка с другим
   лицом сбрасывает счёт. Исключение — фраза регистрации (``self_introduced=True``, ``SpeakerResult.source ==
   "register"``: человек сам назвал имя, голос записан из этой фразы): ей хватает ОДНОГО подтверждения. Пункты 1–2
   для неё не смягчаются.

Порог рта (``DEFAULT_MIN_MOUTH_SPREAD``) взят по замеру на роботе (issue #4538); остальные пороги выбраны
рассуждением. Измеренный разброс рта пишется в причину отказа (:attr:`BindingVerdict.detail`), по логу
``vision-face`` его можно сверить с живыми людьми и с фото.

Голосу без имени (ADR-0164 §4.2, #3781) нужно то же доказательство; имени лицу он не даёт, только связь.

Чистый модуль: ни ROS, ни хранилища; время передаёт вызывающий. Можно ли записать доказанную пару, решает
:func:`store_veto`, пишет ``face_store.link_voice``; зовёт их ``FaceRecognizer.note_voice_identification``.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Deque, Dict, List, Optional, Sequence, Tuple

#: Сколько кадров окна должно содержать то самое лицо: тик ноды ~0.5 с, окно 6 с — до 12 кадров.
DEFAULT_MIN_FRAMES = 4

#: Минимальный разброс отношения «ширина рта / расстояние между глазами» за окно, доля медианы. Замер на роботе
#: 07–08.11.2026 (issue #4538): фото на кресле ≤ 0.042 (n=6), живое лицо 0.030–0.125 (n=13). Прежние 0.10 стояли
#: выше медианы живого лица и резали людей (слияний=0 за 13 ч); 0.06 отсекает фото и пропускает живых.
DEFAULT_MIN_MOUTH_SPREAD = 0.06

#: Сколько независимых фраз должно подтвердить пару «голос — лицо», прежде чем имя ляжет в галерею.
DEFAULT_CONFIRMATIONS = 3

#: Причины вердикта (они же ключи счётчиков ``FaceRecognizer.stats``).
STALE = 'stale'
NO_FACE = 'no_face'
MULTI_FACE = 'multi_face'
NOT_SPEAKING = 'not_speaking'
PENDING = 'pending'
BIND = 'bind'
#: Отказы после вердикта ``BIND`` — по хранилищу (:func:`store_veto`).
CONFLICT = 'conflict'
NAMED_OTHER = 'named_other'

#: Причина → ключ счётчика в ``FaceRecognizer.stats()`` (issue #2748: сводка говорит, ПОЧЕМУ слияний 0).
STAT_KEYS: Dict[str, str] = {
    STALE: 'voice_merge_skip_stale',
    NO_FACE: 'voice_merge_skip_no_face',
    MULTI_FACE: 'voice_merge_skip_multi_face',
    CONFLICT: 'voice_merge_skip_conflict',
    NOT_SPEAKING: 'voice_merge_skip_not_speaking',
    PENDING: 'voice_merge_pending',
    NAMED_OTHER: 'voice_merge_skip_named_other',
}

#: Индексы 5 точек лица в плоском списке ``landmarks`` (x, y попарно): глаза, нос, углы рта.
_LEFT_EYE, _RIGHT_EYE, _MOUTH_LEFT, _MOUTH_RIGHT = 0, 1, 3, 4


@dataclass(frozen=True)
class BindingVerdict:
    """Исход проверки: ``kind`` — одна из причин модуля; ``person_id`` — лицо окна (если оно одно); ``detail`` —
    человекочитаемые числа для лога (разброс рта, счёт подтверждений)."""

    kind: str
    person_id: Optional[str] = None
    detail: str = ''


@dataclass(frozen=True)
class _Frame:
    ts: float
    person_ids: Tuple[Optional[str], ...]
    mouth_ratios: Tuple[Optional[float], ...]


def mouth_ratio(landmarks: Any, frame_w: int, frame_h: int) -> Optional[float]:
    """Ширина рта / расстояние между глазами по 5 точкам лица (normalized [0,1] в координатах кадра).

    ``None`` — точек нет, их не 10 чисел или глаза слиплись (вырожденная детекция).
    """
    if landmarks is None:
        return None
    try:
        pts = [float(v) for v in landmarks]
    except (TypeError, ValueError):
        return None
    if len(pts) != 10:
        return None

    def point(i: int) -> Tuple[float, float]:
        return pts[2 * i] * frame_w, pts[2 * i + 1] * frame_h

    eyes = math.dist(point(_LEFT_EYE), point(_RIGHT_EYE))
    if eyes < 1e-6:
        return None
    return math.dist(point(_MOUTH_LEFT), point(_MOUTH_RIGHT)) / eyes


def mouth_spread(ratios: Sequence[float]) -> Optional[float]:
    """Разброс отношения рта за окно, доля медианы. Пять и больше отсчётов — без крайних (одиночный выброс детектора
    не делает фото говорящим). ``None`` — отсчётов меньше двух."""
    vals = sorted(ratios)
    if len(vals) < 2:
        return None
    if len(vals) >= 5:
        vals = vals[1:-1]
    median = vals[len(vals) // 2]
    if median <= 0:
        return None
    return (vals[-1] - vals[0]) / median


class VoiceFaceBinding:
    """Кадры последних секунд и счёт подтверждений пары «голос — лицо» (issue #4357)."""

    def __init__(
        self,
        *,
        window_sec: float,
        min_frames: int = DEFAULT_MIN_FRAMES,
        min_mouth_spread: float = DEFAULT_MIN_MOUTH_SPREAD,
        confirmations: int = DEFAULT_CONFIRMATIONS,
    ) -> None:
        self._window = float(window_sec)
        self._min_frames = max(1, int(min_frames))
        self._min_spread = float(min_mouth_spread)
        self._confirmations = max(1, int(confirmations))
        self._frames: Deque[_Frame] = deque()
        #: speaker_id → (person_id, сколько фраз подтвердили, время последнего подтверждения).
        self._candidates: Dict[str, Tuple[str, int, float]] = {}
        #: Сколько раз голос НЕ привязан, по причинам (:data:`STAT_KEYS`).
        self.skips: Dict[str, int] = {kind: 0 for kind in STAT_KEYS}

    def count(self, kind: str) -> None:
        """Отказ ``kind`` в счётчик (вердикты :meth:`judge` считает сам; отказы хранилища — вызывающий)."""
        self.skips[kind] += 1

    def stats(self) -> Dict[str, int]:
        """Счётчики отказов под ключами ``FaceRecognizer.stats()``."""
        return {STAT_KEYS[kind]: n for kind, n in self.skips.items()}

    def note_frame(
        self,
        ts: float,
        person_ids: Sequence[Optional[str]],
        mouth_ratios: Sequence[Optional[float]] = (),
    ) -> None:
        """Кадр: по одному ``person_id`` (``None`` — не узнан) и отношению рта на детекцию. Пустой кадр тоже кадр:
        «в окне никого» отличается от «камера молчит»."""
        ratios = tuple(mouth_ratios) + (None,) * (len(person_ids) - len(mouth_ratios))
        self._frames.append(_Frame(float(ts), tuple(person_ids), ratios[:len(person_ids)]))
        while self._frames and ts - self._frames[0].ts > self._window:
            self._frames.popleft()

    def judge(self, speaker_id: str, ts: float, *, self_introduced: bool = False) -> BindingVerdict:
        """Вердикт по голосу ``speaker_id``, опознанному в момент ``ts``; подтверждения и отказы считает здесь же.

        ``self_introduced`` — человек только что сам назвал имя (фраза регистрации): хватает одного подтверждения,
        прочие условия (одно лицо, кадры, рот) те же.
        """
        verdict = self._verdict(speaker_id, ts, self_introduced)
        if verdict.kind != BIND:
            self.count(verdict.kind)
        return verdict

    def _verdict(self, speaker_id: str, ts: float, self_introduced: bool = False) -> BindingVerdict:
        frames = [f for f in self._frames if ts - self._window <= f.ts <= ts]
        if not frames:
            return BindingVerdict(STALE)
        sole = self._sole_person(frames)
        if not isinstance(sole, str):
            return sole
        spread = self._speaking_spread(frames, sole)
        if spread is None or spread < self._min_spread:
            shown = 'нет точек рта' if spread is None else f'{spread:.3f}'
            return BindingVerdict(NOT_SPEAKING, sole, f'рот={shown} < {self._min_spread:.2f}')
        return self._confirm(speaker_id, sole, ts, spread, 1 if self_introduced else self._confirmations)

    def _sole_person(self, frames: List[_Frame]) -> Any:
        """Единственная запись окна (``str``) или вердикт отказа: нет лица / не одно лицо."""
        if any(len(f.person_ids) > 1 for f in frames):
            return BindingVerdict(MULTI_FACE)
        known = {pid for f in frames for pid in f.person_ids if pid is not None}
        if len(known) > 1:
            return BindingVerdict(MULTI_FACE, detail='разные лица в окне')
        if not known:
            return BindingVerdict(NO_FACE)
        person_id = known.pop()
        seen = sum(1 for f in frames if person_id in f.person_ids)
        if seen < self._min_frames:
            return BindingVerdict(NOT_SPEAKING, person_id, f'кадров с лицом {seen} < {self._min_frames}')
        return person_id

    @staticmethod
    def _speaking_spread(frames: List[_Frame], person_id: str) -> Optional[float]:
        ratios = [
            r for f in frames for pid, r in zip(f.person_ids, f.mouth_ratios)
            if pid == person_id and r is not None
        ]
        return mouth_spread(ratios)

    def _confirm(self, speaker_id: str, person_id: str, ts: float, spread: float, needed: int) -> BindingVerdict:
        prev = self._candidates.get(speaker_id)
        if prev is None or prev[0] != person_id:
            count, last = 1, ts
        elif ts - prev[2] >= self._window:
            count, last = prev[1] + 1, ts
        else:
            count, last = prev[1], prev[2]  # то же окно — не новое доказательство
        self._candidates[speaker_id] = (person_id, count, last)
        detail = f'рот={spread:.3f} подтверждений {count}/{needed}'
        if count < needed:
            return BindingVerdict(PENDING, person_id, detail)
        self._candidates.pop(speaker_id, None)
        return BindingVerdict(BIND, person_id, detail)


def _voice_label(speaker_id: str, name: str) -> str:
    """Голос в строке лога: ``5ecfb277 «Михаил»`` или ``5ecfb277 без имени``."""
    return f'{speaker_id[:8]} «{name}»' if name else f'{speaker_id[:8]} без имени'


def skip_note(verdict: BindingVerdict, speaker_id: str, name: str) -> Optional[str]:
    """Строка лога для отказа с числами (рот, подтверждения) — по ней калибруются пороги; прочим — ``None``."""
    if verdict.kind not in (NOT_SPEAKING, PENDING) or not verdict.person_id:
        return None
    what = 'не связаны — лицо не говорило' if verdict.kind == NOT_SPEAKING else 'ждём ещё фраз'
    return (f'[слияние] голос {_voice_label(speaker_id, name)} и лицо {verdict.person_id[:8]}: {what} '
            f'({verdict.detail}).')


def bound_note(verdict: BindingVerdict, speaker_id: str, name: str) -> str:
    """Строка лога о записанной паре: у голоса с именем лицо получило имя, у голоса без имени - только связь."""
    face, proof = str(verdict.person_id)[:8], f'одно лицо всё окно, рот двигался, {verdict.detail}'
    if name:
        return f'🔗 Лицо {face} = «{name}» (по голосу {speaker_id[:8]}: {proof}).'
    return f'🔗 Лицо {face} и голос {_voice_label(speaker_id, name)} — один человек ({proof}).'


def _rival_voice(record: Dict[str, Any], speaker_id: str, name: str, gone: Callable[[str], bool]) -> Optional[str]:
    """Другой живой голос лица, которому этот уступает: голосу с именем помеха только голос с именем."""
    voices = [record.get('speaker_id')] if name else [record.get('speaker_id'), record.get('unnamed_voice')]
    return next((voice for voice in voices if voice and voice != speaker_id and not gone(voice)), None)


def store_veto(store: Any, person_id: str, speaker_id: str, name: str,
               gone: Callable[[str], bool]) -> Optional[Tuple[str, str]]:
    """Почему доказанную пару нельзя записать в галерею: ``(причина, строка лога)`` или ``None`` — можно.

    Голос уже привязан к другому лицу — разбор дублей голосовых профилей живёт отдельно (ADR-0123 §9.1). Записи нет —
    тоже нельзя. У лица уже другое имя или другой голос с именем — не перетираем (issue #4357: имя «Литвин»,
    поставленное Шифу руками, голос Дэнчика перетёр бы при следующей фразе).

    Связь с голосом без имени (#3781) мягкая: голосу с именем она не помеха, а сам он (``name`` пустое) уступает любому
    другому голосу лица. Удалённый голос (``gone(speaker_id)``) места не держит.
    """
    existing = store.find_by_speaker(speaker_id)
    if existing is not None and existing != person_id:
        return CONFLICT, (f'Голос {speaker_id[:8]} уже привязан к лицу {existing[:8]}, а в кадре {person_id[:8]} — '
                          f'слияние пропущено (дубли профилей, ADR-0123 §9.1).')
    record = next((p for p in store.people() if p.get('person_id') == person_id), None)
    if record is None:
        return NAMED_OTHER, f'Лица {person_id[:8]} нет в галерее — голос {_voice_label(speaker_id, name)} не привязан.'
    face_name = str(record.get('name') or '')
    rival = _rival_voice(record, speaker_id, name, gone)
    other_name = bool(name and face_name) and face_name.strip().lower() != name.strip().lower()
    if rival is None and not other_name:
        return None
    refusal = (f'имя «{name}» голосом не перетираю (issue #4357)' if name
               else f'голос {_voice_label(speaker_id, name)} не связываю')
    return NAMED_OTHER, f'Лицо {person_id[:8]} уже «{face_name or "?"}» (голос {str(rival or "-")[:8]}) — {refusal}.'


__all__ = [
    'BIND', 'BindingVerdict', 'CONFLICT', 'MULTI_FACE', 'NAMED_OTHER', 'NOT_SPEAKING', 'NO_FACE', 'PENDING',
    'STALE', 'STAT_KEYS', 'VoiceFaceBinding', 'bound_note', 'mouth_ratio', 'mouth_spread', 'skip_note', 'store_veto',
]

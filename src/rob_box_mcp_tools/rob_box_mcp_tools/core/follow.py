"""Ехать за человеком (#6036): удержать его от кадра к кадру и решить, когда он потерян.

Модуль без ROS. Точки человека в кадре карты считает тул (``tools.follow``) так же, как подъезд (``core.approach``):
глубина, а без неё - бокс и лидар. Здесь - только удержание:

* :class:`Track` - где человек был в последний раз, его скорость по последним точкам и когда его видели;
* :func:`associate` - какое из свежих наблюдений - он: то же лицо (``candidate_id``), иначе ближайшее к предсказанной
  точке в воротах, которые растут со временем без наблюдений (человек идёт до :data:`GATE_SPEED_MPS`);
* :func:`lost` - не видели дольше :data:`LOST_S`: стоп и фраза.

Почему по положению, а не по лицу: человек, за которым едут, идёт от робота - лица в кадре нет, есть только
``person`` YOLO. Лицо узнаётся в начале (по имени) и помогает, если снова в кадре.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import NamedTuple, Optional, Sequence, Tuple

Vec2 = Tuple[float, float]

#: Человека не видно дольше - потерян: стоп, цель Nav2 снимается. В карточке #6036 было «~1,5 с», но стенд 16.12.2026
#: показал: наблюдения человека идут 2 в секунду, а когда он поворачивается и начинает идти - провал до 3 с (0, 0, 0
#: наблюдений в секунду при живом кадре); с 2 с слежение терялось на первом шаге человека три раза из трёх. Пока
#: человека нет, робот едет к последней цели - она за дистанцию до места, где его видели последний раз, - и не дальше.
#: С 4 с слежение тоже терялось: провал на стенде длился 4 с и больше (замер подписчиком рядом: 0, 0, 0, 0 наблюдений
#: в секунду, потом снова 2 в секунду), а за 6 с человек на ходу уходит из ворот не дальше их предела.
LOST_S = 6.0
#: Ворота совпадения: наблюдение дальше от предсказанной точки - другой человек, м.
GATE_M = 0.8
#: Насколько ворота растут за секунду без наблюдений: быстрый шаг человека с запасом, м/с.
GATE_SPEED_MPS = 1.6
#: Дольше без наблюдений ворота не растут: за пару секунд рядом окажется кто угодно.
GATE_MAX_AGE_S = 1.5
#: Сглаживание скорости человека: новая оценка весит столько.
VELOCITY_WEIGHT = 0.5
#: Скорость по двум точкам ближе по времени не считается: дрожание детектора дало бы метры в секунду.
MIN_VELOCITY_DT_S = 0.15
#: Предсказание дальше не тянется: человек мог остановиться.
MAX_PREDICT_S = 1.0


class Candidate(NamedTuple):
    """Наблюдение-кандидат: точка в карте, время кадра, улика лица (``candidate_id``, может быть пустой)."""

    point: Vec2
    stamp: float
    candidate_id: str = ""


@dataclass(frozen=True)
class Track:
    """Человек, за которым едем: последняя точка (карта), время её кадра, скорость, улика лица и когда его видели
    (``seen_at`` - часы тула)."""

    point: Vec2
    stamp: float
    seen_at: float
    velocity: Vec2 = (0.0, 0.0)
    candidate_id: str = ""


def predict(track: Track, stamp: float) -> Vec2:
    """Где человек на момент кадра ``stamp`` по последней точке и скорости (не дальше :data:`MAX_PREDICT_S`)."""
    dt = min(MAX_PREDICT_S, max(0.0, stamp - track.stamp))
    return track.point[0] + track.velocity[0] * dt, track.point[1] + track.velocity[1] * dt


def gate(track: Track, stamp: float) -> float:
    """Радиус ворот для кадра ``stamp``, м."""
    age = min(GATE_MAX_AGE_S, max(0.0, stamp - track.stamp))
    return GATE_M + GATE_SPEED_MPS * age


def _same_face(track: Track, candidate: Candidate) -> bool:
    ours, theirs = track.candidate_id, candidate.candidate_id
    return bool(ours and theirs) and (ours.startswith(theirs) or theirs.startswith(ours))


def associate(track: Track, candidates: Sequence[Candidate]) -> Optional[Candidate]:
    """Наблюдение того же человека или ``None``.

    То же лицо в двойных воротах - он (лицо надёжнее положения, а точка лица и тела расходятся). Иначе - ближайшее к
    предсказанной точке в воротах; два человека рядом - ближайший к тому, где был наш.
    """
    best: Optional[Candidate] = None
    best_distance = math.inf
    for candidate in candidates:
        expected = predict(track, candidate.stamp)
        distance = math.hypot(candidate.point[0] - expected[0], candidate.point[1] - expected[1])
        limit = gate(track, candidate.stamp)
        if _same_face(track, candidate) and distance <= 2.0 * limit:
            return candidate
        if distance <= limit and distance < best_distance:
            best, best_distance = candidate, distance
    return best


def advance(track: Track, candidate: Candidate, seen_at: float) -> Track:
    """Трек после совпадения: новая точка, сглаженная скорость, улика лица (если пришла)."""
    dt = candidate.stamp - track.stamp
    velocity = track.velocity
    if dt >= MIN_VELOCITY_DT_S:
        measured = ((candidate.point[0] - track.point[0]) / dt, (candidate.point[1] - track.point[1]) / dt)
        velocity = (
            VELOCITY_WEIGHT * measured[0] + (1.0 - VELOCITY_WEIGHT) * track.velocity[0],
            VELOCITY_WEIGHT * measured[1] + (1.0 - VELOCITY_WEIGHT) * track.velocity[1],
        )
    if dt < 0.0:
        return replace(track, seen_at=seen_at)
    return Track(candidate.point, candidate.stamp, seen_at, velocity, candidate.candidate_id or track.candidate_id)


def lost(track: Track, now: float, limit_s: float = LOST_S) -> bool:
    """Не видели дольше ``limit_s`` по часам тула (а не по времени кадров: кадров может не быть вовсе)."""
    return now - track.seen_at > limit_s

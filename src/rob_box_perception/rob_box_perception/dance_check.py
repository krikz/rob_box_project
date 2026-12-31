"""Танцует ли человек так, как показали: кто отстал, у кого не та рука и кто не дотягивает (#7602).

Музыку играет сам робот и поэтому знает, какая идёт доля. Сначала он смотрит на одного и запоминает, куда на каждой доле
направлены его руки и ноги, — это образец, :class:`Sample`. Потом смотрит на всех и каждого сверяет с образцом,
:class:`Judge`. Сравнивает направления, а не точки: рост, место и расстояние до камеры не важны.

Ни темы, ни слов здесь нет (ADR-0148): на входе человек из ``people_pose`` и доля, на выходе :class:`Verdict`. Что
сказать и когда, решает тот, кто спрашивает. Проверено в симуляторе — ``docs/runbooks/hil-video.md``, «Робот-хореограф».
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from rob_box_perception.people_pose import JOINTS, Camera, Person

#: Что сравниваем: откуда и куда идёт кость. Сначала левая сторона, потом правая, в том же порядке.
_BONES = ("shoulder elbow", "elbow wrist", "hip knee", "knee ankle")
_LIMBS = tuple(
    tuple(JOINTS.index(f"{side}_{joint}") for joint in bone.split()) for side in ("left", "right") for bone in _BONES
)
_ARMS = np.array([0, 1, 4, 5])
#: Те же кости у того, кто перепутал руки: левая на месте правой. Ноги — как были.
_SWAPPED = np.array([4, 5, 2, 3, 0, 1, 6, 7])
#: Насколько модель должна быть уверена в обоих суставах кости.
_SEEN = 0.4

#: Сколько последних долей сверяем и сколько из них надо увидеть, чтобы судить.
WINDOW, ENOUGH = 8.0, 6.0
#: Отставание ищем в пределах доли в обе стороны: дальше — уже соседнее движение.
_SHIFTS = np.arange(-1.0, 1.001, 1 / 16)
_ON_TIME = len(_SHIFTS) // 2
#: Во сколько градусов промаха обходится доля отставания: без цены неподвижная поза «отставала» бы на что угодно.
_SHIFT_COSTS = 2.0
#: Кость, которая в танце стоит на месте, не сравниваем: разброс направлений, 0 — не шевелится.
_STILL = 0.05
#: Человек стоит, если его разброс — меньше такой части от образца.
_STANDS = 0.15
#: Перепутаны ли руки, видно только там, где левая и правая в образце разошлись хотя бы на столько градусов, — и если
#: таких наблюдений набралось хотя бы столько.
_APART, _APART_LEAST = 45.0, 8

#: С чего начинается замечание. Доли отставания, градусы недотянутых рук; «на месте» — насколько можно промахнуться.
LATE, LOW, IN_PLACE = 0.2, 18.0, 25.0
#: Меньше такой части движений на месте — что-то не так, даже если причина не ясна.
MATCH = 0.7
#: Рука поднята — от стольких градусов: у опущенной недотянуть нечего.
_RAISED = 60.0


@dataclass(frozen=True)
class Verdict:
    """Что видно за последние :data:`WINDOW` долей."""

    #: Какая часть движений там, где надо, и вовремя, 0…1.
    match: float
    #: На сколько долей отстаёт; меньше нуля — спешит.
    late: float
    #: Левая рука делает то, что должна правая.
    other_arm: bool
    #: На сколько градусов руки не дотянуты.
    low: float
    #: Стоит, когда надо танцевать: об остальном тогда судить не по чему.
    still: bool = False

    @property
    def trouble(self) -> str:
        """Главное: ``still``, ``other_arm``, ``late``, ``early``, ``low``, ``off`` — не так, а почему, не ясно, — или
        пусто. По одному: за двумя замечаниями не уследить."""
        if self.still:
            return "still"
        if self.other_arm:
            return "other_arm"
        if abs(self.late) >= LATE:
            return "late" if self.late > 0 else "early"
        if self.low >= LOW:
            return "low"
        return "" if self.match >= MATCH else "off"


def limbs(person: Person, camera: Optional[Camera] = None) -> np.ndarray:
    """Куда направлены кости человека, стоящего лицом: комплексные числа длины 1, угол — от отвеса вниз наружу.

    0° — рука висит, 90° — в сторону, 180° — вверх. Кость, которой не видно, — ``nan``. Камера робота смотрит вверх, и
    у края кадра отвес наклонён: с ``camera`` угол считается от настоящего отвеса.
    """
    points = np.asarray(person.points, dtype=float)
    out = np.full(len(_LIMBS), np.nan, dtype=complex)
    for place, (start, end) in enumerate(_LIMBS):
        if min(points[start, 2], points[end, 2]) < _SEEN:
            continue
        bone = points[end, :2] - points[start, :2]
        down = np.array([0.0, 1.0]) if camera is None else _down(camera, (points[start, :2] + points[end, :2]) / 2)
        along, across = bone @ down, bone @ np.array([down[1], -down[0]])  # вниз и вправо по кадру
        length = float(np.hypot(along, across))
        if length > 1.0:
            outward = across if place < len(_BONES) else -across  # лицом к камере: левая рука — справа
            out[place] = complex(along, outward) / length
    return out


def _down(camera: Camera, spot: np.ndarray) -> np.ndarray:
    """Куда в этом месте кадра смотрит отвес."""
    x, y = (spot[0] - camera.cx) / camera.fx, (spot[1] - camera.cy) / camera.fy
    up = np.array([(camera.up[0] - x * camera.up[2]) * camera.fx, (camera.up[1] - y * camera.up[2]) * camera.fy])
    return -up / np.hypot(*up)


class Sample:
    """Образец: как танцует тот, кто показывает. Танец повторяется каждые ``beats`` долей."""

    def __init__(self, beats: float) -> None:
        self.beats = float(beats)
        self._rows: List[Tuple[float, np.ndarray]] = []

    def learn(self, beat: float, seen: np.ndarray) -> None:
        self._rows.append((beat % self.beats, seen))

    def at(self, beats: np.ndarray) -> np.ndarray:
        """Где должны быть кости на этих долях: к форме ``beats`` — ещё одна ось, по кости. Не видели — ``nan``."""
        out = np.full((beats.size, len(_LIMBS)), np.nan, dtype=complex)
        known = np.array([beat for beat, _ in self._rows])
        for place in range(len(_LIMBS)):
            bone = np.array([seen[place] for _, seen in self._rows])
            seen = ~np.isnan(bone)
            if seen.sum() >= 2:
                out[:, place] = np.interp(beats.ravel(), known[seen], bone[seen], period=self.beats)
        return out.reshape(*beats.shape, len(_LIMBS))


class Judge:
    """Сверяет с образцом одного человека. Поправили — :meth:`forget`: старое не должно портить новое."""

    def __init__(self, sample: Sample) -> None:
        self._sample = sample
        self._rows: List[Tuple[float, np.ndarray]] = []

    def see(self, beat: float, seen: np.ndarray) -> None:
        self._rows = [row for row in self._rows if row[0] > beat - WINDOW]
        self._rows.append((beat, seen))

    def forget(self) -> None:
        self._rows = []

    def verdict(self) -> Optional[Verdict]:
        """``None`` — видел слишком мало, чтобы судить."""
        if not self._rows or self._rows[-1][0] - self._rows[0][0] < ENOUGH:
            return None
        beats = np.array([beat for beat, _ in self._rows])
        own = np.array([seen for _, seen in self._rows])
        swapped = own[:, _SWAPPED]
        wanted = self._sample.at(beats - _SHIFTS[:, None])  # сдвиг × кадр × кость
        spread = _spread(wanted[_ON_TIME])
        moves = spread > _STILL
        # В образце ничего не движется или то, что движется, не видно, — судить не о чем.
        if np.isnan(own[:, moves] * wanted[_ON_TIME][:, moves]).all():
            return None
        best, crossed = (_best(_turn(table, wanted)[:, :, moves]) for table in (own, swapped))
        other = _crossed(own, wanted[best], swapped, wanted[crossed])
        if other:
            best = crossed
        # Сдвиг на шестнадцатую долю глазом не увидеть, а быстрый взмах за это время проходит полпути.
        turns = np.fmin.reduce(_turn(own, wanted[_ON_TIME - 1 : _ON_TIME + 2])[:, :, moves], axis=0)
        return Verdict(
            match=float(np.nanmean(np.where(np.isnan(turns), np.nan, turns < IN_PLACE))),
            late=float(_SHIFTS[best]),
            other_arm=other,
            low=_low((swapped if other else own)[:, _ARMS], wanted[best][:, _ARMS]),
            still=bool(np.nanmean(_spread(own)[moves]) < _STANDS * np.nanmean(spread[moves])),
        )


def _best(turns: np.ndarray) -> int:
    """Номер сдвига, с которым промах меньше всего."""
    return int(np.argmin(np.nanmean(turns, axis=(1, 2)) + _SHIFT_COSTS * np.abs(_SHIFTS)))


def _crossed(own: np.ndarray, wanted: np.ndarray, swapped: np.ndarray, wanted_swapped: np.ndarray) -> bool:
    """Руки перепутаны: там, где левая и правая делают разное, наоборот — гораздо ближе к образцу."""
    apart = _turn(wanted, wanted[:, _SWAPPED])[:, _ARMS] > _APART
    straight = np.where(apart, _turn(own, wanted)[:, _ARMS], np.nan)
    other = np.where(apart, _turn(swapped, wanted_swapped)[:, _ARMS], np.nan)
    if min((~np.isnan(straight)).sum(), (~np.isnan(other)).sum()) < _APART_LEAST:
        return False
    return bool(np.nanmean(other) < 0.6 * np.nanmean(straight))


def _spread(table: np.ndarray) -> np.ndarray:
    """Насколько каждая кость меняет направление: 0 — не движется, 1 — смотрит во все стороны поровну."""
    seen, bones = ~np.isnan(table), np.nan_to_num(table)
    total = (bones / np.maximum(np.abs(bones), 1e-6)).sum(axis=0)
    return np.where(seen.any(axis=0), 1 - np.abs(total) / np.maximum(seen.sum(axis=0), 1), np.nan)


def _turn(seen: np.ndarray, wanted: np.ndarray) -> np.ndarray:
    """Угол между человеком и образцом, градусы."""
    return np.abs(np.degrees(np.angle(seen * np.conj(wanted))))


def _low(seen: np.ndarray, wanted: np.ndarray) -> float:
    """На сколько градусов ниже образца руки, которым положено быть поднятыми."""
    should, are = np.abs(np.degrees(np.angle(wanted))), np.abs(np.degrees(np.angle(seen)))
    short = np.where(should >= _RAISED, should - are, np.nan)
    return float(np.nanmedian(short)) if not np.isnan(short).all() else 0.0


__all__ = ["Judge", "Sample", "Verdict", "WINDOW", "limbs"]

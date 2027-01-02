"""Во что человек одет (#7610): числа, которыми сеть описывает его вид, и похож ли на него тот, кого увидел робот.

Модуль без ROS. Сеть - ``repvgg_a0_person_reid_512``: по рамке человека даёт 512 чисел, у одного и того же они близки и
спереди, и со спины. Проба на настоящих людях (PETS09-S2L1: 835 взглядов, 19 человек): если помнить десяток взглядов,
свой похож на себя не меньше чем на 0,5 в 98 случаях из 100 и на 0,7 - в 90; чужой ниже 0,5 - в 86 из 100, а выше 0,7 -
в четырёх: бывает и такая же куртка. Поэтому вид - подсказка к дороге человека (``core.follow_who``), а не судья.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from operator import mul
from typing import Iterable, Optional, Tuple

#: Похож не меньше этого - одет так же; меньше этого - иначе. Между ними вид ничего не говорит.
ALIKE = 0.7
UNLIKE = 0.5
#: Помнятся первые взгляды - какой он был, когда позвал, - и последние: повернулся, снял куртку, вышел на свет.
FIRST = 4
LAST = 6
#: Взгляды запоминаются не чаще этого, с: соседние кадры почти одинаковы.
BETWEEN_S = 0.9
#: Похожесть - среднее по стольким самым похожим взглядам, но не больше чем по половине: иначе один смазанный тянул бы
#: её вниз. Помнится меньше взглядов - судить рано.
CLOSEST = 3
#: Помнится столько - знакомы: видели его и спереди, и со спины.
KNOWN = 6


class Look:
    """Один взгляд на человека: единичный вектор. Два взгляда равны, только если это один и тот же."""

    __slots__ = ("numbers",)

    def __init__(self, numbers: Iterable[float]) -> None:
        numbers = tuple(float(value) for value in numbers)
        length = math.sqrt(sum(map(mul, numbers, numbers)))
        self.numbers = tuple(value / length for value in numbers) if length > 0.0 else numbers

    def like(self, other: "Look") -> float:
        """Насколько похожи: косинус, 1 - одно и то же."""
        return sum(map(mul, self.numbers, other.numbers))


@dataclass(frozen=True)
class Clothes:
    """Каким его помнят."""

    first: Tuple[Look, ...] = ()
    last: Tuple[Look, ...] = ()
    stamp: float = -math.inf

    @property
    def known(self) -> bool:
        """Знакомы ли: помнится достаточно взглядов."""
        return len(self.first) + len(self.last) >= KNOWN

    def like(self, look: Optional[Look]) -> Optional[float]:
        """Насколько взгляд похож на него; ``None`` - взгляда нет или помнится ещё мало."""
        kept = (*self.first, *self.last)
        if look is None or len(kept) < CLOSEST:
            return None
        count = min(CLOSEST, (len(kept) + 1) // 2)
        return sum(sorted((one.like(look) for one in kept), reverse=True)[:count]) / count

    def seen(self, look: Optional[Look], stamp: float) -> "Clothes":
        """Запомнить ещё один взгляд на него."""
        if look is None or stamp - self.stamp < BETWEEN_S:
            return self
        if len(self.first) < FIRST:
            return replace(self, first=(*self.first, look), stamp=stamp)
        return replace(self, last=(*self.last, look)[-LAST:], stamp=stamp)

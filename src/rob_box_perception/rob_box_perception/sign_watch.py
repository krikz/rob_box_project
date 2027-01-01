"""sign_watch.py - читать таблички на ходу, не дожидаясь вопроса (#7610, п. 4) - без ROS.

Владелец 26.12.2026 о надписях: «в контексте ну или в карте где такое было написано». По просьбе робот читает облаком,
и каждое чтение стоит денег; своё (:mod:`local_read`) не стоит ничего, поэтому робот читает всё, мимо чего едет, а слой
карты кладёт прочитанное на карту. Спросят «где было написано про огнетушитель?» - ответит, хотя читать его не просили.

:class:`SignWatch` решает, когда взглянуть и чему верить:

* смотрит раз в :data:`LOOK_EVERY_S`, только с нового места и не в развороте - кадр смазан;
* верит надписи, которую прочёл с двух взглядов одинаково и на одном месте: телевизор и догадка так не могут;
* мелкое - бумаги на столе, экран телефона - на карту не кладёт: буквы ниже :data:`LETTER_MIN_M` - не табличка;
* надписи, которую видит вскользь, не верит: крайние буквы такая теряет.
"""

from __future__ import annotations

import math
import re
from collections import deque
from typing import Any, Deque, Dict, List, NamedTuple, Optional, Sequence, Set, Tuple

from .map_layer.signs import part_of, same_text
from .read_agree import UNREAD
from .read_text import PLANE_MIN_WIDTH_M

#: Взгляд не чаще, с: чтение занимает ядро на две секунды, а робот за четыре проезжает метр.
LOOK_EVERY_S = 4.0
#: Новое место: сдвинулся или повернулся на столько с прошлого взгляда, м и рад.
NEW_PLACE_M = 0.5
NEW_TURN_RAD = math.radians(20.0)
#: Быстрее этого, рад/с, не смотрим: кадр в повороте смазан.
SPIN_MAX_RPS = 0.3
#: Буквы ниже, м, - не табличка.
LETTER_MIN_M = 0.02
#: Взгляды, среди которых ищем вторую такую же надпись: не старше, с.
REMEMBER_S = 30.0
#: Та же надпись: похожи буквы не меньше чем на столько и висит не дальше, м, плюс доля расстояния до неё: издали
#: глубина неточна.
SAME_TEXT = 0.85
SAME_PLACE_M = 0.3
SAME_PLACE_SHARE = 0.05


class Place(NamedTuple):
    """Где робот в одометрии: м, м, рад."""

    x: float
    y: float
    yaw: float


class Seen(NamedTuple):
    """Надпись одного взгляда: строка итога чтения, место в одометрии и над камерой, расстояние до неё и когда."""

    row: Dict[str, Any]
    spot: Tuple[float, float, float]
    away: float
    at: float


class SignWatch:
    """Чтение на ходу: когда смотреть и каким надписям верить."""

    def __init__(self) -> None:
        self._looked: Optional[Place] = None
        self._looked_at = -math.inf
        self._last: Optional[Place] = None
        self._last_at = -math.inf
        self._still_looks = 0
        self._memory: Deque[Seen] = deque(maxlen=200)

    def wants(self, place: Place, now: float) -> bool:
        """Пора ли взглянуть: ``place`` - где робот сейчас. Зовут раз в секунду или чаще."""
        spin = self._spin(place, now)
        self._last, self._last_at = place, now
        if now - self._looked_at < LOOK_EVERY_S or spin > SPIN_MAX_RPS:
            return False
        return self._still_looks < 2 or self._is_new(place)

    def _spin(self, place: Place, now: float) -> float:
        """Как быстро робот поворачивает, рад/с."""
        if self._last is None or now <= self._last_at:
            return 0.0
        return abs(_wrap(place.yaw - self._last.yaw)) / (now - self._last_at)

    def _is_new(self, place: Place) -> bool:
        """Ушёл ли робот с места прошлого взгляда."""
        was = self._looked
        if was is None:
            return True
        moved = math.hypot(place.x - was.x, place.y - was.y) > NEW_PLACE_M
        return moved or abs(_wrap(place.yaw - was.yaw)) > NEW_TURN_RAD

    def looked(
        self, place: Place, now: float, rows: Sequence[Dict[str, Any]], focal_px: float, height_px: int
    ) -> List[Dict[str, Any]]:
        """Взгляд с ``place``: надписи ``rows`` с местом от камеры (``spot``) → те, которым верим, - на карту."""
        self._still_looks = 1 if self._is_new(place) else self._still_looks + 1
        self._looked, self._looked_at = place, now
        fresh = [self._seen(row, place, now) for row in rows if _is_plate(row, focal_px, height_px)]
        while self._memory and now - self._memory[0].at > REMEMBER_S:
            self._memory.popleft()
        sure = [self._confirmed(one) for one in fresh]
        self._memory.extend(fresh)
        return [row for row in sure if row is not None]

    @staticmethod
    def _seen(row: Dict[str, Any], place: Place, now: float) -> Seen:
        """Надпись в одометрии: робот поедет дальше, а она останется на месте."""
        ahead, right = float(row["spot"]["ahead_m"]), float(row["spot"]["right_m"])
        x = place.x + ahead * math.cos(place.yaw) + right * math.sin(place.yaw)
        y = place.y + ahead * math.sin(place.yaw) - right * math.cos(place.yaw)
        return Seen(row, (x, y, float(row["spot"]["up_m"])), math.hypot(ahead, right), now)

    def _confirmed(self, one: Seen) -> Optional[Dict[str, Any]]:
        """Та же надпись там же в одном из прошлых взглядов - с текстом, которому верим."""
        said = [before.row["text"] for before in self._memory if _near(one, before)]
        text = _agreed(one.row["text"], said)
        return {**one.row, "text": text} if text else None


def _near(one: Seen, other: Seen) -> bool:
    """На одном ли месте висят: чем дальше до надписи, тем хуже известно где."""
    return math.dist(one.spot, other.spot) <= SAME_PLACE_M + SAME_PLACE_SHARE * max(one.away, other.away)


def _agreed(now: str, said: Sequence[str]) -> str:
    """Чему верим, если сейчас прочли ``now``, а раньше на этом месте - ``said``; не сошлось ни с чем - пусто."""
    torn = [was for was in said if _torn(now, was)]
    if torn:
        return max(torn, key=len)
    same = [was for was in said if same_text(now, was, SAME_TEXT)]
    if same:
        return max(same, key=lambda was: UNREAD not in was) if UNREAD in now else now
    if any(part_of(now, was) and _words(now) <= _words(was) for was in said):
        return now
    # издали прочли один номер, вблизи - и подпись под ним: верим пока номеру
    return max((was for was in said if part_of(was, now)), key=len, default="")


def _torn(now: str, was: str) -> bool:
    """Обрывок слова: «НАТ» из-за косяка, а раньше было «ДЕКАНАТ». Номер так не достраиваем."""
    numbered = any(char.isdigit() for char in now)
    return not numbered and part_of(now, was) and not _words(now) <= _words(was)


def _words(text: str) -> Set[str]:
    return set(re.findall(r"[^\W_]+", text.casefold()))


def _is_plate(row: Dict[str, Any], focal_px: float, height_px: int) -> bool:
    """Табличка ли это: место известно, видна не вскользь, и буквы крупные."""
    spot = row.get("spot") or {}
    if "ahead_m" not in spot:
        return False
    if spot["slope"] is None and spot["width_m"] >= PLANE_MIN_WIDTH_M:
        return False  # круче 60° к стене: от «СТОЛОВАЯ» остаётся «ТОЛОВ»
    distance = math.hypot(spot["ahead_m"], spot["right_m"], spot["up_m"])
    return float(row.get("letter") or 0.0) * height_px * distance / focal_px >= LETTER_MIN_M


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


__all__ = ["Place", "SignWatch"]

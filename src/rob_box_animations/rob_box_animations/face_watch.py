"""Кому робот смотрит в глаза: лицо, которое видит камера.

По звуку взгляд неточен: плата микрофонов стоит на роботе под неизвестным углом, а в комнате звук приходит и от стен. Лицо перед собой робот
видит с точностью до градуса, поэтому, когда говорят, глаза - на лице, а на звук - только если лица не видно. Молчат - поглядывает:
посмотрел, отвёл взгляд, посмотрел опять.

Лица приходят раза два в секунду, по одному сообщению на лицо (``VisionEvent``). Манекен, портрет и телевизор на паузе - тоже лица, но они не
шевелятся: на такого робот смотрит первые минуты, а дальше не замечает.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, List, Optional

#: Старше этого лицо уже не там, с; глаза едут к нему примерно столько.
FRESH_S, EASE_S = 1.5, 0.12
#: То же лицо - не дальше стольких градусов от места, где его видели, и не позже стольких секунд.
SAME_DEG, FORGET_S = 15.0, 60.0
#: Живой хоть раз за столько секунд сдвинется на столько градусов; нет - это портрет.
STILL_S, MOVES_DEG = 600.0, 3.0
#: Молча: смотрит столько, столько - по сторонам, с. Не видели дольше - человек подошёл заново.
LOOKS_S, AWAY_S, GONE_S = 6.0, 4.0, 4.0
#: Лиц несколько - глаза на ближнем, то есть широком; от того, на кого уже смотрят, уходят, если другой шире во столько раз.
STICKS = 1.4
#: Обзор передней камеры по горизонтали, градусы (``rob_box_mcp_tools.core.sightings.CAMERA_HFOV_DEG``), и как её зовёт детектор.
CAMERA_HFOV_DEG = 69.0
FRONT_CAMERA = 'camera_color_optical_frame'


def left_of_nose(cx: float) -> float:
    """Под каким углом от носа середина рамки, градусы: влево - плюс. ``cx`` - доля ширины кадра."""
    return math.degrees(math.atan((0.5 - cx) * 2.0 * math.tan(math.radians(CAMERA_HFOV_DEG) / 2.0)))


@dataclass
class _Face:
    """Одно лицо: где оно и какой ширины, в каком кадре и когда видели, когда подошло, когда с места ``still_deg`` сдвинулось и с какого
    мига видно без пропусков."""

    deg: float
    width: float
    frame: Any
    at: float
    met: float
    still_deg: float
    moved: float
    came: float

    def seen(self, deg: float, width: float, frame: Any, before: Any, now: float) -> None:
        """Опять оно, в кадре ``frame``; прошлый кадр - ``before``."""
        if self.frame != before:
            self.came = now
        if now - self.at > GONE_S:
            self.met = now
        if abs(deg - self.still_deg) > MOVES_DEG:
            self.still_deg, self.moved = deg, now
        self.deg, self.width, self.frame, self.at = deg, width, frame, now


class FaceWatch:
    """Помнит лица перед роботом и ведёт глаза за одним из них."""

    def __init__(self) -> None:
        self._faces: List[_Face] = []
        self._frame: Any = None  # последний кадр, где были лица, и прошлый
        self._before: Any = None
        self._main: Optional[_Face] = None
        self._eyes, self._eyes_at = 0.0, -math.inf

    def see(self, deg: float, width: float, frame: Any, now: float) -> None:
        """Лицо кадра ``frame``: угол от носа, влево - плюс, и ширина рамки, доля кадра. Двое рядом в одном кадре - двое."""
        if frame != self._frame:
            self._before, self._frame = self._frame, frame
        self._faces = [face for face in self._faces if now - face.at <= FORGET_S]
        others = [face for face in self._faces if face.frame != frame]
        known = min(others, key=lambda face: abs(face.deg - deg), default=None)
        if known is not None and abs(known.deg - deg) <= SAME_DEG:
            known.seen(deg, width, frame, self._before, now)
        else:
            self._faces.append(_Face(deg, width, frame, now, now, deg, now, now))

    def where(self, now: float) -> Optional[float]:
        """Куда смотреть, чтобы смотреть на лицо; не на кого - ``None``."""
        before, self._main = self._main, self._choose(now)
        if self._main is None:
            return None
        if before is None:  # смотреть было не на кого: сразу на него
            self._eyes = self._main.deg
        else:
            self._eyes += (self._main.deg - self._eyes) * (1.0 - math.exp(-max(0.0, now - self._eyes_at) / EASE_S))
        self._eyes_at = now
        return self._eyes

    def _choose(self, now: float) -> Optional[_Face]:
        """На кого смотреть: на ближнего. Мимо робота проходят и по двадцать градусов за кадр: на новом кадре того, на кого смотрели, нет, зато
        есть кто-то новый - это он и есть. Нет никого нового - моргнул детектор."""
        here = [face for face in self._faces if now - face.at <= FRESH_S and now - face.moved < STILL_S]
        last = self._main
        if last in here and last.frame != self._frame:
            here = [face for face in here if face.came > last.at] or [last]
        return max(here, key=lambda face: face.width * (STICKS if face is last else 1.0), default=None)

    def glances(self, now: float) -> bool:
        """Молчат: смотреть ли на лицо сейчас. Подошёл человек - сразу на него."""
        return self._main is not None and (now - self._main.met) % (LOOKS_S + AWAY_S) < LOOKS_S

"""Приседания перед камерой: поза по кадрам → насколько наклонены бедро и спина, и ход подхода (#7602).

С какой стороны человек стоит, неважно: лицом, боком, спиной. Стоя бедро видно целиком; присел — по высоте от него осталась доля, и
доля эта — косинус наклона. Сколько бедро занимает целиком, видно, пока человек стоит; помним недолго — он мог отойти.

Считает и решает, что сказать, тренер из sensorio (``watch``, те же слова, что у приложения). Здесь — глаза и ход подхода: дождаться,
пока человека видно целиком, отдавать тренеру углы и понять, что подход кончился. Ни ROS, ни процессов.

Проверено на роликах с чужими приседаниями — ``docs/research/2027-01-01-robot-counts-squats.md``.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Any, Callable, Deque, List, Mapping, NamedTuple, Optional, Sequence, Tuple

from rob_box_nav_common.people_pose import Camera, Person, PoseFrame

#: Сустав видно, если модель уверена в нём хотя бы настолько.
SEEN = 0.35
#: Стоит прямо: бедро по высоте - хотя бы такая доля спины. Стоя выходит около 0.8, в приседе - меньше трети.
UPRIGHT = 0.6
#: Стоя размер дрожит: целым считаем чуть меньше самого большого.
WHOLE = 0.95
#: Сколько помним, как человек стоял, с, и меньше скольких таких кадров углы не меряем.
MEMORY_S, FEWEST = 12.0, 4

#: Столько стоит прямо - можно начинать, с.
READY_S = 1.0
#: Сколько ждём, пока человек встанет, и как часто подсказываем, как встать, с.
LOOK_S, HINT_S = 60.0, 7.0
#: Не приседает столько - подход кончился, с; перед первым разом ждём дольше.
REST_S, FIRST_REST_S = 15.0, 30.0
#: Человека нет в кадре столько - ушёл, с.
LEFT_S = 6.0
#: Тот же человек: за кадр он сдвигается не дальше такой доли своего роста.
STEP = 0.6

READY = "Вижу тебя. Начинай!"
GOAL = "Всё, отдыхай."
NONE_SEEN = "Ни одного приседания не увидел."
#: Чего не хватает, чтобы начать, и что об этом сказать.
NOBODY, NO_KNEES, BENT = "nobody", "no_knees", "bent"
HINTS: Mapping[str, str] = {
    NOBODY: "Не вижу тебя. Встань передо мной.",
    NO_KNEES: "Отойди немного: не вижу коленей.",
    BENT: "Постой прямо: запомню, как ты стоишь.",
}
NEVER_SEEN = "Так и не увидел тебя целиком, считать не буду."


class Spans(NamedTuple):
    """Сколько по высоте занимают бедро и спина, в долях расстояния до человека."""

    thigh: float
    back: float


class Leans(NamedTuple):
    """Наклоны от отвеса, градусы: 0 - стоит, 90 - бедро параллельно полу."""

    thigh: float
    back: float


def spans(frame: PoseFrame, person: Person) -> Optional[Spans]:
    """``None`` - не видно плеч, таза или коленей или камера ещё не сказала, как стоит."""
    if frame.camera is None:
        return None

    def height(joint: str) -> Optional[float]:
        sides = [person.joint(f"{side}_{joint}") for side in ("left", "right")]
        seen = [_rise(frame.camera, x, y) for x, y, sure in sides if sure >= SEEN and 0 <= x <= frame.width and 0 <= y <= frame.height]
        return sum(seen) / len(seen) if seen else None

    shoulder, hip, knee = height("shoulder"), height("hip"), height("knee")
    if shoulder is None or hip is None or knee is None:
        return None
    return Spans(hip - knee, shoulder - hip)


def _rise(camera: Camera, x: float, y: float) -> float:
    """Насколько точка кадра выше камеры, в долях расстояния до неё по полу. Камера робота смотрит вверх, и отсчёт - от отвеса."""
    ray = ((x - camera.cx) / camera.fx, (y - camera.cy) / camera.fy, 1.0)
    tall = sum(one * other for one, other in zip(ray, camera.up))
    return tall / math.sqrt(max(1e-9, sum(one * one for one in ray) - tall * tall))


class Posture:
    """Наклоны одного человека от кадра к кадру."""

    def __init__(self) -> None:
        self._stood: Deque[Tuple[float, Spans]] = deque()

    def leans(self, now: float, seen: Spans) -> Optional[Leans]:
        """``None`` - стоя его видели ещё мало, и целого размера мы не знаем."""
        if upright(seen):
            self._stood.append((now, seen))
        while len(self._stood) > FEWEST and self._stood[0][0] < now - MEMORY_S:
            self._stood.popleft()
        if len(self._stood) < FEWEST:
            return None
        whole = [WHOLE * _tall(side) for side in zip(*(stood for _, stood in self._stood))]
        return Leans(*(math.degrees(math.acos(max(-1.0, min(1.0, span / size)))) for span, size in zip(seen, whole)))


def upright(seen: Spans) -> bool:
    """Стоит на прямых ногах. Наклонился вперёд - тоже: ноги при этом прямые."""
    return seen.thigh > 0 and seen.thigh >= UPRIGHT * seen.back


def _tall(values: Sequence[float]) -> float:
    """Из самых больших, но не самый: один кадр мог соврать."""
    return sorted(values)[int(0.9 * (len(values) - 1))]


class Session:
    """Один подход. Кадры - в :meth:`see`, слова тренера - в :meth:`told`; обратно - что сказать вслух, по порядку.

    ``send`` отдаёт тренеру кадр: секунда, бедро, спина. ``goal`` - сколько приседаний просили, 0 - пока не надоест."""

    def __init__(self, send: Callable[[float, Optional[Leans]], None], goal: int = 0) -> None:
        self._send = send
        self._goal = goal
        self._posture = Posture()
        self._last: Optional[Person] = None
        self._began: Optional[float] = None
        self._ready_at: Optional[float] = None
        self._steady_from: Optional[float] = None
        self._hinted_at = 0.0
        self._seen_at = 0.0
        self._busy_at = 0.0
        self.count = 0
        self.done = False

    @property
    def counting(self) -> bool:
        """Человек готов, считаем."""
        return self._ready_at is not None

    def see(self, frame: PoseFrame) -> List[str]:
        """Кадр камеры - и пустой тоже: что человек ушёл, видно только по кадру без него."""
        now = frame.stamp
        if self._began is None:
            self._began = self._hinted_at = now
        person = self._same(frame) if self.counting else _largest(frame)
        seen = spans(frame, person) if person is not None else None
        return self._count(now, person, seen) if self.counting else self._look(now, person, seen)

    def told(self, event: Mapping[str, Any]) -> List[str]:
        """Слово тренера: приседание или что поправить."""
        said = str(event.get("say") or "")
        if event.get("is") != "rep":
            return [said] if said and event.get("is") == "say" and not self.done else []
        if self.done:
            return []
        self.count = int(event["count"])
        self._busy_at = self._seen_at
        if self._goal and self.count >= self._goal:
            self.done = True
            return [f"{said}! {GOAL}"]
        return [f"{said}!"]

    def summary(self, run: Mapping[str, Any]) -> str:
        """Чем кончить: ``run`` - итог тренера."""
        if not self.counting:
            return NEVER_SEEN
        return str(run.get("say") or "") if self.count else NONE_SEEN

    def _look(self, now: float, person: Optional[Person], seen: Optional[Spans]) -> List[str]:
        missing = NOBODY if person is None else NO_KNEES if seen is None else "" if upright(seen) else BENT
        if missing:
            self._steady_from = None
        else:
            self._posture.leans(now, seen)
            self._steady_from = now if self._steady_from is None else self._steady_from
            if now - self._steady_from >= READY_S:
                self._last, self._ready_at, self._seen_at, self._busy_at = person, now, now, now
                return [READY]
        if now - self._began >= LOOK_S:
            self.done = True
        elif missing and now - self._hinted_at >= HINT_S:
            self._hinted_at = now
            return [HINTS[missing]]
        return []

    def _count(self, now: float, person: Optional[Person], seen: Optional[Spans]) -> List[str]:
        if seen is not None:
            self._last, self._seen_at = person, now
            self._send(now, self._posture.leans(now, seen))
        rest = REST_S if self.count else FIRST_REST_S
        self.done = self.done or now - self._seen_at >= LEFT_S or now - self._busy_at >= rest
        return []

    def _same(self, frame: PoseFrame) -> Optional[Person]:
        """Тот, кого считаем: рядом с прежним местом. Чужой, прошедший мимо, - не он."""
        x, y, tall = _place(self._last)
        near = [(math.dist(_place(one)[:2], (x, y)), one) for one in frame.people]
        gap, person = min(near, key=lambda pair: pair[0], default=(math.inf, None))
        return person if gap <= STEP * tall else None


def _place(person: Person) -> Tuple[float, float, float]:
    """Середина рамки и её высота."""
    left, top, right, bottom = person.box
    return (left + right) / 2, (top + bottom) / 2, bottom - top


def _largest(frame: PoseFrame) -> Optional[Person]:
    """Ближний к камере."""
    return max(frame.people, key=lambda person: _place(person)[2], default=None)


def row(now: float, leans: Optional[Leans]) -> str:
    """Строка программы ``watch``: секунда, голени, бёдра, спина; вперёд - плюс. Ног порознь так точно не видно - одна на двоих."""
    return f"{now:.3f},,,,," if leans is None else f"{now:.3f},,,{-leans.thigh:.1f},,{leans.back:.1f}"


def start_words(goal: int) -> str:
    """Что сказать сразу на просьбу."""
    wanted = f"Считаю до {goal}." if goal else "Считаю."
    return f"{wanted} Встань передо мной метрах в двух, чтобы я видел колени."


__all__ = ["Leans", "Posture", "Session", "Spans", "row", "spans", "start_words", "upright"]

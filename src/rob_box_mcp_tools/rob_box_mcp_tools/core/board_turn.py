"""Как плата микрофонов повёрнута на роботе: узнаём из разговоров (#7608, ADR-0137 §4). Без ROS.

Человек говорит перед камерой. Камера знает, с какой стороны он стоит, ухо - с какой стороны платы его слышно; разность и есть
поворот платы. Рулетка и помощник, который ходит по кругу, не нужны: камера и микрофоны в восьми сантиметрах друг от друга.

По одному разговору судить нельзя: говорить мог тот, кого в кадре нет. Поэтому копим и верим, только когда звук ходит за
человеком - объясняет услышанное во сто раз лучше, чем «звук всегда с одной стороны платы», как у вентилятора.
"""

from __future__ import annotations

import json
import math
import time
from collections import deque
from pathlib import Path
from typing import Callable, Deque, List, NamedTuple, Optional, Sequence, Tuple

import numpy as np

from rob_box_nav_common.heard_status import HeardStatus

#: Где узнанное переживает перезапуск: пишет ``face_sightings``, читает ``hear_around``.
PATH = "/data/ear/board_turn.json"
#: Ухо и камера вместе расходятся настолько, рад; столько отрезков - чужие: говорил не тот, кто в кадре.
SPREAD_RAD = math.radians(8.0)
STRANGERS = 0.3
#: Во сколько раз поворот должен объяснять услышанное лучше отговорок и со скольких отрезков судим.
SURE = 100.0
NEED, KEEP = 12, 200
#: Лицо и звук с того же места (оба ближе) - всё тот же довод: держим столько последних, иначе портрет под радио всех перекричит.
SAME_RAD, SAME_MOST = math.radians(5.0), 3
#: Фраза годится: говорили хотя бы столько секунд, лицо стояло на месте, а звук - из одной стороны. Речь длиннее
#: :data:`LONGEST_S` - не речь, а потерянное «замолчал».
SPOKEN_S, LONGEST_S = 1.0, 30.0
FACES, STILL_RAD = 3, math.radians(10.0)
ONE_SIDE, SIDE_RAD = 0.5, math.radians(10.0)

#: Где человек и где звук на плате, рад.
Pair = Tuple[float, float]


class Turn(NamedTuple):
    """Поворот платы на роботе."""

    yaw: float
    #: Плата лежит лицом вниз: её углы растут по часовой.
    mirrored: bool = False

    def on_robot(self, angle: float) -> float:
        """Угол платы - в осях робота: 0 - вперёд, плюс - влево, рад."""
        return math.remainder(self.yaw + (-angle if self.mirrored else angle), math.tau)


def solve(pairs: Sequence[Pair]) -> Optional[Turn]:
    """Поворот по парам «где человек, где звук на плате», рад. Не убедили - ``None``."""
    if len(pairs) < NEED:
        return None
    people, sounds = np.array(pairs).T
    straight, turn = _explained(people - sounds)
    mirrored, other_turn = _explained(people + sounds)
    one_side, _ = _explained(sounds)
    best = max(straight, mirrored)
    if best - max(min(straight, mirrored), one_side) < math.log(SURE):
        return None
    return Turn(turn) if straight > mirrored else Turn(other_turn, True)


def _explained(turns: np.ndarray) -> Tuple[float, float]:
    """Насколько все эти углы - один и тот же (логарифм правдоподобия) и какой."""
    guesses = np.radians(np.arange(360.0))
    away = np.angle(np.exp(1j * (turns[:, None] - guesses)))
    near = np.exp(-0.5 * np.square(away / SPREAD_RAD)) / (SPREAD_RAD * math.sqrt(math.tau))
    total = np.log((1.0 - STRANGERS) * near + STRANGERS / math.tau).sum(axis=0)
    return float(total.max()), float(np.angle(np.exp(1j * guesses[total.argmax()])))


def side(angles: Sequence[float]) -> Optional[float]:
    """С какой одной стороны платы звук, рад; отовсюду или ниоткуда - ``None``."""
    chance = np.asarray(angles)
    reach = round(SIDE_RAD / math.tau * len(chance))
    around = np.arange(-reach, reach + 1)
    top = int(chance.argmax())
    part = chance[(top + around) % len(chance)]
    if part.sum() < ONE_SIDE:
        return None
    return math.remainder((top + float((part * around).sum() / part.sum())) * math.tau / len(chance), math.tau)


def _with(pairs: Sequence[Pair], fresh: Pair) -> List[Pair]:
    """Пары и ещё одна; с одного места остаются :data:`SAME_MOST` последних."""
    kept = list(pairs)
    same = [pair for pair in kept if all(abs(math.remainder(old - new, math.tau)) < SAME_RAD for old, new in zip(pair, fresh))]
    if len(same) >= SAME_MOST:
        kept.remove(same[0])
    return [*kept, fresh][-KEEP:]


class Talks:
    """Разговоры перед камерой: копит пары, решает и помнит решённое. ``path`` - где переждать перезапуск."""

    def __init__(self, path: Optional[Path], log: Callable[[str, str], None], clock: Callable[[], float] = time.time) -> None:
        self._path = path
        self._log = log
        self._clock = clock
        self._faces: Deque[Tuple[float, float]] = deque(maxlen=200)
        #: Когда человек начинал и кончал говорить; говорит сейчас - конца ещё нет.
        self._speech: Deque[List[float]] = deque(maxlen=50)
        self.turn, self._pairs = _read(path)

    def on_face(self, bearing: float) -> None:
        """Лицо в кадре: угол от носа робота, плюс - влево, рад."""
        self._faces.append((self._clock(), bearing))

    def on_vad(self, speaking: bool) -> None:
        """Человек заговорил или замолчал."""
        now = self._clock()
        if speaking:
            self._speech.append([now, now + LONGEST_S])
        elif self._speech:
            self._speech[-1][1] = min(self._speech[-1][1], now)

    def on_heard(self, status: HeardStatus) -> None:
        """С какой стороны только что говорили (``/audio/voice``); был это разговор с тем, кто в кадре, - ещё одна пара."""
        began = status.ended - status.seconds
        faces = [bearing for at, bearing in self._faces if began <= at <= status.ended]
        spoken = sum(max(0.0, min(end, status.ended) - max(start, began)) for start, end in self._speech)
        sound = side(status.angles)
        if len(faces) < FACES or max(faces) - min(faces) > STILL_RAD or spoken < SPOKEN_S or sound is None:
            return
        self._pairs = _with(self._pairs, (sum(faces) / len(faces), sound))
        found = solve(self._pairs)
        if found is not None and (self.turn is None or abs(math.remainder(found.yaw - self.turn.yaw, math.tau)) > SPREAD_RAD):
            way = ", и лежит лицом вниз" if found.mirrored else ""
            self._log("info", f"👂 плата микрофонов повёрнута на {math.degrees(found.yaw):.0f}°{way}: узнал по разговорам, {len(self._pairs)}")
        self.turn = found or self.turn
        self._save()

    def _save(self) -> None:
        if self._path is None:
            return
        turn = None if self.turn is None else {"yaw": round(self.turn.yaw, 4), "mirrored": self.turn.mirrored}
        pairs = [[round(value, 3) for value in pair] for pair in self._pairs]
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            fresh = self._path.with_suffix(".new")
            fresh.write_text(json.dumps({"turn": turn, "pairs": pairs}), encoding="utf-8")
            fresh.replace(self._path)
        except OSError as error:
            self._log("warning", f"👂 поворот платы не записан: {error}")


def _read(path: Optional[Path]) -> Tuple[Optional[Turn], List[Pair]]:
    """Решённое и накопленное; файла нет или он битый - с нуля."""
    try:
        data = json.loads(path.read_text(encoding="utf-8")) if path is not None else {}
        turn = Turn(float(data["turn"]["yaw"]), bool(data["turn"]["mirrored"])) if data.get("turn") else None
        pairs: List[Pair] = []
        for person, sound in data.get("pairs", ()):
            pairs = _with(pairs, (float(person), float(sound)))
        return turn, pairs
    except (OSError, ValueError, KeyError, TypeError):
        return None, []


def known(path: str = PATH) -> Optional[Turn]:
    """Поворот платы, если разговоров уже хватило."""
    return _read(Path(path))[0]

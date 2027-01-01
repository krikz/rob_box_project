"""Журнал звуков без ROS: стоящий робот слушает, минута ложится строкой (узел - :mod:`rob_box_mcp_tools.face_sightings_node`).

Считаем, только пока робот стоит: на ходу он громче всего, что вокруг. Время - часы платы: услышанное приносит узел на ней
же (``rob_box_nav_common.heard_status``).
"""

from __future__ import annotations

import math
import sqlite3
import time
from collections import Counter, deque
from typing import Any, Callable, Deque, Dict, List, NamedTuple, Optional, Tuple

from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus

#: Поза старше этого, с, - где робот, неизвестно.
POSE_MAX_AGE_S = 3.0
#: Стоит: за отрезок сдвинулся и повернулся не больше, м и рад. Поза rtabmap у стоящего робота гуляет на сантиметры.
STANDS_M = 0.15
STANDS_RAD = math.radians(6.0)
#: Строка журнала - столько секунд на одном месте.
MINUTE_S = 60.0
#: На сколько частей круга делим направление в журнале: десять градусов на часть.
SECTORS = 36


class Pose(NamedTuple):
    """Где робот был в этот миг."""

    t: float
    x: float
    y: float
    yaw: float

    def near(self, other: "Pose") -> bool:
        """Тот же ли это постой."""
        turned = abs(math.remainder(self.yaw - other.yaw, math.tau))
        return math.dist(self[1:3], other[1:3]) <= STANDS_M and turned <= STANDS_RAD


def sectors_of(angles: Tuple[float, ...]) -> List[float]:
    """Вероятность углов - по частям круга; часть ``n`` - от ``n * 10`` градусов."""
    share = [0.0] * SECTORS
    for number, value in enumerate(angles):
        share[number * SECTORS // len(angles)] += value
    return share


class Minute:
    """Минута на одном месте, пока она не кончилась."""

    def __init__(self, pose: Pose, started: float) -> None:
        self.pose = pose
        self.started = started
        self.heard: List[HeardStatus] = []

    def add(self, status: HeardStatus) -> None:
        self.heard.append(status)

    def row(self) -> Dict[str, Any]:
        """Строка журнала. Средняя громкость - по мощности, как меряют шум: ``LAeq``."""
        levels = [status.level_dba for status in self.heard]
        mean = 10.0 * math.log10(sum(10.0 ** (level / 10.0) for level in levels) / len(levels))
        parts = [sectors_of(status.angles) for status in self.heard]
        return {
            "t_start": self.started,
            "t_end": self.heard[-1].ended,
            "clips": len(self.heard),
            "robot_x": self.pose.x,
            "robot_y": self.pose.y,
            "robot_yaw": self.pose.yaw,
            "level_dba": round(mean, 1),
            "quiet_dba": min(levels),
            "loud_dba": max(levels),
            "own_known": int(all(status.own_known for status in self.heard)),
            "sectors": [round(sum(part[n] for part in parts) / len(parts), 3) for n in range(SECTORS)],
            #: Сколько отрезков из ``clips`` звучало каждое.
            "sounds": dict(Counter(name for status in self.heard for name in status.sounds)),
        }


class SoundsRunner:
    """Услышанное и позы → строки журнала. ``store`` - ``SoundsStore`` или ``LazyStore`` над ним."""

    def __init__(self, store: Any, log: Callable[[str, str], None], clock: Callable[[], float] = time.time) -> None:
        self.store = store
        self.log = log
        self.clock = clock
        self.poses: Deque[Pose] = deque(maxlen=60)
        self.minute: Optional[Minute] = None
        self.no_map_warned = False
        self.written = 0

    def on_pose(self, x: float, y: float, yaw: float) -> None:
        """Где робот сейчас."""
        self.poses.append(Pose(self.clock(), float(x), float(y), float(yaw)))

    def on_heard(self, text: str) -> None:
        """Сообщение ``/audio/heard``."""
        status = heard_status.parse(text)
        if status is None:
            return
        pose = self._stood(status)
        if pose is None:
            self.flush()  # поехал: прежняя минута кончилась
            return
        if self.minute is not None and not self.minute.pose.near(pose):
            self.flush()
        if self.minute is None:
            self.minute = Minute(pose, status.ended - status.seconds)
        self.minute.add(status)
        if status.ended - self.minute.started >= MINUTE_S:
            self.flush()

    def flush(self) -> None:
        """Записать начатую минуту."""
        minute, self.minute = self.minute, None
        if minute is None or not minute.heard:
            return
        try:
            self._write(minute.row())
        except sqlite3.Error as error:
            # База занята или не открылась: теряем минуту, а не узел.
            self.log("warning", f"👂 минуту не записал: {type(error).__name__}: {error}")

    def _stood(self, status: HeardStatus) -> Optional[Pose]:
        """Где робот простоял весь отрезок; ехал, крутился или место неизвестно - ``None``."""
        began = status.ended - status.seconds
        if not self.poses or status.ended - self.poses[-1].t > POSE_MAX_AGE_S or self.poses[0].t > began + POSE_MAX_AGE_S:
            return None
        here = self.poses[-1]
        return here if all(pose.near(here) for pose in self.poses if pose.t >= began) else None

    def _write(self, row: Dict[str, Any]) -> None:
        map_id = self.store.active_map_id()
        if not map_id:
            if not self.no_map_warned:
                self.log("warning", "👂 нет активной карты в реестре: звуки не записываю (место без карты бессмысленно)")
                self.no_map_warned = True
            return
        self.no_map_warned = False
        self.store.add(map_id, row)
        self.written += 1

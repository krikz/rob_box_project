"""Человек, который идёт перед роботом в симе (#6080): где стоит на старте и где он в каждый момент.

Модель - config/person.sdf: столб без коллизии. Ставит её sim.launch.py (``SIM_PERSON``), ведёт follow_bench: шлёт
скорость в PERSON_CMD_TOPIC и читает истинное место из PERSON_ODOM_TOPIC.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping

from rob_box_sim.geometry2d import Point
from rob_box_sim.nav_metrics import path_length

PERSON_RADIUS_M = 0.2
PERSON_CMD_TOPIC = "/sim/person/cmd_vel"
PERSON_ODOM_TOPIC = "/sim/person/odom"
# Модель ведут скоростью: место на маршруте держит добавка, пропорциональная отклонению от него, 1/с.
PULL_PER_S = 2.0


def spawn_point(environ: Mapping[str, str]) -> Point | None:
    """``SIM_PERSON="x,y"`` - где человек стоит на старте; пусто - человека нет."""
    text = environ.get("SIM_PERSON", "").strip()
    if not text:
        return None
    try:
        x, y = (float(part) for part in text.split(","))
    except ValueError as error:
        raise ValueError(f'SIM_PERSON={text!r}: нужны две координаты через запятую, м, например "1.5,0"') from error
    return x, y


@dataclass(frozen=True)
class Walk:
    """Ходьба по ломаной ``route`` с постоянной скоростью; ``start`` - когда пошёл, с sim-времени."""

    route: tuple[Point, ...]
    speed: float
    start: float

    @property
    def end(self) -> float:
        return self.start + path_length(self.route) / self.speed

    def at(self, t: float) -> tuple[Point, Point]:
        """Место и скорость в момент ``t``; до старта и после конца человек стоит."""
        left = (t - self.start) * self.speed
        if left < 0.0:
            return self.route[0], (0.0, 0.0)
        for (ax, ay), (bx, by) in zip(self.route, self.route[1:]):
            leg = math.hypot(bx - ax, by - ay)
            if left < leg:
                ux, uy = (bx - ax) / leg, (by - ay) / leg
                return (ax + ux * left, ay + uy * left), (ux * self.speed, uy * self.speed)
            left -= leg
        return self.route[-1], (0.0, 0.0)

    def command(self, t: float, actual: Point) -> Point:
        """Скорость для модели, которая сейчас в ``actual``."""
        (x, y), (vx, vy) = self.at(t)
        return vx + PULL_PER_S * (x - actual[0]), vy + PULL_PER_S * (y - actual[1])

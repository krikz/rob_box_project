"""Сторож продвижения к цели (#6753): цель за увиденной стеной — честный отказ вместо блуждания до срока. Без ROS.

Беда: цель стоит в ещё не обследованном месте за стеной, которую лидар уже видит. NavFn (``allow_unknown: true``)
каждую секунду строит путь в обход через неизвестное, робот едет, видит новый кусок стены, путь перестраивается — и так
до срока клиента (200 с на стенде). Правило доработки #4771 («неизвестное после клетки стены») на Nav2 1.5.4 не
срабатывает ни разу: путь NavFn идёт по центрам клеток (сим 21.12.2026, 0 из 1162 путей).

Признак здесь другой — продвижение к цели. Остаток — путь до цели по последнему ``/plan`` от позы робота: расстояние до
ближайшей точки плана плюс длина плана от неё до конца. Цель снимается, если остаток не стал меньше лучшего хотя бы на
``margin_m`` за ``patience_s``. Честный объезд (впереди закрылась дверь, новый план длиннее) даёт скачок остатка вверх;
такой скачок на ``jump_m`` и больше прощается — лучшее начинается заново, — пока скачков за последние ``jump_window_s``
не больше ``max_forgiven_jumps``. За стеной путь удлиняется скачками 3–7 раз в минуту, у честного объезда — один-два
подряд.

Настроено на сим 21.12.2026 (ряды — ``test/data/goal_progress_series_6753.json``): 37 честных целей (Depot 13, этаж 24)
— ни одного срабатывания, самая долгая честная пауза без продвижения — 13,7 с (развороты), с объездом — 70 с, прощён;
7 прогонов цели за стеной — снято на 37–156-й секунде вместо 200-й.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass(frozen=True)
class ProgressConfig:
    patience_s: float = 30.0
    margin_m: float = 0.5
    jump_m: float = 1.0
    jump_window_s: float = 60.0
    max_forgiven_jumps: int = 2

    def __post_init__(self) -> None:
        for name in ("patience_s", "margin_m", "jump_m", "jump_window_s"):
            if not getattr(self, name) > 0.0:
                raise ValueError(f"{name} > 0, получено {getattr(self, name)}")
        if self.max_forgiven_jumps < 0:
            raise ValueError(f"max_forgiven_jumps ≥ 0, получено {self.max_forgiven_jumps}")


@dataclass(frozen=True)
class ProgressState:
    goal_id: Optional[str] = None
    started_at: Optional[float] = None
    best_m: Optional[float] = None
    best_at: Optional[float] = None
    previous_m: Optional[float] = None
    jumps: Tuple[float, ...] = ()
    stalled: bool = False


@dataclass(frozen=True)
class ProgressDecision:
    state: ProgressState
    #: Сработало на этом шаге (один раз на цель).
    stalled: bool = False
    note: str = ""


def remaining_along_path(path: Sequence[Point], pose: Point) -> Optional[float]:
    """Путь до цели по плану от позы, м: до ближайшей точки плана и по плану от неё до конца. Пустой план — ``None``."""
    if not path:
        return None
    nearest, nearest_distance = 0, math.inf
    for index, point in enumerate(path):
        distance = math.dist(point, pose)
        if distance < nearest_distance:
            nearest, nearest_distance = index, distance
    tail = sum(math.dist(a, b) for a, b in zip(path[nearest:], path[nearest + 1 :]))
    return nearest_distance + tail


def update(
    state: ProgressState, goal_id: str, now: float, remaining_m: Optional[float], config: ProgressConfig
) -> ProgressDecision:
    """Один отсчёт остатка для цели ``goal_id``.

    Новая цель начинает счёт заново; ``None`` (нет плана или позы) — пропуск.
    """
    if goal_id != state.goal_id:
        state = ProgressState(goal_id=goal_id, started_at=now)
    if remaining_m is None or state.stalled:
        return ProgressDecision(state)
    if state.best_m is None:
        return ProgressDecision(replace(state, best_m=remaining_m, best_at=now, previous_m=remaining_m))

    best_m, best_at, jumps = state.best_m, state.best_at, state.jumps
    if remaining_m >= state.previous_m + config.jump_m:
        jumps = tuple(t for t in jumps if now - t <= config.jump_window_s) + (now,)
        if len(jumps) <= config.max_forgiven_jumps:
            best_m, best_at = remaining_m, now
    elif remaining_m < best_m - config.margin_m:
        best_m, best_at = remaining_m, now
    state = replace(state, best_m=best_m, best_at=best_at, previous_m=remaining_m, jumps=jumps)

    if now - best_at >= config.patience_s:
        note = (
            f"нет продвижения к цели {now - best_at:.0f} с: остаток {remaining_m:.1f} м, лучший {best_m:.1f} м "
            f"(запас {config.margin_m:g} м); скачков плана за {config.jump_window_s:g} с — {len(jumps)}, "
            f"от начала цели {now - state.started_at:.0f} с"
        )
        return ProgressDecision(replace(state, stalled=True), True, note)
    return ProgressDecision(state)

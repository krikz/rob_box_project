"""Ворота локализации и дорога кадра к слою (ADR-0169 §2.4).

С неверной позой слой пишет мебель сквозь стены и старит ту, что стоит на месте. Поэтому кадр идёт в слой, только пока
rtabmap работает по готовой карте и привязывается к ней. Потерю и скачок видно позже, чем они случились, — кадр ждёт
``hold_sec`` и пропадает, если за это время позе перестали верить.

Привязка — обновление ``/rtabmap/info``, в котором узел отдал поправку ``map → odom``. С неверной позой привязок нет ни
одной, но и стоя их нет (стенд HIL 10.12.2026, #5379), поэтому считается путь без привязки, а не время.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional

from rob_box_perception.map_layer.layer import MapLayer
from rob_box_perception.map_layer.model import LayerEvent, MapFrame, Pose
from rob_box_perception.map_layer.params import GateParams
from rob_box_perception.map_layer.visibility import GridView
from rob_box_perception.rtabmap_mode import LOCALIZATION, UNKNOWN


class LocalizationGate:
    """Можно ли верить позе. Сигналы приносит нода; ``now`` — секунды одних и тех же часов, любых."""

    def __init__(self, params: Optional[GateParams] = None) -> None:
        self.params = params or GateParams()
        self._mode = UNKNOWN
        self._map_id = ""
        self._guard_alive = False
        self._linked = False
        self._lost_because = "робот ещё не нашёл себя на карте"
        self._unlinked_m = 0.0
        self._path_from: Optional[Pose] = None
        self._correction: Optional[Pose] = None
        self._shaken_at = -math.inf
        self._doubts = 0

    @property
    def doubts(self) -> int:
        """Сколько раз позе переставали верить. Кадры до и после сомнения — о разных позах."""
        return self._doubts

    def closed_because(self, now: float) -> str:
        """Почему позе верить нельзя; пусто — ворота открыты."""
        if self._mode != LOCALIZATION:
            return f"режим rtabmap — {self._mode}"
        if not self._map_id:
            return "активная карта неизвестна"
        if not self._guard_alive:
            return "сторож локализации закрыт"
        if not self._linked:
            return f"жду привязки к карте: {self._lost_because}"
        left = self._shaken_at + self.params.settle_sec - now
        return f"жду покоя ещё {left:.0f} с" if left > 0 else ""

    def on_mode(self, mode: str, now: float) -> None:
        """Режим узла rtabmap — слово из ``rtabmap_mode``. Сменился или пропал — узел мог перезапуститься."""
        if mode != self._mode:
            self._mode = mode
            self._lose("режим rtabmap сменился", now)

    def on_map(self, map_id: str, now: float) -> None:
        """Активная карта из реестра; пусто — неизвестна."""
        if map_id != self._map_id:
            self._map_id = map_id
            self._lose("карта сменилась", now)

    def on_guard(self, alive: bool, now: float) -> None:
        """Сторож локализации (``/navigation/localization_guard``): жив ли поток поз."""
        if self._guard_alive and not alive:
            self._lose("сторож локализации закрывался", now)
        self._guard_alive = alive

    def on_update(self, base: Pose, correction: Optional[Pose], linked: bool, now: float) -> None:
        """Обновление узла: поза ``map → base``, поправка ``map → odom``, если известна, и была ли привязка."""
        jumped = self._is_jump(base, correction)
        if jumped and not linked:
            # Позу задали со стороны: верна ли она, скажет следующая привязка.
            self._lose("позу сдвинули без привязки", now)
        elif jumped or (linked and not self._linked):
            self._shake(now)
        self._linked = self._linked or linked
        self._correction = correction if correction is not None else self._correction
        self._count_path(base, linked)
        if self._linked and self._unlinked_m > self.params.max_unlinked_m:
            self._lose(f"{self._unlinked_m:.1f} м пути без неё", now)

    def _is_jump(self, base: Pose, correction: Optional[Pose]) -> bool:
        if correction is None or self._correction is None:
            return False
        moved = _robot_shift(self._correction, correction, base)
        turned = self._correction.turn_to(correction)
        return moved >= self.params.max_jump_m or turned >= math.radians(self.params.max_jump_deg)

    def _count_path(self, base: Pose, linked: bool) -> None:
        """Путь — шагами по самой позе: одометрия стоящему роботу насчитывает метры дрожания."""
        step = self._path_from.distance_to(base.x, base.y) if self._path_from is not None else 0.0
        if linked:
            self._unlinked_m = 0.0
        elif step >= self.params.path_step_m:
            self._unlinked_m += step
        if linked or self._path_from is None or step >= self.params.path_step_m:
            self._path_from = base

    def _lose(self, why: str, now: float) -> None:
        self._linked = False
        self._lost_because = why
        self._unlinked_m = 0.0
        self._path_from = None
        self._correction = None
        self._shake(now)

    def _shake(self, now: float) -> None:
        self._shaken_at = now
        self._doubts += 1


def _robot_shift(before: Pose, after: Pose, base: Pose) -> float:
    """Насколько смена поправки сдвинула робота, м: её поворот идёт вокруг начала одометрии, а не вокруг робота."""
    turn = before.yaw - after.yaw
    x, y = base.x - after.x, base.y - after.y
    return base.distance_to(
        before.x + x * math.cos(turn) - y * math.sin(turn),
        before.y + x * math.sin(turn) + y * math.cos(turn),
    )


@dataclass(frozen=True)
class _Waiting:
    frame: MapFrame
    since: float
    doubts: int


class LayerFeed:
    """Кадры детектора → слой: каждый ждёт, не перестанут ли верить позе, с которой он снят."""

    def __init__(self, gate: LocalizationGate) -> None:
        self._gate = gate
        self._waiting: Deque[_Waiting] = deque()
        self._fed_doubts = gate.doubts

    def put(self, frame: MapFrame, now: float) -> None:
        """Кадр от детектора; при закрытых воротах пропадает."""
        if not self._gate.closed_because(now):
            self._waiting.append(_Waiting(frame, now, self._gate.doubts))

    def feed(self, layer: MapLayer, grid: Optional[GridView], now: float) -> List[LayerEvent]:
        """Отдать слою кадры, которые дождались."""
        events: List[LayerEvent] = []
        while self._waiting and now - self._waiting[0].since >= self._gate.params.hold_sec:
            waiting = self._waiting.popleft()
            if waiting.doubts != self._gate.doubts:
                continue
            if waiting.doubts != self._fed_doubts:
                layer.localization_restored()
                self._fed_doubts = waiting.doubts
            events.extend(layer.ingest(waiting.frame, grid))
        return events

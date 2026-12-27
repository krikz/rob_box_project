"""Ворота локализации и дорога кадра к слою (ADR-0169 §2.4).

С неверной позой слой пишет мебель сквозь стены и старит ту, что стоит на месте. Поэтому кадр идёт в слой, только пока
rtabmap работает по готовой карте и привязывается к ней.

Привязка — обновление ``/rtabmap/info``, в котором узел отдал поправку ``map → odom``. С неверной позой привязок нет ни
одной, но и стоя их нет, если перед камерой нет метки (стенд HIL 10.12.2026, #5379), поэтому ворота закрывает путь без
привязки, а не время. Между привязками поправка не меняется: поза уехала дальше, чем прошла одометрия, — её задали со
стороны.

Верна ли поза кадра, говорит привязка после него: робота могли унести, и пока он стоит, узнать об этом не по чему. Кадр
её ждёт и пропадает, если до неё позе перестали верить или её не было ``hold_sec``. Ответ облачной модели о кадре и
прочитанные с него надписи ждут того же, но без срока: второй раз о том же кадре не спросят.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import replace
from typing import Any, Deque, List, Optional, Tuple

from rob_box_perception.map_layer.layer import MapLayer
from rob_box_perception.map_layer.model import LayerEvent, MapFrame, Pose
from rob_box_perception.map_layer.params import GateParams
from rob_box_perception.map_layer.portraits import Answer
from rob_box_perception.map_layer.signs import Reading
from rob_box_perception.map_layer.visibility import GridView
from rob_box_perception.rtabmap_mode import LOCALIZATION, MAPPING, UNKNOWN


#: Столько последних кадров помним, чтобы узнать кадр, о котором ответила модель: минута при 5 кадрах/с.
_REMEMBER_FRAMES = 300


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
        #: Прошлое обновление: поза и путь одометрии.
        self._before: Optional[Tuple[Pose, float]] = None
        self._skip_update = False
        self._linked_at = -math.inf
        self._shaken_at = -math.inf
        self._doubts = 0

    @property
    def doubts(self) -> int:
        """Сколько раз позе переставали верить. Кадры до и после сомнения — о разных позах."""
        return self._doubts

    def linked_since(self, stamp: float) -> bool:
        """Была ли привязка по скану не старше ``stamp``: по ней ясно, верна ли поза, с которой снят кадр."""
        return stamp <= self._linked_at

    def closed_because(self, now: float) -> str:
        """Почему позе верить нельзя; пусто — ворота открыты."""
        if self._mode != LOCALIZATION:
            return "идёт съёмка карты" if self._mode == MAPPING else "режим rtabmap неизвестен"
        if not self._map_id:
            return "активная карта неизвестна"
        if not self._guard_alive:
            return "сторож локализации закрыт"
        if not self._linked:
            return f"жду привязки к карте: {self._lost_because}"
        return "жду покоя" if now < self._shaken_at + self.params.settle_sec else ""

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

    def on_pose_set(self, now: float) -> None:
        """Позу задали со стороны (``/rtabmap/initialpose``): верна ли она, скажет привязка."""
        self._lose("позу задали со стороны", now)
        self._skip_update = True

    def on_update(self, base: Pose, correction: Optional[Pose], path_m: float, now: float) -> None:
        """Обновление по скану от ``now``: поза ``map → base``, поправка ``map → odom``, если привязался, и путь."""
        if self._skip_update:
            # Узел мог считать его ещё со старой позой.
            self._skip_update = False
            return
        broken = self._broken(base, path_m, correction is not None)
        if broken:
            self._lose(broken, now)
        self._before = (base, path_m)
        if correction is not None:
            if not self._linked or self._is_jump(base, correction):
                self._shake(now)
            self._linked = True
            self._linked_at = now
            self._correction = correction
        self._count_path(base, correction is not None)
        if self._linked and self._unlinked_m > self.params.max_unlinked_m:
            self._lose(f"{self._unlinked_m:.1f} м пути без неё", now)

    def _broken(self, base: Pose, path_m: float, linked: bool) -> str:
        """Чем это обновление рвёт связь с прошлым; пусто — ничем."""
        if self._before is None:
            return ""
        last, last_path_m = self._before
        if path_m < last_path_m:
            return "одометрия началась заново"
        extra = last.distance_to(base.x, base.y) - (path_m - last_path_m)
        return "позу сдвинули без привязки" if extra >= self.params.max_jump_m and not linked else ""

    def _is_jump(self, base: Pose, correction: Pose) -> bool:
        """Привязка сдвинула или повернула робота на карте: до неё поза была неверной."""
        if self._correction is None:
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
        self._before = None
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


class LayerFeed:
    """Кадры детектора → слой: каждый ждёт привязки, которая подтвердит позу, с которой он снят."""

    def __init__(self, gate: LocalizationGate) -> None:
        self._gate = gate
        #: Кадр и сколько раз до него позе переставали верить.
        self._waiting: Deque[Tuple[MapFrame, int]] = deque()
        self._fed_doubts = gate.doubts
        #: То же о последних взятых кадрах — по штампу — и ответы модели о них.
        self._taken: Deque[Tuple[float, int]] = deque(maxlen=_REMEMBER_FRAMES)
        self._answers: List[Tuple[Answer, Optional[int]]] = []
        self._readings: List[Tuple[Reading, Optional[int]]] = []

    def put(self, frame: MapFrame, now: float) -> None:
        """Кадр от детектора; при закрытых воротах пропадает."""
        if not self._gate.closed_because(now):
            self._waiting.append((frame, self._gate.doubts))
            self._taken.append((frame.stamp, self._gate.doubts))

    def put_answer(self, answer: Answer) -> None:
        """Ответ модели о кадре."""
        self._answers.append((answer, dict(self._taken).get(answer.stamp)))

    def put_reading(self, reading: Reading) -> None:
        """Надписи, прочитанные с кадра."""
        self._readings.append((reading, dict(self._taken).get(reading.stamp)))

    def answers(self) -> List[Answer]:
        """Ответы, о чьих кадрах уже ясно, верна ли поза. Неверна — на снимке мог быть не тот предмет: ``trouble``."""
        ready, self._answers = self._settled(self._answers)
        return ready

    def readings(self) -> List[Reading]:
        """Надписи, о чьих кадрах уже ясно, верна ли поза. Неверна — места у них нет: ``trouble``."""
        ready, self._readings = self._settled(self._readings)
        return ready

    def unproven(self) -> List[Reading]:
        """Надписи, которые ещё ждут привязки. Повода не верить позе их кадра пока нет."""
        return [reading for reading, doubts in self._readings if doubts == self._gate.doubts]

    def _settled(self, waiting: List[Tuple[Any, Optional[int]]]) -> Tuple[List[Any], List[Tuple[Any, Optional[int]]]]:
        """Кто дождался привязки или потерял позу — и кто ждёт дальше."""
        ready, still = [], []
        for one, doubts in waiting:
            if doubts != self._gate.doubts:
                ready.append(replace(one, trouble="поза кадра не подтвердилась"))
            elif self._gate.linked_since(one.stamp):
                ready.append(one)
            else:
                still.append((one, doubts))
        return ready, still

    def feed(self, layer: MapLayer, grid: Optional[GridView], now: float) -> List[LayerEvent]:
        """Отдать слою кадры, которые дождались."""
        events: List[LayerEvent] = []
        while self._waiting:
            frame, doubts = self._waiting[0]
            proven = self._gate.linked_since(frame.stamp)
            if not proven and now < frame.stamp + self._gate.params.hold_sec:
                break
            self._waiting.popleft()
            if not proven or doubts != self._gate.doubts:
                continue
            if doubts != self._fed_doubts:
                layer.localization_restored()
                self._fed_doubts = doubts
            events.extend(layer.ingest(frame, grid))
        return events

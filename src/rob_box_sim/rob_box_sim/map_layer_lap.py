"""Запись проезда на стенде слоя карты (#4369): где робот был, что камера показала и что рассказал слой. Без ROS.

Один проезд — один файл JSON. Пишет его ``map_layer_bench``, судит ``map_layer_metrics``.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from rob_box_nav_common import map_layer_status
from rob_box_perception.map_layer.params import ViewParams

from rob_box_sim.geometry2d import Pose2D
from rob_box_sim.loc_metrics import Sample
from rob_box_sim.map_layer_scene import Scene, furnished
from rob_box_sim.truth_detections import View

_VIEW = ViewParams()
#: Предмет показан слою, когда он виден почти весь и там, где слой его ждёт.
_WHOLE_SHARE = 0.95


@dataclass
class Lap:
    """Проезд: сценарий ADR-0169 §7.2, что на этаже изменили и что из этого вышло."""

    scenario: str
    #: Предметы, которых камера больше не видит, и сдвинутые: на сколько, м.
    without: list[str] = field(default_factory=list)
    moved: dict[str, list[float]] = field(default_factory=dict)
    #: Поза робота на каждый кадр: истина и что робот о себе думает. Время — штамп кадра.
    samples: list[Sample] = field(default_factory=list)
    #: Сколько кадров предмет был показан.
    shown: dict[str, int] = field(default_factory=dict)
    #: Сообщения темы слоя.
    layer: list[dict[str, Any]] = field(default_factory=list)

    def scene(self) -> Scene:
        """Что стояло на этаже."""
        scene = furnished().without(*self.without)
        for name, (dx, dy) in self.moved.items():
            scene = scene.moved(name, dx, dy)
        return scene

    def saw(self, stamp: float, truth: Pose2D, estimate: Pose2D | None, view: View) -> None:
        """Кадр камеры. Штамп — до миллисекунд, как в теме кадров: по нему слой помнит, когда видел предмет."""
        poses = (None if pose is None else (pose.x, pose.y, pose.yaw) for pose in (truth, estimate))
        self.samples.append(Sample(round(stamp, 3), *poses))
        for sight in view.sights:
            if sight.share >= _WHOLE_SHARE and _VIEW.min_distance_m <= sight.distance_m <= _VIEW.max_distance_m:
                self.shown[sight.name] = self.shown.get(sight.name, 0) + 1

    def heard(self, text: str) -> None:
        """Сообщение темы слоя."""
        message = map_layer_status.parse(text)
        if message is None:
            raise ValueError(f"{map_layer_status.TOPIC}: сообщение чужого формата")
        self.layer.append(message)

    def items(self) -> dict[str, dict[str, Any]]:
        """Предметы слоя в конце проезда по ``item_id``."""
        return {item["item_id"]: item for item in self.layer[-1]["items"]} if self.layer else {}

    def save(self, path: Path) -> None:
        path.write_text(json.dumps(asdict(self), ensure_ascii=False), encoding="utf-8")

    @classmethod
    def load(cls, path: Path) -> "Lap":
        body = json.loads(path.read_text(encoding="utf-8"))
        rows = [(row["t"], row["truth"], row["estimate"]) for row in body.pop("samples")]
        samples = [Sample(t, *(pose and tuple(pose) for pose in poses)) for t, *poses in rows]
        return cls(samples=samples, **body)

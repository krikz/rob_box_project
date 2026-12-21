"""Съёмка раскладки меток потолка самим роботом (#6760, #5896): где в ``map`` висит каждая метка.

Чистый Python, без rclpy. Тонкая нода — ``ceiling_tags_survey_node``.

Зачем. Шлем рисует метки потолка по раскладке ``/ceiling_tags/layout``, а ``ceiling_relocalization`` сверяет с ней
оценку rtabmap. В симе раскладку даёт мир (``<мир>.tags.json``), на роботе её нет. Рулеткой от стен она выйдет в своих
осях, а нужна в кадре ``map`` той карты, по которой робот ездит. Поэтому раскладку снимает сам робот: проезд под
метками, пока rtabmap держит позу. Каждая детекция даёт метку в ``map``; по многим кадрам — медиана.

Метка в карте по одной детекции (:func:`tag_in_map`) — обратное к :func:`robot_pose_from_tag`: центр — поза робота плюс
метка в корпусе, повёрнутая на курс робота; курс верха рисунка — курс робота плюс ось x метки в корпусе минус π/2
(смотрим снизу, см. ``ceiling_relocalization``). Высота — над ``base_footprint``. Наклон метки не берётся: на одной
метке он шумит до 8° (стенд 15.12).

Отбор кадров (:class:`SurveyConfig`):

* угол от оптической оси камеры до метки — у края кадра поза метки хуже (стенд 15.12: 6–22 мм на первом кадре въезда);
* разворот и ход робота между кадрами — штамп кадра против TF ``map → base_footprint``: ошибка времени ``Δt`` даёт
  сдвиг метки ``ω·r·Δt`` и ``v·Δt`` (#6751: кадры потолочной камеры шли со штампом раньше настоящего на доли секунды).

Итог по метке (:class:`TagEstimate`) — медиана центра и высоты, круговое среднее курса, разброс p90. Разброс заодно
проверяет TF камеры в URDF (``docs/guides/ceiling-camera-calibration.md`` §5): если оптика повёрнута не так, метка,
снятая с разных курсов робота, расползается кругом.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from rob_box_perception.ceiling_relocalization import LAYOUT_X_FROM_TOP, CeilingTag, Pose2, wrap
from rob_box_perception.tag_relocalization import Transform

LAYOUT_VERSION = 1
#: ``source`` раскладки: консоль показывает его рядом с планом (``rob_box_quest.core.ceiling_tags``, до 16 знаков).
SOURCE = "survey"
#: Причины, по которым кадр не взят.
KEPT, OFF_AXIS, TURNING, MOVING = "kept", "off_axis", "turning", "moving"


def tag_in_map(robot: Pose2, tag_in_base: Transform) -> CeilingTag:
    """Метка потолка в ``map`` по позе робота и метке в корпусе (``base_footprint``)."""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    axis = tag_in_base.rotate((1.0, 0.0, 0.0))
    return CeilingTag(
        robot[0] + c * tag_in_base.x - s * tag_in_base.y,
        robot[1] + s * tag_in_base.x + c * tag_in_base.y,
        tag_in_base.z,
        wrap(robot[2] + math.atan2(axis[1], axis[0]) - LAYOUT_X_FROM_TOP),
    )


def off_axis_deg(tag_in_camera: Transform) -> float:
    """Угол от оптической оси камеры (z) до центра метки, °; метка не перед камерой — 180."""
    if tag_in_camera.z <= 0.0:
        return 180.0
    return math.degrees(math.atan2(math.hypot(tag_in_camera.x, tag_in_camera.y), tag_in_camera.z))


def _percentile(values: List[float], fraction: float) -> float:
    ordered = sorted(values)
    if not ordered:
        return math.nan
    index = min(len(ordered) - 1, max(0, math.ceil(fraction * len(ordered)) - 1))
    return ordered[index]


def _median(values: List[float]) -> float:
    ordered = sorted(values)
    middle = len(ordered) // 2
    return ordered[middle] if len(ordered) % 2 else 0.5 * (ordered[middle - 1] + ordered[middle])


@dataclass(frozen=True)
class SurveyConfig:
    """Отбор кадров и приёмка метки."""

    #: Угол от оптической оси до метки, °. Поле камеры 26,6° × 20,2° (калибровка 11.12): метка целиком в кадре, пока
    #: её центр не дальше ~11° по горизонтали и ~8° по вертикали. Кадры у края (въезд метки) на стенде давали 6–22 мм;
    #: 10° — круг радиусом 0,28 м на потолке в 1,6 м над камерой, проезд под меткой даёт 15–30 кадров.
    max_off_axis_deg: float = 10.0
    #: Разворот между кадрами, рад/с: выше — ошибка штампа кадра уводит метку по дуге.
    max_turn_rate: float = 0.25
    #: Ход между кадрами, м/с: съёмка — медленный проезд.
    max_speed_mps: float = 0.20
    #: Кадры, разнесённые больше этого, скорость не дают (робот мог постоять без меток).
    rate_window_s: float = 1.0
    #: Метка в раскладку — не меньше стольких кадров…
    min_frames: int = 10
    #: …и разброс центра p90 не больше, м.
    max_spread_m: float = 0.05

    def __post_init__(self) -> None:
        if not 0.0 < self.max_off_axis_deg < 90.0:
            raise ValueError(f"max_off_axis_deg в (0, 90), получено {self.max_off_axis_deg}")
        for name in ("max_turn_rate", "max_speed_mps", "rate_window_s", "max_spread_m"):
            if not getattr(self, name) > 0.0:
                raise ValueError(f"{name} > 0, получено {getattr(self, name)}")
        if self.min_frames < 1:
            raise ValueError(f"min_frames ≥ 1, получено {self.min_frames}")


@dataclass(frozen=True)
class TagEstimate:
    """Метка по съёмке: центр и курс в ``map``, сколько кадров и разброс (p90 от медианы)."""

    tag_id: int
    x: float
    y: float
    z: float
    yaw: float
    frames: int
    spread_m: float
    spread_deg: float

    def accepted(self, config: SurveyConfig) -> bool:
        return self.frames >= config.min_frames and self.spread_m <= config.max_spread_m


@dataclass
class CeilingTagSurvey:
    """Накопление детекций меток потолка с позой робота на штамп кадра."""

    config: SurveyConfig = field(default_factory=SurveyConfig)
    samples: Dict[int, List[CeilingTag]] = field(default_factory=dict)
    rejected: Dict[str, int] = field(default_factory=dict)
    _last: Optional[Tuple[float, Pose2]] = None
    _rates: Tuple[float, float] = (0.0, 0.0)

    def observe(self, t: float, tag_id: int, tag_in_camera: Transform, camera_in_base: Transform, robot: Pose2) -> str:
        """Одна детекция метки ``tag_id`` на штамп ``t`` (с) и поза робота в ``map`` на тот же штамп.

        Возвращает ``kept`` или причину отказа (``off_axis``, ``turning``, ``moving``).
        """
        speed, turn = self._motion(t, robot)
        cfg = self.config
        if off_axis_deg(tag_in_camera) > cfg.max_off_axis_deg:
            verdict = OFF_AXIS
        elif turn > cfg.max_turn_rate:
            verdict = TURNING
        elif speed > cfg.max_speed_mps:
            verdict = MOVING
        else:
            self.samples.setdefault(tag_id, []).append(tag_in_map(robot, camera_in_base.compose(tag_in_camera)))
            return KEPT
        self.rejected[verdict] = self.rejected.get(verdict, 0) + 1
        return verdict

    def _motion(self, t: float, robot: Pose2) -> Tuple[float, float]:
        """Скорость хода и разворота по позам соседних кадров; несколько меток одного кадра — та же оценка."""
        last = self._last
        if last is not None and t > last[0]:
            dt = t - last[0]
            if dt <= self.config.rate_window_s:
                moved = math.hypot(robot[0] - last[1][0], robot[1] - last[1][1])
                self._rates = (moved / dt, abs(wrap(robot[2] - last[1][2])) / dt)
            else:
                self._rates = (0.0, 0.0)
        if last is None or t >= last[0]:
            self._last = (t, robot)
        return self._rates

    def estimates(self) -> List[TagEstimate]:
        """Итог по каждой метке, по номеру."""
        out = []
        for tag_id in sorted(self.samples):
            tags = self.samples[tag_id]
            x = _median([tag.x for tag in tags])
            y = _median([tag.y for tag in tags])
            yaw = math.atan2(sum(math.sin(tag.yaw) for tag in tags), sum(math.cos(tag.yaw) for tag in tags))
            out.append(
                TagEstimate(
                    tag_id=tag_id,
                    x=x,
                    y=y,
                    z=_median([tag.z for tag in tags]),
                    yaw=yaw,
                    frames=len(tags),
                    spread_m=_percentile([math.hypot(tag.x - x, tag.y - y) for tag in tags], 0.9),
                    spread_deg=math.degrees(_percentile([abs(wrap(tag.yaw - yaw)) for tag in tags], 0.9)),
                )
            )
        return out

    def layout(self, family: str = "36h11", size: Optional[float] = None, map_name: str = "") -> dict:
        """Раскладка в формате мира сима (``rob_box_sim.ceiling_tags``): только принятые метки, кадр ``map``."""
        tags = {
            str(est.tag_id): {
                "x": round(est.x, 4),
                "y": round(est.y, 4),
                "z": round(est.z, 4),
                "yaw": round(est.yaw, 4),
                "frames": est.frames,
                "spread_m": round(est.spread_m, 4),
            }
            for est in self.estimates()
            if est.accepted(self.config)
        }
        layout: dict = {"version": LAYOUT_VERSION, "frame": "map", "source": SOURCE, "family": family}
        if size is not None and size > 0.0:
            layout["size"] = size
        if map_name:
            layout["map"] = map_name
        layout["tags"] = tags
        return layout

    def report(self) -> List[str]:
        """Строки сводки: по метке — где, сколько кадров, разброс и взята ли; в конце — отказы по причинам."""
        lines = []
        for est in self.estimates():
            mark = "взята" if est.accepted(self.config) else "НЕ взята"
            lines.append(
                f"метка {est.tag_id}: ({est.x:.3f}, {est.y:.3f}) м, высота {est.z:.2f} м, курс "
                f"{math.degrees(est.yaw):.1f}°; кадров {est.frames}, разброс {est.spread_m * 100:.1f} см / "
                f"{est.spread_deg:.1f}° — {mark}"
            )
        if self.rejected:
            reasons = ", ".join(f"{name} {count}" for name, count in sorted(self.rejected.items()))
            lines.append(f"отброшено кадров: {reasons}")
        return lines

"""Что стоит на этаже ``building`` для слоя карты (#4369, ADR-0169 §7.2) и по какому маршруту робот это объезжает.

Сцена — правда детектора (``truth_detections``), а не мира Gazebo: «стол убрали» значит, что детектор его больше не
находит. Лидар стол видит по-прежнему, и робот его объезжает. Стульев, наоборот, нет в мире — они стоят в стороне от
пути робота.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Mapping, Sequence

from rob_box_sim.building_survey import CORRIDOR_MOUTH, Leg
from rob_box_sim.geometry2d import Box, Pose2D, signed_distance

from rob_box_sim import building_floor as bf

CHAIR = "chair"
#: Стулья: в каких кабинетах и где — от оси западной стены и от оси стены коридора, м.
CHAIR_ROOMS = ("room_203", "room_205", "room_208", "room_211")
CHAIR_ITEM = bf.Item(CHAIR, 2.5, 2.2, 0.45, 0.45, 0.9)
#: Дальше этого точка слоя — уже не про этот предмет, м (ADR-0169 §7.2, S1).
OWNER_M = 1.0
#: S3, мебель переставили: что вынесли и что куда сдвинули, м. Стол на новом месте помещается в кадр с порога.
TAKEN_OUT = ("room_211_chair", "room_205_desk")
SHIFTED = {"room_209_desk": (-1.3, 0.0)}


@dataclass(frozen=True)
class Scene:
    """Коробки, которые видит камера, и класс детектора у тех, что он узнаёт."""

    boxes: tuple[Box, ...]
    classes: Mapping[str, str]

    def without(self, *names: str) -> "Scene":
        """Сцена, из которой эти предметы вынесли."""
        self._check(names)
        return replace(self, boxes=tuple(box for box in self.boxes if box.name not in names))

    def moved(self, name: str, dx: float, dy: float) -> "Scene":
        """Сцена, где предмет сдвинули."""
        self._check([name])
        shifted = (replace(box, cx=box.cx + dx, cy=box.cy + dy) if box.name == name else box for box in self.boxes)
        return replace(self, boxes=tuple(shifted))

    def owner(self, class_name: str, x: float, y: float) -> tuple[str | None, float]:
        """Чья это точка: ближайший предмет того же класса и сколько до его края, м (внутри — 0)."""
        gaps = (
            (max(0.0, signed_distance([(x, y)], box.corners())), box.name)
            for box in self.boxes
            if self.classes.get(box.name) == class_name
        )
        gap, name = min(gaps, default=(math.inf, None))
        return (name, gap) if gap <= OWNER_M else (None, gap)

    def _check(self, names: Sequence[str]) -> None:
        known = {box.name for box in self.boxes if box.name in self.classes}
        if not known.issuperset(names):
            raise ValueError(f"нет таких предметов: {sorted(set(names) - known)}, есть {sorted(known)}")


def furnished() -> Scene:
    """Этаж со стульями."""
    chairs = [bf.room_items(replace(room, items=(CHAIR_ITEM,)))[0] for room in bf.ROOMS if room.id in CHAIR_ROOMS]
    classes = {**bf.item_classes(), **{box.name: CHAIR for box in chairs}}
    return Scene((*bf.floor_boxes(), *chairs), classes)


def rooms_route(room_ids: Sequence[str] = ()) -> list[Leg]:
    """Из холла в кабинеты с запада на восток — в каждый до его точки и обратно в коридор — и назад к холлу.

    ``room_ids`` — только эти кабинеты; пусто — все.
    """
    unknown = set(room_ids) - {room.id for room in bf.ROOMS}
    if unknown:
        raise ValueError(f"нет таких кабинетов: {sorted(unknown)}")
    rooms = [bf.room_point(room) for room in bf.ROOMS if not room_ids or room.id in room_ids]
    legs = [Leg("corridor_mouth", *CORRIDOR_MOUTH)]
    for point in sorted(rooms, key=lambda point: (point.x, -point.y)):
        legs += [
            Leg(f"{point.name}_axis", point.x, 0.0),
            Leg(f"{point.name}_in", point.x, point.y, slow=True),
            Leg(f"{point.name}_out", point.x, 0.0, slow=True),
        ]
    return [*legs, Leg("home", *CORRIDOR_MOUTH)]


@dataclass(frozen=True)
class Ride:
    """Проезд сценария ADR-0169 §7.2: маршрут, что на этаже изменили и куда робота перед ним перенесли."""

    legs: Sequence[Leg]
    without: tuple[str, ...] = ()
    moved: Mapping[str, tuple[float, float]] = field(default_factory=dict)
    #: Где робот стоит на самом деле, хотя считает, что остался на месте. ``None`` — его не переносили.
    carried_to: Pose2D | None = None


def _pose_of(point: bf.NamedPoint) -> Pose2D:
    return Pose2D(point.x, point.y, point.yaw)


_ROOM_206 = next(room for room in bf.ROOMS if room.id == "room_206")

RIDES: Mapping[str, Ride] = {
    "S1": Ride(rooms_route()),
    "S2": Ride(rooms_route()),
    # Кабинеты с переменами и их соседи: у нетронутых не должно измениться ничего.
    "S3": Ride(rooms_route(["room_203", "room_204", "room_205", "room_209", "room_211"]), TAKEN_OUT, SHIFTED),
    # Из кабинета, куда его перенесли, робот выезжает сам: до привязки он уверен, что ещё в холле.
    "S4": Ride(
        [Leg("room_206_out", _pose_of(bf.room_point(_ROOM_206)).x, 0.0, slow=True)]
        + rooms_route(["room_207", "room_208"])[1:],
        carried_to=_pose_of(bf.room_point(_ROOM_206)),
    ),
}

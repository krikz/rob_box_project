"""Где человек на скане лидара (#7023): его предмет, а не косяк, стол или стена за ним.

Модуль без ROS. Когда глубины нет, слежение берёт направление на человека из бокса детектора, а дальность - из скана.
Подъезду годится ближайшая группа лучей в секторе бокса (``core.approach.lidar_range``): перед кромкой стола, за которым
человек сидит, и надо встать. Слежению нужен он сам: на стенде 23.12.2026 (дверь, за ней люди за столами, четыре записи)
ближайшая группа чаще была косяком, столом или дальней стеной, и такую точку слежение принимало за человека.

Скан режется на предметы - соседние лучи без скачка дальности. Человек уже своего бокса, а косяк, стол и стена выходят
за его края. Верх бокса и дальность предмета вместе дают рост:

* предмет целиком в боксе, и рост на его дальности - не выше :data:`TALLEST_M`: это он;
* такого нет - он мог слиться со стеной или столом, у которых стоит: годится и широкий предмет, если рост на его
  дальности - стоящего взрослого (:data:`STANDING_M`);
* иначе точки нет: кадров несколько в секунду, а чужая точка уводит слежение к другому.
"""

from __future__ import annotations

import math
from typing import List, NamedTuple, Optional, Tuple

from . import approach as ap

#: Выше людей не бывает: на дальности, где рост вышел больше, - то, что за человеком, м.
TALLEST_M = 2.1
#: Рост стоящего взрослого, м. У сидящего (1.2-1.3 м) стол перед ним даёт рост ещё меньше, а стена в 0.8 м за ним - уже
#: 1.4 м: шире полоса - больше точек на стенах.
STANDING_M: Tuple[float, float] = (1.4, 1.9)
#: Предмет ещё в боксе, если выходит за его край не больше этого, рад: край бокса детектора дрожит.
EDGE_RAD = math.radians(1.0)
#: Лучи по краям дыры не шире этой - один предмет, рад: лидар теряет лучи на чёрном и блестящем, и кусок стены
#: между двумя дырами сошёл бы за человека.
HOLE_RAD = math.radians(5.0)
#: Верх бокса ближе этой доли кадра к его верхнему краю: голова за кадром, и человек выше, чем вышло по боксу.
CROPPED = 0.02


class _Beam(NamedTuple):
    """Луч скана, как он виден от камеры: угол от середины бокса и дальность по полу."""

    angle: float
    distance: float


class _Top(NamedTuple):
    """Верх бокса: высота камеры над полом, подъём луча через него на метр дальности, голова ли это или край кадра."""

    camera_height: float
    rise: float
    cropped: bool

    def stature(self, distance: float) -> float:
        """Рост человека с таким верхом бокса, если он в ``distance`` м от камеры."""
        return self.camera_height + distance * self.rise


def _top(sighting: ap.Sighting, camera: ap.Intrinsics, camera_in_base) -> _Top:
    cam = camera.scaled(*sighting.image)
    cx, cy, _w, h = sighting.bbox
    edge = cy - h / 2.0
    elevation = ap._ray_elevation(camera_in_base, ap._pixel_ray(cx, edge, cam))
    return _Top(float(camera_in_base.translation[2]), math.tan(elevation), edge <= CROPPED * cam.height)


def _beams(scan: ap.Scan, laser_in_base, bearing: ap.Bearing) -> List[_Beam]:
    ox, oy = bearing.origin
    return [
        _Beam(ap.wrap(math.atan2(y - oy, x - ox) - bearing.angle), math.hypot(x - ox, y - oy))
        for x, y in ap._beam_points(scan, laser_in_base)
    ]


def _together(one: _Beam, other: _Beam) -> bool:
    return abs(one.distance - other.distance) <= ap.CLUSTER_GAP_M and abs(ap.wrap(one.angle - other.angle)) <= HOLE_RAD


def _objects(beams: List[_Beam]) -> List[List[_Beam]]:
    """Предметы скана: соседние лучи без скачка дальности. Скан круговой - последний луч соседний первому."""
    objects: List[List[_Beam]] = []
    for beam in beams:
        if objects and _together(objects[-1][-1], beam):
            objects[-1].append(beam)
        else:
            objects.append([beam])
    if len(objects) > 1 and _together(objects[-1][-1], objects[0][0]):
        objects[0] = objects.pop() + objects[0]
    return objects


def person_range(scan: ap.Scan, laser_in_base, bearing: ap.Bearing, top: _Top) -> Optional[float]:
    """Дальность до человека от центра камеры, м; его предмета на скане нет - ``None``."""
    sector = max(ap.MIN_SECTOR_RAD, bearing.half_width * ap.BBOX_CORE_FRACTION)
    edge = bearing.half_width + EDGE_RAD
    shortest = 0.0 if top.cropped else STANDING_M[0]
    his: List[float] = []
    wide: List[float] = []
    for beams in _objects(_beams(scan, laser_in_base, bearing)):
        distances = [beam.distance for beam in beams if abs(beam.angle) <= sector]
        if all(abs(beam.angle) <= edge for beam in beams):
            his += [distance for distance in distances if top.stature(distance) <= TALLEST_M]
        else:
            wide += [distance for distance in distances if shortest <= top.stature(distance) <= STANDING_M[1]]
    found = ap._nearest_cluster(his)
    return found if found is not None else ap._nearest_cluster(wide)


def person_point(sighting: ap.Sighting, camera: ap.Intrinsics, camera_in_base, scan: ap.Scan,
                 laser_in_base) -> Optional[ap.Vec2]:
    """Точка человека ``sighting`` в кадре базы (база - на полу) или ``None``."""
    bearing = ap.bbox_bearing(sighting, camera, camera_in_base)
    distance = person_range(scan, laser_in_base, bearing, _top(sighting, camera, camera_in_base))
    return None if distance is None else ap.point_on_bearing(bearing, distance)

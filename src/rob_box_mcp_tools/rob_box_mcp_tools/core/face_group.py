"""Люди рядом с роботом по лидару - для разворота к группе (#6270, гид).

Карта знает стены и мебель, лидар видит их так же. Человек - точки скана в клетках, которые на карте свободны и
дальше :data:`MARGIN_M` от занятых и неизвестных. Подряд идущие такие точки (по порядку лучей) с разрывом не больше
:data:`GAP_M` - кучка; кучки ближе :data:`PERSON_M` друг к другу - один человек (две ноги). Человек - не меньше
:data:`MIN_POINTS` точек шириной от :data:`MIN_WIDTH_M` до :data:`MAX_WIDTH_M` в :data:`NEAR_M`-:data:`FAR_M` от робота.

Разворот - к тем, кто шёл следом: люди не дальше :data:`TRAIL_WINDOW` от направления на след робота (где он был
:data:`TRAIL_BACK_M` назад). Никого там нет - люди делятся на группы по направлению (соседи по кругу ближе
:data:`GROUP_GAP` - одна группа), берётся группа у следа в пределах :data:`TRAIL_SECTOR`, иначе самая большая,
поровну - ближняя. Смотреть на людей - круговое среднее направлений, люди со всех сторон - на ближнего.

Стенд №92 (19.12.2026): у аудитории 101 гость стоял позади, справа трое студентов - среднее всех повернуло робота к
студентам. Стенд №93: группы по разрыву сцепились цепочкой (гости -110° и -99°, студент -48°, манекен 11° - разрывы
меньше 60°, одна группа на четверых), поэтому у следа берутся люди окном, а не группой.

Без ROS: тул (``tools/face_group.py``) даёт точки скана в кадре карты, сетку карты и позу робота. Поворот сетки карты
(``info.origin.orientation``) не учитывается: у карты rtabmap он нулевой.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Vec2 = Tuple[float, float]

#: Клетка свободна, если её занятость не выше (``OccupancyGrid``: 0 - свободно, 100 - занято, -1 - неизвестно).
FREE_MAX = 25
#: Точка ближе этого к занятой или неизвестной клетке - стена или мебель (шум лидара, сдвиг локализации), м.
MARGIN_M = 0.2
#: Наибольший разрыв между соседними точками одной кучки, м.
GAP_M = 0.2
#: Кучки ближе этого (центр к центру) - один человек: две ноги, м.
PERSON_M = 0.5
#: Человек - столько точек и больше.
MIN_POINTS = 3
#: Ширина человека в плоскости лидара (0,56 м над полом: ноги или корпус), м.
MIN_WIDTH_M = 0.05
MAX_WIDTH_M = 0.9
#: Где ищем: ближе - корпус и колёса самого робота, дальше - уже не «рядом», м.
NEAR_M = 0.6
FAR_M = 5.0
#: Люди со всех сторон (средний вектор направлений короче этой доли) - поворачиваемся к ближнему.
SPREAD_MIN = 0.3
#: Люди дальше этого друг от друга по направлению - разные группы (гости и прохожие), рад.
GROUP_GAP = math.radians(45.0)
#: Шли следом - люди не дальше этого от направления на след робота, рад.
TRAIL_WINDOW = math.radians(45.0)
#: Группа, что шла следом, - не дальше этого от направления на след робота, рад.
TRAIL_SECTOR = math.radians(90.0)
#: Точка следа - где робот был, когда был в стольких метрах отсюда по прямой (гости идут в 1,6-2,4 м позади), м.
TRAIL_BACK_M = 1.5


def wrap(angle: float) -> float:
    """Угол в (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class MapGrid:
    """Сетка карты: ``data`` построчно от ``origin`` (левый нижний угол), ``resolution`` - сторона клетки, м."""

    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int
    data: Sequence[int]

    def value(self, x: float, y: float) -> int:
        """Занятость клетки под точкой; вне карты - неизвестно (-1)."""
        i = int(math.floor((x - self.origin_x) / self.resolution))
        j = int(math.floor((y - self.origin_y) / self.resolution))
        if i < 0 or j < 0 or i >= self.width or j >= self.height:
            return -1
        return int(self.data[j * self.width + i])

    def clear(self, x: float, y: float, margin: float = MARGIN_M) -> bool:
        """Клетка под точкой свободна, и в ``margin`` вокруг ни занятых, ни неизвестных."""
        steps = int(math.ceil(margin / self.resolution))
        for dj in range(-steps, steps + 1):
            for di in range(-steps, steps + 1):
                if (di * di + dj * dj) * self.resolution**2 > margin**2 + 1e-12:
                    continue
                value = self.value(x + di * self.resolution, y + dj * self.resolution)
                if value < 0 or value > FREE_MAX:
                    return False
        return True


@dataclass(frozen=True)
class Person:
    """Человек по лидару: центр в карте, расстояние и направление от робота (кадр карты, рад), ширина, точки."""

    x: float
    y: float
    distance: float
    bearing: float
    width: float
    points: int


def _groups(points: Sequence[Optional[Vec2]], grid: MapGrid) -> List[List[Vec2]]:
    """Кучки точек вне карты подряд по лучам; луч без дальности или точка у стены рвёт кучку."""
    groups: List[List[Vec2]] = []
    current: List[Vec2] = []
    for point in points:
        if point is None or not grid.clear(*point):
            if current:
                groups.append(current)
            current = []
            continue
        if current and math.dist(current[-1], point) > GAP_M:
            groups.append(current)
            current = []
        current.append(point)
    if current:
        groups.append(current)
    # Скан по кругу: последняя кучка может продолжать первую через начало оборота.
    if len(groups) > 1 and points and points[0] is not None and points[-1] is not None:
        if groups[0][0] == points[0] and groups[-1][-1] == points[-1] and math.dist(points[0], points[-1]) <= GAP_M:
            groups[0] = groups.pop() + groups[0]
    return groups


def _centre(points: Sequence[Vec2]) -> Vec2:
    return (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))


def _width(points: Sequence[Vec2]) -> float:
    return max((math.dist(a, b) for index, a in enumerate(points) for b in points[index + 1 :]), default=0.0)


def people(points: Sequence[Optional[Vec2]], grid: MapGrid, robot: Vec2) -> List[Person]:
    """Люди рядом: ``points`` - точки скана в кадре карты по порядку лучей (``None`` - луч без дальности)."""
    merged: List[List[Vec2]] = []
    for group in _groups(points, grid):
        centre = _centre(group)
        for person in merged:
            if math.dist(_centre(person), centre) <= PERSON_M:
                person.extend(group)
                break
        else:
            merged.append(list(group))
    found: List[Person] = []
    for group in merged:
        x, y = _centre(group)
        distance = math.hypot(x - robot[0], y - robot[1])
        width = _width(group)
        if len(group) < MIN_POINTS or not MIN_WIDTH_M <= width <= MAX_WIDTH_M or not NEAR_M <= distance <= FAR_M:
            continue
        bearing = math.atan2(y - robot[1], x - robot[0])
        found.append(Person(x, y, distance, bearing, width, len(group)))
    return sorted(found, key=lambda person: person.distance)


def groups(found: Sequence[Person]) -> List[List[Person]]:
    """Люди группами по направлению: соседи по кругу направлений ближе :data:`GROUP_GAP` - одна группа."""
    if not found:
        return []
    ordered = sorted(found, key=lambda person: person.bearing)
    result: List[List[Person]] = [[ordered[0]]]
    for previous, person in zip(ordered, ordered[1:]):
        if person.bearing - previous.bearing > GROUP_GAP:
            result.append([person])
        else:
            result[-1].append(person)
    # Направления по кругу: последняя группа продолжает первую через ±180°.
    if len(result) > 1 and ordered[0].bearing + 2 * math.pi - ordered[-1].bearing <= GROUP_GAP:
        result[0] = result.pop() + result[0]
    return result


def direction(group: Sequence[Person]) -> float:
    """Куда смотреть на людей (кадр карты, рад): круговое среднее направлений; люди со всех сторон - на ближнего."""
    sin_sum = sum(math.sin(person.bearing) for person in group)
    cos_sum = sum(math.cos(person.bearing) for person in group)
    if math.hypot(sin_sum, cos_sum) < SPREAD_MIN * len(group):
        return min(group, key=lambda person: person.distance).bearing
    return math.atan2(sin_sum, cos_sum)


def choose(found: Sequence[Person], trail: Optional[float] = None) -> List[Person]:
    """Люди, к которым поворачиваться, ближние первыми; людей нет - пусто.

    ``trail`` - направление на след робота (кадр карты, рад): кто в :data:`TRAIL_WINDOW` от него, тот шёл следом.
    Там никого - группа у следа в :data:`TRAIL_SECTOR`; следа нет или и там никого - самая большая группа, поровну -
    та, где человек ближе.
    """
    if trail is not None:
        on_trail = [person for person in found if abs(wrap(person.bearing - trail)) <= TRAIL_WINDOW]
        if on_trail:
            return sorted(on_trail, key=lambda person: person.distance)
    candidates = groups(found)
    if not candidates:
        return []
    behind = []
    if trail is not None:
        behind = [group for group in candidates if abs(wrap(direction(group) - trail)) <= TRAIL_SECTOR]
    if behind:
        chosen = min(behind, key=lambda group: abs(wrap(direction(group) - trail)))
    else:
        chosen = max(candidates, key=lambda group: (len(group), -min(person.distance for person in group)))
    return sorted(chosen, key=lambda person: person.distance)


def facing(
    found: Sequence[Person], robot_yaw: float, expected: Optional[int] = None, trail: Optional[float] = None
) -> Optional[float]:
    """На сколько повернуться (рад, плюс - налево), чтобы смотреть на группу (:func:`choose`); людей нет - ``None``.

    ``expected`` - сколько людей ждём: смотрим на столько ближайших из группы.
    """
    chosen = choose(found, trail)
    if not chosen:
        return None
    if expected is not None and expected > 0:
        chosen = chosen[:expected]
    return wrap(direction(chosen) - robot_yaw)


def trail_point(points: Sequence[Vec2], robot: Vec2, back_m: float = TRAIL_BACK_M) -> Optional[Vec2]:
    """Где робот был, когда был в ``back_m`` отсюда по прямой: идём по следу (старые точки первыми) от конца назад.

    Робот не отъезжал так далеко - ``None``.
    """
    for point in reversed(points):
        if math.dist(point, robot) >= back_m:
            return point
    return None

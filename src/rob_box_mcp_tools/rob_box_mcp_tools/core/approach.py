"""Подъехать к человеку в кадре (#6035): кого выбрать, где он и куда поставить цель Nav2.

Модуль без ROS: наблюдения приходят сюда разобранными (:class:`Sighting`), трансформы - ``RigidTransform``
(``rob_box_nav_common.tf_lookup``), скан лидара - :class:`Scan`. Тул ``approach_person``
(``rob_box_mcp_tools.tools.approach``) собирает это из ROS и шлёт цель тем же путём, что поездка по координатам.

Где человек - по убыванию доверия:

1. ``Observation.position_map`` - точка детекции в ``map`` на момент кадра (глубина OAK-D и TF);
2. ``Observation.position_base_link`` - та же точка в базе робота; в ``map`` её переводит поза робота сейчас;
3. глубины нет (HIL: ``DEPTH_ENABLED=false``; глубина не досчиталась) - направление из бокса и ``camera_info``
   (:func:`bbox_bearing`), расстояние - ближайшее, что видит в этом направлении лидар (:func:`lidar_range`): стол,
   за которым человек сидит, - тоже то, перед чем встать. Слежению нужен он сам - ``core.box_range``.

Цель Nav2 - на прямой «робот - человек», за :data:`STOP_DISTANCE_M` до человека, курсом на него
(:func:`plan_approach`). Ехать меньше :data:`TURN_ONLY_M` незачем - только поворот на месте. Назад робот не сдаёт:
человек ближе дистанции остановки - тоже только поворот.

Прямая может упереться в мебель (#6053): тогда запасные цели - та же дистанция под углом к прямой, потом дальше от
человека, последним - поворот на месте (:func:`approach_options`). Какую из них достаёт планировщик Nav2, решает тул.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, replace
from typing import Iterable, List, NamedTuple, Optional, Sequence, Tuple

from .person_look import Look

#: Классы детекций, которые значат «человек»: YOLOv8n ``person`` и лицо RetinaFace (``Observation.class_name``).
PERSON_CLASSES: Tuple[str, ...] = ("person", "face")
#: Камеры, которые смотрят вперёд (``Observation.source`` - имя адаптера шва «Взгляд»). Потолочная камера людей
#: перед роботом не видит.
FRONT_SOURCES: Tuple[str, ...] = ("oak_d",)
#: Дистанция остановки от человека, м (карточка #6035: «подъехать до ~1,2 м»). Считается от центра базы робота
#: до точки детекции (поверхность человека): до переднего края корпуса остаётся около метра.
STOP_DISTANCE_M = 1.2
#: Пределы дистанции, которую может попросить модель: ближе - корпус упрётся в человека (передний край корпуса в 0.31 м
#: от центра базы, ``footprint`` в ``nav2_params.yaml``), дальше - это не «подъехать».
STOP_DISTANCE_MIN_M = 0.9
STOP_DISTANCE_MAX_M = 3.0
#: Ехать меньше - только поворот к человеку (карточка #6035: «ближе 0,2 м - только поворот»).
TURN_ONLY_M = 0.2
#: Nav2 закрывает цель, как только робот вошёл в круг допуска (``xy_goal_tolerance`` 0.25 м, ``nav2_params.yaml``;
#: то же число - ``action_outcome.NAV_XY_TOLERANCE_M``). Робот, едущий к человеку по прямой, встаёт на столько раньше
#: цели: стенд 16.12.2026 - до человека 1.43 м вместо 1.2 м. Цель ставится ближе к человеку на этот запас.
ARRIVE_SLACK_M = 0.25
#: Ближе этого к человеку цель не ставится, даже с запасом допуска, м: если Nav2 всё же доведёт до самой цели,
#: между передним краем корпуса (0.31 м от центра) и человеком останется 0.4 м.
MIN_GOAL_GAP_M = 0.7
#: Наблюдения старше самого свежего на столько - уже другой кадр: человек мог уйти.
FRESH_S = 1.0
#: Лицо в кадре по приезде (#6151, запись шлема 18.12.2026): камера на 0,54 м поднята на 15°, верх кадра - 34,7° над
#: горизонтом, и лицо стоящего (≈1,6 м) в кадре только дальше ≈1,5 м; подъезд на 1,2 м увёл его вверх из кадра.
#: Остановка - не ближе той, где верх бокса (верх лица, у тела - макушка) ниже верхнего края кадра на этот угол, рад:
#: у самого края детектор лицо режет и теряет, а Nav2 может довезти робота и до самой цели - на
#: :data:`ARRIVE_SLACK_M` ближе остановки.
FRAME_TOP_MARGIN_RAD = math.radians(3.0)

#: Запасные цели подъезда (#6053). Стенд 16.12.2026, аудитория 101: люди сидят за столами, и цель на прямой «робот -
#: человек» за 1.2 м до человека легла в препятствие глобального костмапа (стоимость 253). Nav2 не построил путь, 50 с
#: крутил восстановления (ожидание, отъезд назад, дважды поворот на 90°), бросил цель и оставил робота спиной к людям.
#: Поэтому перебираются запасные: та же дистанция под этими углами к прямой (точка на окружности вокруг человека),
#: потом остановка дальше на :data:`FARTHER_M` - на прямой и под теми же углами; последним - поворот на месте.
AROUND_DEG: Tuple[float, ...] = (35.0, -35.0, 70.0, -70.0)
FARTHER_M: Tuple[float, ...] = (0.6,)
#: Путь планировщика до цели длиннее прямой во столько раз (плюс запас, м) - это объезд комнаты, а не подъезд.
DETOUR_FACTOR = 2.0
DETOUR_SLACK_M = 1.0

#: Какая цель выбрана (поле данных тула ``goal_option``): прямая, вокруг человека, дальше от него, только поворот.
OPTION_DIRECT = "direct"
OPTION_AROUND = "around"
OPTION_FARTHER = "farther"
OPTION_TURN = "turn"

#: Сектор лидара вокруг направления на человека - эта доля ширины бокса: края бокса - уже фон по бокам.
BBOX_CORE_FRACTION = 0.8
#: Сектор не уже этого угла, рад: у дальнего человека бокс узкий, а луч лидара - через градус и меньше.
MIN_SECTOR_RAD = math.radians(2.0)
#: Лицо уже тела: в секторе лидара по боксу лица - один-два луча (стенд 16.12.2026: лицо 53 px на 3.4 м - сектор ±1.2°,
#: группы лучей нет). Для дальности берётся бокс человека, в котором лицо, а без него - бокс лица шире во столько раз
#: (плечи - около трёх лиц).
FACE_TO_BODY_WIDTH = 3.0
#: Лицо и человек одного кадра: их считают разные узлы зрения (vision-face, vision-hailo), кадры могут разойтись.
FRAME_MATCH_S = 0.3
#: Лучи на одном предмете - разрыв по дальности между соседними (по дальности) не больше этого, м.
CLUSTER_GAP_M = 0.3
#: Ноги человека - это несколько лучей; одиночный луч ближе всех - шум, а не человек.
CLUSTER_MIN_POINTS = 2

#: Тот же ли это человек, что поднял руку: место в кадре (-1 - левый край, 1 - правый) отличается не больше.
SAME_PLACE = 0.15

#: Откуда взята точка человека (поле данных тула ``position_source``).
SOURCE_MAP = "depth_map"
SOURCE_BASE = "depth_base"
SOURCE_LIDAR = "bbox_lidar"

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class Sighting:
    """Одно наблюдение детектора (``rob_box_perception_msgs/Observation``), разобранное для подъезда. ``look`` - во что
    человек одет: только у слежения (``core.sight_queue``) и если зрение это говорит."""

    class_name: str
    source: str
    stamp: float
    frame_id: str
    bbox: Tuple[float, float, float, float]
    image: Tuple[int, int]
    confidence: float = 0.0
    candidate_id: str = ""
    base: Optional[Vec3] = None
    map: Optional[Vec3] = None
    look: Optional[Look] = None

    @property
    def base_range(self) -> Optional[float]:
        """Расстояние от базы до точки детекции по полу, м; глубины нет - ``None``."""
        if self.base is None:
            return None
        return math.hypot(self.base[0], self.base[1])


class Intrinsics(NamedTuple):
    """Камера без искажений: фокусы и центр в пикселях кадра ``width × height`` (``camera_info.k``)."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def scaled(self, width: int, height: int) -> "Intrinsics":
        """Те же параметры для кадра другого размера (декодер мог уменьшить кадр)."""
        if not self.width or not self.height or (width, height) == (self.width, self.height):
            return self
        sx, sy = width / self.width, height / self.height
        return Intrinsics(self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, width, height)


class Scan(NamedTuple):
    """Скан лидара (``sensor_msgs/LaserScan``) в кадре ``frame_id``, снятый в ``stamp`` (с, часы датчиков)."""

    frame_id: str
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Sequence[float]
    stamp: float = 0.0


class Bearing(NamedTuple):
    """Направление на человека в кадре базы: откуда (центр камеры), куда (угол) и половина ширины бокса (угол)."""

    origin: Vec2
    angle: float
    half_width: float


class ApproachPlan(NamedTuple):
    """Цель Nav2 в кадре карты и то, как она получена (``option`` - одна из ``OPTION_*``)."""

    goal: Vec2
    heading: float
    distance_m: float
    travel_m: float
    turn_only: bool
    option: str = OPTION_DIRECT


def wrap(angle: float) -> float:
    """Угол в (-π, π]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def is_person(sighting: Sighting, ids: Optional[Iterable[str]] = None) -> bool:
    """Человек с передней камеры; с ``ids`` - ещё и узнан как одна из этих записей лиц (префикс ``person_id``)."""
    if sighting.class_name not in PERSON_CLASSES or sighting.source not in FRONT_SOURCES:
        return False
    if ids is None:
        return True
    candidate = sighting.candidate_id
    return bool(candidate) and any(candidate.startswith(prefix) for prefix in ids if prefix)


def fresh(sightings: Sequence[Sighting], window_s: float = FRESH_S) -> List[Sighting]:
    """Наблюдения последнего кадра (не старше самого свежего на ``window_s``)."""
    if not sightings:
        return []
    newest = max(s.stamp for s in sightings)
    return [s for s in sightings if s.stamp >= newest - window_s]


def pick_target(
    sightings: Sequence[Sighting], ids: Optional[Iterable[str]] = None, place: Optional[float] = None
) -> Optional[Sighting]:
    """Кого объезжать: ближайший человек (по глубине), а без глубины - с самым высоким боксом.

    ``ids`` - записи лиц, которые подходят по имени; ``None`` - любой человек. ``place`` - где в кадре тот, кто только
    что поднял руку: звал он, а не ближайший.
    """
    wanted = tuple(ids) if ids is not None else None
    people = fresh([s for s in sightings if is_person(s, wanted)])
    if place is not None:
        people = [s for s in people if abs(2.0 * s.bbox[0] / s.image[0] - 1.0 - place) <= SAME_PLACE] or people
    if not people:
        return None
    measured = [s for s in people if s.base_range is not None]
    if measured:
        return min(measured, key=lambda s: s.base_range)
    return max(people, key=lambda s: (s.bbox[3], s.confidence))


def _contains(bbox: Tuple[float, float, float, float], u: float, v: float) -> bool:
    cx, cy, w, h = bbox
    return abs(u - cx) <= w / 2.0 and abs(v - cy) <= h / 2.0


def body_box(face: Sighting, sightings: Sequence[Sighting]) -> Sighting:
    """Наблюдение, по чьему боксу искать дальность лидаром: для лица - человек того же кадра, в чьём боксе центр лица
    (самый тесный), а нет такого - лицо с боксом шире в :data:`FACE_TO_BODY_WIDTH` раз. Не лицо - оно само."""
    if face.class_name != "face":
        return face
    u, v = face.bbox[0], face.bbox[1]
    bodies = [
        s for s in sightings
        if s.class_name == "person" and s.source == face.source and abs(s.stamp - face.stamp) <= FRAME_MATCH_S
        and _contains(s.bbox, u, v)
    ]
    if bodies:
        return min(bodies, key=lambda s: s.bbox[2] * s.bbox[3])
    cx, cy, w, h = face.bbox
    return replace(face, bbox=(cx, cy, w * FACE_TO_BODY_WIDTH, h))


def _pixel_ray(u: float, v: float, camera: Intrinsics) -> Vec3:
    """Луч через пиксель ``(u, v)`` в оптическом кадре камеры (REP-103: z вперёд, x вправо, y вниз)."""
    return ((u - camera.cx) / camera.fx, (v - camera.cy) / camera.fy, 1.0)


def _ray_angle(transform, ray: Vec3) -> float:
    """Угол луча по полу в кадре базы: ``transform`` - база ← оптический кадр камеры."""
    tip = transform.apply(ray)
    origin = transform.translation
    return math.atan2(tip[1] - origin[1], tip[0] - origin[0])


def _ray_elevation(transform, ray: Vec3) -> float:
    """Угол луча над полом в кадре базы: ``transform`` - база ← оптический кадр камеры."""
    tip = transform.apply(ray)
    origin = transform.translation
    return math.atan2(tip[2] - origin[2], math.hypot(tip[0] - origin[0], tip[1] - origin[1]))


def stop_for_view(sighting: Sighting, camera: Intrinsics, camera_in_base, person_base: Vec2,
                  margin_rad: float = FRAME_TOP_MARGIN_RAD) -> Optional[float]:
    """Ближайшая дистанция остановки (центр базы - человек, как ``stop_m``), на которой верх бокса ещё в кадре.

    Высота верха бокса над камерой - из угла его верхней кромки и дальности по полу от камеры до человека
    (``person_base`` - точка человека в кадре базы на момент наблюдения). По приезде робот смотрит на человека:
    человек - на оси камеры, сама камера - на своём ``x`` от центра базы. ``None`` - ограничения нет: верх бокса не
    выше камеры (ближе лицо вверх не уйдёт) или верх кадра не выше горизонта.
    """
    cam = camera.scaled(*sighting.image)
    cx, cy, _w, h = sighting.bbox
    origin = camera_in_base.translation
    reach = math.hypot(person_base[0] - origin[0], person_base[1] - origin[1])
    rise = reach * math.tan(_ray_elevation(camera_in_base, _pixel_ray(cx, cy - h / 2.0, cam)))
    if rise <= 0.0:
        return None
    top = _ray_elevation(camera_in_base, _pixel_ray(cam.cx, 0.0, cam)) - margin_rad
    if top <= 0.0:
        return None
    return rise / math.tan(top) + float(origin[0])


def bbox_bearing(sighting: Sighting, camera: Intrinsics, camera_in_base) -> Bearing:
    """Направление на центр бокса и полуширина бокса по углу - в кадре базы.

    ``camera_in_base`` - ``RigidTransform`` база ← оптический кадр камеры; ``camera`` - параметры камеры (их
    приводим к размеру кадра наблюдения).
    """
    cam = camera.scaled(*sighting.image)
    cx, cy, w, _h = sighting.bbox
    angle = _ray_angle(camera_in_base, _pixel_ray(cx, cy, cam))
    left = _ray_angle(camera_in_base, _pixel_ray(cx - w / 2.0, cy, cam))
    right = _ray_angle(camera_in_base, _pixel_ray(cx + w / 2.0, cy, cam))
    origin = camera_in_base.translation
    return Bearing((float(origin[0]), float(origin[1])), angle, abs(wrap(left - right)) / 2.0)


def _beam_points(scan: Scan, laser_in_base) -> Iterable[Vec2]:
    """Точки скана с годной дальностью - в кадре базы (по полу)."""
    for index, value in enumerate(scan.ranges):
        if not math.isfinite(value) or not scan.range_min <= value <= scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        point = laser_in_base.apply((value * math.cos(angle), value * math.sin(angle), 0.0))
        yield float(point[0]), float(point[1])


def _nearest_cluster(distances: Sequence[float]) -> Optional[float]:
    """Медиана ближайшей группы лучей (:data:`CLUSTER_MIN_POINTS` и больше подряд с разрывом не больше
    :data:`CLUSTER_GAP_M`); групп нет - ``None``. Один луч в секторе - его дальность."""
    ordered = sorted(distances)
    if len(ordered) < CLUSTER_MIN_POINTS:
        return ordered[0] if ordered else None
    group = [ordered[0]]
    for value in ordered[1:]:
        if value - group[-1] <= CLUSTER_GAP_M:
            group.append(value)
        elif len(group) >= CLUSTER_MIN_POINTS:
            break
        else:
            group = [value]
    return statistics.median(group) if len(group) >= CLUSTER_MIN_POINTS else None


def lidar_range(scan: Scan, laser_in_base, bearing: Bearing) -> Optional[float]:
    """Дальность до человека от центра камеры по лучам лидара в секторе бокса, м; лучей нет - ``None``.

    ``laser_in_base`` - ``RigidTransform`` база ← кадр лидара. Сектор - :data:`BBOX_CORE_FRACTION` ширины бокса, но не
    уже :data:`MIN_SECTOR_RAD`. Ближе человека бывает только то, что стоит перед ним: берётся ближайшая группа лучей.
    """
    sector = max(MIN_SECTOR_RAD, bearing.half_width * BBOX_CORE_FRACTION)
    ox, oy = bearing.origin
    distances = []
    for x, y in _beam_points(scan, laser_in_base):
        dx, dy = x - ox, y - oy
        if abs(wrap(math.atan2(dy, dx) - bearing.angle)) <= sector:
            distances.append(math.hypot(dx, dy))
    return _nearest_cluster(distances)


def point_on_bearing(bearing: Bearing, distance: float) -> Vec2:
    """Точка на направлении ``bearing`` в ``distance`` м от центра камеры - в кадре базы."""
    ox, oy = bearing.origin
    return ox + distance * math.cos(bearing.angle), oy + distance * math.sin(bearing.angle)


def base_to_map(point: Vec2, robot: Vec2, yaw: float) -> Vec2:
    """Точка базы робота → карта по позе робота ``robot``, ``yaw`` в карте."""
    x, y = point
    return (robot[0] + x * math.cos(yaw) - y * math.sin(yaw), robot[1] + x * math.sin(yaw) + y * math.cos(yaw))


def map_to_base(point: Vec2, robot: Vec2, yaw: float) -> Vec2:
    """Точка карты → кадр базы робота по позе ``robot``, ``yaw`` в карте (обратное :func:`base_to_map`)."""
    dx, dy = point[0] - robot[0], point[1] - robot[1]
    return (dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw))


def plan_approach(robot: Vec2, robot_yaw: float, person: Vec2, stop_m: float = STOP_DISTANCE_M,
                  turn_only_m: float = TURN_ONLY_M, slack_m: float = ARRIVE_SLACK_M) -> ApproachPlan:
    """Цель подъезда в кадре карты: на прямой к человеку, курсом на него; робот встанет в ``stop_m`` от него.

    Цель - ближе на ``slack_m`` (Nav2 закрывает её на входе в круг допуска), но не ближе :data:`MIN_GOAL_GAP_M` к
    человеку. Ехать меньше ``turn_only_m`` (и человек ближе ``stop_m``) - цель в точке робота, только курс на человека.
    ``travel_m`` - сколько робот проедет (до ``stop_m``), а не до точки цели.
    """
    dx, dy = person[0] - robot[0], person[1] - robot[1]
    distance = math.hypot(dx, dy)
    heading = math.atan2(dy, dx) if distance > 1e-6 else robot_yaw
    travel = distance - stop_m
    if travel < turn_only_m:
        return ApproachPlan(robot, heading, distance, 0.0, True, OPTION_TURN)
    reach = distance - max(stop_m - slack_m, MIN_GOAL_GAP_M)
    goal = (robot[0] + dx / distance * reach, robot[1] + dy / distance * reach)
    return ApproachPlan(goal, heading, distance, travel, False, OPTION_DIRECT)


def approach_options(robot: Vec2, robot_yaw: float, person: Vec2, stop_m: float = STOP_DISTANCE_M,
                     turn_only_m: float = TURN_ONLY_M, slack_m: float = ARRIVE_SLACK_M) -> List[ApproachPlan]:
    """Планы подъезда по порядку предпочтения; последний - всегда поворот к человеку на месте.

    Первый - :func:`plan_approach` (прямая к человеку). За ним - та же дистанция остановки под углами
    :data:`AROUND_DEG` к прямой (точка на окружности вокруг человека), потом остановка дальше на :data:`FARTHER_M` - на
    прямой и под теми же углами. Пропускаются цели, до которых ехать меньше ``turn_only_m``, и остановки не ближе к
    человеку, чем робот сейчас (назад от человека робот не едет). Цель - ближе остановки на ``slack_m``, как у прямой.
    Человек ближе дистанции остановки - один план: поворот.
    """
    direct = plan_approach(robot, robot_yaw, person, stop_m, turn_only_m, slack_m)
    turn = ApproachPlan(robot, direct.heading, direct.distance_m, 0.0, True, OPTION_TURN)
    if direct.turn_only:
        return [turn]
    away = math.atan2(robot[1] - person[1], robot[0] - person[0])
    plans = [direct]
    for extra in (0.0,) + FARTHER_M:
        stop = stop_m + extra
        if stop > direct.distance_m - turn_only_m:
            break
        aim = max(stop - slack_m, MIN_GOAL_GAP_M)
        offsets = AROUND_DEG if extra == 0.0 else (0.0,) + AROUND_DEG
        for offset_deg in offsets:
            angle = away + math.radians(offset_deg)
            stop_point = (person[0] + stop * math.cos(angle), person[1] + stop * math.sin(angle))
            travel = math.hypot(stop_point[0] - robot[0], stop_point[1] - robot[1])
            if travel < turn_only_m:
                continue
            goal = (person[0] + aim * math.cos(angle), person[1] + aim * math.sin(angle))
            heading = math.atan2(person[1] - goal[1], person[0] - goal[0])
            option = OPTION_AROUND if extra == 0.0 else OPTION_FARTHER
            plans.append(ApproachPlan(goal, heading, direct.distance_m, travel, False, option))
    plans.append(turn)
    return plans


def path_length(points: Sequence[Vec2]) -> float:
    """Длина ломаной по точкам пути, м."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def detour_ok(robot: Vec2, goal: Vec2, length_m: float) -> bool:
    """Путь планировщика длиной ``length_m`` до ``goal`` - ещё подъезд, а не объезд (:data:`DETOUR_FACTOR`)."""
    straight = math.hypot(goal[0] - robot[0], goal[1] - robot[1])
    return length_m <= DETOUR_FACTOR * straight + DETOUR_SLACK_M


def clamp_stop_distance(value: Optional[float]) -> float:
    """Дистанция остановки из аргумента модели: не число - :data:`STOP_DISTANCE_M`, иначе в пределах."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return STOP_DISTANCE_M
    if not math.isfinite(number):
        return STOP_DISTANCE_M
    return min(STOP_DISTANCE_MAX_M, max(STOP_DISTANCE_MIN_M, number))

"""Толпа без Gazebo (#7610): держится ли робот за своим, когда вокруг стоят и ходят другие.

Решает настоящий код тула ``follow_person`` (``core.follow.step``): сюда приходят точки людей и лидара, отсюда - цель.
Вокруг него всё проще, чем в Gazebo, зато сцена считается за секунды: робот поворачивается и едет к цели со своей
скоростью в обход стен и людей, камера - из ``follow_scene`` (ошибка глубины, пропуски, провалы), но видит всех, кого не
закрыли, а лидар - лучи до стен и ног.

Сцен восемь (:data:`SCENES`): комната с людьми, угол, коридор со встречным, группа, попутчик, прохожие поперёк, чужой,
который уходит с того места, где встал свой, и встреча двоих. Расстановка зависит от зерна. Исход - :data:`OUTCOMES`.

    python -m rob_box_sim.follow_crowd              # 160 сцен, таблица
    python -m rob_box_sim.follow_crowd --scene room --seed 3 --robot 0.25 --person 1.0   # одна, подробно

Во что каждый одет, говорит :class:`Wardrobe` - так же похоже и непохоже, как у сети на настоящих людях; с ``--blind``
робот одежды не видит.
"""

from __future__ import annotations

import argparse
import heapq
import math
import random
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from itertools import product
from typing import Callable, NamedTuple, Sequence

import numpy as np
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl
from rob_box_mcp_tools.core.person_look import Look

from rob_box_sim.follow_scene import CAMERA_RANGE_M, CAMERAS, FRAME_PERIOD_S, LATENCY_S, Camera, Follower
from rob_box_sim.geometry2d import Box, Point, Pose2D, wrap_angle
from rob_box_sim.robot_camera import CAMERA
from rob_box_sim.walking_person import PERSON_RADIUS_M, Walk

#: Чем кончилось: доехал до своего; едет за чужим; честно потерял; встал и не знает пути; не успел.
OUTCOMES = ("caught_up", "stranger", "lost", "no_way", "timeout")

STEP_S = 0.25  # шаг тула (UPDATE_PERIOD_S)
MOVE_S = 0.05
TURN_RPS = 0.8  # поворот на месте, рад/с
CELL_M = 0.1
KEEP_M = 0.36  # центр робота ближе к стене не проходит
NEAR_M = 0.45  # а ближе к человеку сам не подъезжает
BEAMS = 360
LIDAR_RANGE_M = 10.0
CATCH_UP_S = 90.0

#: Вид человека, как у ``repvgg_a0_person_reid_512`` на PETS09-S2L1 (835 взглядов, 19 человек): два взгляда на одного с
#: одной стороны похожи в среднем на 0.83, спереди и со спины - на 0.78, на двоих разных - на 0.30. Чисел столько,
#: чтобы, как и там, трое-четверо чужих из ста были одеты почти так же.
SAME_SIDE, OTHER_SIDE, STRANGERS = 0.83, 0.78, 0.30
NUMBERS = 14
#: Столько взглядов ни о чём: человек закрыт наполовину, кадр смазан.
SMEARED = 0.03
#: Робот держится за чужого столько подряд, с, - уехал за чужим.
WRONG_S = 4.0
STAND_S = 3.0


class Person(NamedTuple):
    """Человек сцены: как идёт; ``walk`` стоящего - из одной точки."""

    walk: Walk

    def at(self, t: float) -> Point:
        return self.walk.at(t)[0]


@dataclass(frozen=True)
class Crowd:
    """Сцена: стены, свой и чужие."""

    boxes: tuple[Box, ...]
    him: Person
    others: tuple[Person, ...]


def _wall(x0: float, y0: float, x1: float, y1: float) -> Box:
    name = f"{x0:.1f}_{y0:.1f}_{x1:.1f}_{y1:.1f}"
    return Box(name, (x0 + x1) / 2, (y0 + y1) / 2, abs(x1 - x0) + 0.1, abs(y1 - y0) + 0.1, 2.5)


def _hall(left: float, bottom: float, right: float, top: float) -> list[Box]:
    return [
        _wall(left, bottom, right, bottom),
        _wall(left, top, right, top),
        _wall(left, bottom, left, top),
        _wall(right, bottom, right, top),
    ]


class Director:
    """Расставляет людей: места чуть гуляют от зерна, скорость - шага своего."""

    def __init__(self, seed: int, speed: float):
        self.random, self.speed = random.Random(seed), speed

    def near(self, x: float, y: float, spread: float = 0.25) -> Point:
        return x + self.random.uniform(-spread, spread), y + self.random.uniform(-spread, spread)

    def walks(self, *route: Point, start: float = STAND_S, speed: float | None = None) -> Person:
        return Person(Walk(tuple(route), speed or self.speed, start))

    def stands(self, x: float, y: float, spread: float = 0.25) -> Person:
        place = self.near(x, y, spread)
        return Person(Walk((place, place), 1.0, 0.0))


HIS_START = (1.7, 0.0)


def _room(d: Director) -> Crowd:
    boxes = [
        _wall(-1.5, -1, 7.5, -1),
        _wall(-1.5, 1, 4.1, 1),
        _wall(5.3, 1, 7.5, 1),
        _wall(-1.5, -1, -1.5, 1),
        _wall(2, 1, 2, 6.2),
        _wall(2, 6.2, 7.5, 6.2),
        _wall(7.5, -1, 7.5, 6.2),
    ]
    him = d.walks(HIS_START, (4.7, 0.0), (4.7, 2.0), d.near(6.5, 4.9))
    return Crowd(tuple(boxes), him, (d.stands(3.0, 3.4), d.stands(5.0, 5.3), d.stands(3.3, 5.1)))


def _corner(d: Director) -> Crowd:
    boxes = [
        _wall(-1.5, -1, 5, -1),
        _wall(-1.5, 1, 3, 1),
        _wall(-1.5, -1, -1.5, 1),
        _wall(5, -1, 5, 8),
        _wall(3, 1, 3, 8),
        _wall(3, 8, 5, 8),
    ]
    him = d.walks(HIS_START, (4.0, 0.0), d.near(4.1, 6.6, 0.15))
    return Crowd(tuple(boxes), him, (d.stands(4.55, -0.55, 0.1), d.stands(3.45, 3.1, 0.1)))


def _corridor(d: Director) -> Crowd:
    boxes = [
        _wall(-1.5, -1.2, 14, -1.2),
        _wall(-1.5, 1.2, 14, 1.2),
        _wall(-1.5, -1.2, -1.5, 1.2),
        _wall(14, -1.2, 14, 1.2),
    ]
    him = d.walks(HIS_START, (6.0, -0.35), d.near(11.0, -0.2))
    towards = d.walks(d.near(10.5, 0.6, 0.1), (-1.0, 0.65), start=STAND_S + d.random.uniform(0.0, 3.0))
    return Crowd(tuple(boxes), him, (towards, d.stands(5.4, 0.85, 0.1)))


def _group(d: Director) -> Crowd:
    boxes = _hall(-1.5, -4, 10, 4)
    him = d.walks(HIS_START, (4.0, 0.3), (5.6, 0.9), d.near(8.3, 1.6))
    ring = [(5.0 + 0.75 * math.cos(angle), -0.75 + 0.75 * math.sin(angle)) for angle in (0.3, 1.9, 3.5, 5.0)]
    return Crowd(tuple(boxes), him, tuple(d.stands(x, y, 0.12) for x, y in ring))


def _companion(d: Director) -> Crowd:
    boxes = _hall(-1.5, -5, 9, 5) + [_wall(6.5, -1.6, 9, -1.6), _wall(6.5, 1.6, 9, 1.6)]
    him = d.walks(HIS_START, (5.2, 0.0), d.near(5.8, -3.6))
    beside = d.walks((1.7, 0.75), (5.2, 0.75), d.near(5.8, 3.6))
    return Crowd(tuple(boxes), him, (beside,))


def _crossing(d: Director) -> Crowd:
    boxes = _hall(-1.5, -4, 11, 4)
    him = d.walks(HIS_START, d.near(9.0, 0.0))
    first = d.walks((3.3, 3.2), (3.3, -3.2), start=STAND_S + d.random.uniform(0.0, 2.0))
    second = d.walks((5.2, -3.2), (5.2, 3.2), start=STAND_S + d.random.uniform(1.0, 4.0))
    return Crowd(tuple(boxes), him, (first, second))


def _swap(d: Director) -> Crowd:
    boxes = _hall(-1.5, -4, 10, 4)
    him = d.walks(HIS_START, (5.0, 0.0))
    leaves = d.walks(d.near(5.3, 0.85, 0.1), d.near(8.6, 2.6), start=him.walk.end - 0.5)
    return Crowd(tuple(boxes), him, (leaves, d.stands(4.0, -2.6)))


def _meeting(d: Director) -> Crowd:
    boxes = _hall(-1.5, -5, 10, 5) + [_wall(6.4, -2.0, 6.4, 2.0)]
    him = d.walks(HIS_START, (4.6, 0.0), (4.8, 1.0), d.near(5.4, 3.6))
    comes = d.walks((5.2, -3.8), (5.2, -0.4), (5.0, 0.3), d.near(5.4, -3.6), start=STAND_S)
    return Crowd(tuple(boxes), him, (comes, d.stands(8.3, 0.0)))


SCENES: dict[str, Callable[[Director], Crowd]] = {
    "room": _room,
    "corner": _corner,
    "corridor": _corridor,
    "group": _group,
    "companion": _companion,
    "crossing": _crossing,
    "swap": _swap,
    "meeting": _meeting,
}


# ============================================================
# Лидар и дорога
# ============================================================


class Space:
    """Стены: лучи лидара до них и до людей, клетки, где робот помещается."""

    def __init__(self, boxes: Sequence[Box]):
        corners = [box.corners() for box in boxes]
        edges = [(a, b) for shape in corners for a, b in zip(shape, (*shape[1:], shape[0]))]
        self._from = np.array([edge[0] for edge in edges])
        self._along = np.array([edge[1] for edge in edges]) - self._from
        points = np.array([point for shape in corners for point in shape])
        self._low = points.min(axis=0) - 0.2
        self._size = tuple(int(value) for value in np.ceil((points.max(axis=0) + 0.2 - self._low) / CELL_M))
        xs, ys = (self._low[axis] + (np.arange(self._size[axis]) + 0.5) * CELL_M for axis in (0, 1))
        self._cells = np.stack(np.meshgrid(xs, ys, indexing="ij"), axis=-1)
        self._gap = np.min([self._to_edge(edge) for edge in range(len(edges))], axis=0)

    def _to_edge(self, edge: int) -> np.ndarray:
        start, along = self._from[edge], self._along[edge]
        share = np.clip(((self._cells - start) @ along) / max(along @ along, 1e-9), 0.0, 1.0)
        return np.linalg.norm(self._cells - start - share[..., None] * along, axis=-1)

    def beams(self, robot: Pose2D, people: Sequence[Point]) -> list[Point]:
        """Точки лидара в карте, по кругу от носа робота."""
        angles = robot.yaw + np.arange(BEAMS) * 2.0 * math.pi / BEAMS
        ray = np.stack([np.cos(angles), np.sin(angles)], axis=1)
        eye = np.array([robot.x, robot.y])
        apart = self._from - eye
        cross = ray[:, None, 0] * self._along[None, :, 1] - ray[:, None, 1] * self._along[None, :, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            far = (apart[None, :, 0] * self._along[None, :, 1] - apart[None, :, 1] * self._along[None, :, 0]) / cross
            share = (apart[None, :, 0] * ray[:, None, 1] - apart[None, :, 1] * ray[:, None, 0]) / cross
        far = np.where((far > 0.0) & (share >= 0.0) & (share <= 1.0), far, np.inf).min(axis=1)
        for person in people:
            to = np.array(person) - eye
            along = ray @ to
            aside = np.abs(ray[:, 0] * to[1] - ray[:, 1] * to[0])
            leg = PERSON_RADIUS_M * 0.75
            hit = (along > 0.0) & (aside < leg)
            far = np.where(hit, np.minimum(far, along - np.sqrt(np.maximum(leg * leg - aside * aside, 0.0))), far)
        seen = np.isfinite(far) & (far < LIDAR_RANGE_M) & (far > fl.SELF_M)
        points = eye + ray[seen] * far[seen][:, None]
        return [(float(x), float(y)) for x, y in points]

    def path(self, start: Point, goal: Point, people: Sequence[Point]) -> list[Point] | None:
        """Дорога в обход стен и людей (A*); до цели не пройти - ``None``."""
        gap = self._gap
        for person in people:
            gap = np.minimum(gap, np.linalg.norm(self._cells - np.array(person), axis=-1) - PERSON_RADIUS_M * 0.75)
        free = gap >= KEEP_M
        begin, end = self._cell(start), self._cell(goal)
        if not self._inside(end) or not free[end]:
            end = self._nearest(free, end, 0.35)
            if end is None:
                return None
        free = free.copy()
        free[begin] = True
        if self._straight(free, begin, end):
            return [goal]
        best, queue, came = {begin: 0.0}, [(0.0, begin)], {}
        while queue:
            _, cell = heapq.heappop(queue)
            if cell == end:
                break
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                step = cell[0] + dx, cell[1] + dy
                if not self._inside(step) or not free[step]:
                    continue
                cost = best[cell] + math.hypot(dx, dy)
                if cost < best.get(step, math.inf):
                    best[step], came[step] = cost, cell
                    heapq.heappush(queue, (cost + math.hypot(step[0] - end[0], step[1] - end[1]), step))
        if end not in came:
            return None
        cells = [end]
        while cells[-1] != begin:
            cells.append(came[cells[-1]])
        cells.reverse()
        corners, index = [], 0  # только повороты: между ними - по прямой
        while index < len(cells) - 1:
            further = range(len(cells) - 1, index + 1, -1)
            index = next((k for k in further if self._straight(free, cells[index], cells[k])), index + 1)
            corners.append(tuple(float(value) for value in self._cells[cells[index]]))
        return corners

    def _cell(self, point: Point) -> tuple[int, int]:
        return tuple(int((value - low) / CELL_M) for value, low in zip(point, self._low))

    def _inside(self, cell: tuple[int, int]) -> bool:
        return 0 <= cell[0] < self._size[0] and 0 <= cell[1] < self._size[1]

    def _nearest(self, free: np.ndarray, cell: tuple[int, int], reach_m: float) -> tuple[int, int] | None:
        reach = round(reach_m / CELL_M)
        near = [
            (dx * dx + dy * dy, (cell[0] + dx, cell[1] + dy))
            for dx, dy in product(range(-reach, reach + 1), repeat=2)
            if self._inside((cell[0] + dx, cell[1] + dy)) and free[cell[0] + dx, cell[1] + dy]
        ]
        return min(near)[1] if near else None

    def _straight(self, free: np.ndarray, start: tuple[int, int], end: tuple[int, int]) -> bool:
        count = 2 * max(abs(end[0] - start[0]), abs(end[1] - start[1])) + 1
        xs, ys = (np.rint(np.linspace(start[axis], end[axis], count)).astype(int) for axis in (0, 1))
        return bool(free[xs, ys].all())


@dataclass
class Robot:
    """Повернулся - поехал: дорогу строит заново раз в шаг, перед человеком и стеной встаёт сам."""

    space: Space
    speed: float
    pose: Pose2D = Pose2D(0.0, 0.0)
    goal: Pose2D | None = None
    road: list[Point] = field(default_factory=list)

    def plan(self, goal: Pose2D | None, people: Sequence[Point]) -> None:
        self.goal = goal or self.goal
        if self.goal is None:
            return
        here, there = (self.pose.x, self.pose.y), (self.goal.x, self.goal.y)
        self.road = [] if math.dist(here, there) < 0.12 else self.space.path(here, there, people) or []

    def move(self, people: Sequence[Point]) -> None:
        if self.goal is None:
            return
        while self.road and math.dist((self.pose.x, self.pose.y), self.road[0]) < 0.08:
            self.road.pop(0)
        if self.road:
            x, y = self.road[0]
            heading = math.atan2(y - self.pose.y, x - self.pose.x)
        else:
            heading = self.goal.yaw
        turn = wrap_angle(heading - self.pose.yaw)
        yaw = self.pose.yaw + max(-TURN_RPS * MOVE_S, min(TURN_RPS * MOVE_S, turn))
        ahead = self.speed * MOVE_S if self.road and abs(turn) < 0.35 else 0.0
        here = self.pose.x, self.pose.y
        there = here[0] + ahead * math.cos(yaw), here[1] + ahead * math.sin(yaw)
        if any(math.dist(there, person) < min(NEAR_M, math.dist(here, person)) for person in people):
            there = here
        self.pose = Pose2D(*there, wrap_angle(yaw))


# ============================================================
# Камера, которая видит всех
# ============================================================


def _hidden(eye: Point, person: Point, others: Sequence[Point]) -> bool:
    """Закрыт ли человек тем, кто стоит ближе к камере."""
    dx, dy = person[0] - eye[0], person[1] - eye[1]
    reach = math.hypot(dx, dy)
    for other in others:
        ox, oy = other[0] - eye[0], other[1] - eye[1]
        along = (ox * dx + oy * dy) / reach
        if 0.0 < along < reach - PERSON_RADIUS_M and abs(ox * dy - oy * dx) / reach < PERSON_RADIUS_M:
            return True
    return False


class Wardrobe:
    """Кто во что одет. Вид - общее у всех людей, своё у каждого и у каждой его стороны, остальное меняется от кадра к
    кадру."""

    def __init__(self, people: Sequence[Person], seed: int):
        self.random, self.people = random.Random(seed * 7919 + 13), people
        common = self._any()
        everyone, side = STRANGERS / SAME_SIDE, OTHER_SIDE / SAME_SIDE
        clothes = [_mixed(common, self._any(), everyone) for _ in people]
        self.sides = [[_mixed(one, self._any(), side) for _ in range(2)] for one in clothes]
        self.stands = [self.random.randrange(2) for _ in people]

    def of(self, index: int, now: float, eye: Point, place: Point) -> Look:
        """Что увидела бы сеть на человеке ``index``: спереди он или со спины."""
        _, (vx, vy) = self.people[index].walk.at(now)
        away = vx * (place[0] - eye[0]) + vy * (place[1] - eye[1])
        side = self.stands[index] if math.hypot(vx, vy) < 0.05 else int(away > 0.0)
        if self.random.random() < SMEARED:
            return Look(self._any())
        return Look(_mixed(self.sides[index][side], self._any(), SAME_SIDE))

    def _any(self) -> list[float]:
        numbers = [self.random.gauss(0.0, 1.0) for _ in range(NUMBERS)]
        length = math.sqrt(sum(value * value for value in numbers))
        return [value / length for value in numbers]


def _mixed(one: Sequence[float], other: Sequence[float], share: float) -> list[float]:
    """Вектор, похожий на ``one`` на корень из ``share``: два таких похожи друг на друга на ``share``."""
    mine, theirs = math.sqrt(share), math.sqrt(1.0 - share)
    return [mine * a + theirs * b for a, b in zip(one, other)]


class Eyes:
    """Камеры следящего - по одной на человека, но провалы детектора у них общие: он слепнет сразу на всех."""

    def __init__(self, boxes: Sequence[Box], people: int, seed: int, looks: Wardrobe | None = None):
        self.cameras = [Camera(boxes, LATENCY_S, CAMERAS["noisy"], seed * 1000 + index) for index in range(people)]
        for camera in self.cameras[1:]:
            camera._gap_shift = self.cameras[0]._gap_shift
        self.looks = looks

    def shoot(self, now: float, robot: Pose2D, people: Sequence[Point]) -> None:
        eye = robot.compose(CAMERA)
        for index, (camera, person) in enumerate(zip(self.cameras, people)):
            others = [other for number, other in enumerate(people) if number != index]
            if math.dist((eye.x, eye.y), person) < CAMERA_RANGE_M and _hidden((eye.x, eye.y), person, others):
                camera.shots += 1
                continue
            before = len(camera._ready)
            camera.shoot(now, robot, robot, person)
            if self.looks is not None and len(camera._ready) > before:
                due, frame = camera._ready[-1]
                camera._ready[-1] = due, frame._replace(look=self.looks.of(index, now, (eye.x, eye.y), person))

    def drain(self, now: float) -> list[fl.Candidate]:
        return [frame for camera in self.cameras for frame in camera.drain(now)]


# ============================================================
# Сцена от начала до конца
# ============================================================


@dataclass(frozen=True)
class Case:
    scene: str
    seed: int
    robot: float
    person: float
    looks: bool = True


@dataclass(frozen=True)
class Result:
    outcome: str
    seconds: float


def play(case: Case, looks: Wardrobe | None = None, watch: Callable | None = None) -> Result:
    """Проиграть сцену; ``watch(now, robot, people, track)`` - смотреть за каждым шагом."""
    crowd = SCENES[case.scene](Director(case.seed, case.person))
    everyone = (crowd.him, *crowd.others)
    looks = looks or (Wardrobe(everyone, case.seed) if case.looks else None)
    space, robot = Space(crowd.boxes), Robot(Space(crowd.boxes), case.robot)
    eyes = Eyes(crowd.boxes, len(everyone), case.seed, looks)
    follower: Follower | None = None
    now, next_frame, next_step, wrong_since, near_since = 0.0, 0.0, 0.0, None, None
    deadline = crowd.him.walk.end + CATCH_UP_S
    while now < deadline:
        people = [person.at(now) for person in everyone]
        if now >= next_frame:
            next_frame += FRAME_PERIOD_S
            eyes.shoot(now, robot.pose, people)
        if now >= next_step:
            next_step += STEP_S
            frames = eyes.drain(now)
            beams = space.beams(robot.pose, people)
            if follower is None:
                first = min(frames, key=lambda one: math.dist(one.point, people[0]), default=None)
                if first is None or math.dist(first.point, people[0]) > 0.6:
                    now += MOVE_S
                    continue
                follower = Follower(first, now)
                robot.plan(follower.goal(robot.pose, beams), people)
            goal = follower.step(frames, robot.pose, now, beams)
            robot.plan(goal, people)
            track = follower.track
            if watch is not None:
                watch(now, robot.pose, people, track)
            apart = [math.dist(track.point, person) for person in people]
            on_stranger = now - track.seen_at < 1.0 and min(apart[1:]) < 0.6 < 0.9 < apart[0]
            wrong_since = (wrong_since or now) if on_stranger else None
            if wrong_since is not None and now - wrong_since >= WRONG_S:
                return Result("stranger", now)
            here = math.dist((robot.pose.x, robot.pose.y), people[0]) < ap.STOP_DISTANCE_M + 0.45
            on_him = now > crowd.him.walk.end and here and apart[0] < 0.6 and now - track.seen_at < 1.0
            near_since = (near_since or now) if on_him else None
            if near_since is not None and now - near_since >= 1.0:
                return Result("caught_up", now)
            if follower.lost(now):
                return Result("lost", now)
            if follower.no_way(now):
                return Result("no_way", now)
        robot.move(people)
        now = round(now + MOVE_S, 6)
    return Result("timeout", now)


def cases(seeds: int = 5, looks: bool = True) -> list[Case]:
    """Полный счёт: каждая сцена с пятью зёрнами, двумя скоростями робота и двумя - человека."""
    return [Case(scene, seed, robot, person, looks) for scene, seed, robot, person in
            product(SCENES, range(1, seeds + 1), (0.15, 0.25), (0.5, 1.0))]  # fmt: skip


def table(results: Sequence[tuple[Case, Result]]) -> str:
    """Исходы по сценам и всего."""
    rows = [f"{'':10}" + "".join(f"{name:>10}" for name in OUTCOMES)]
    for scene in (*SCENES, "all"):
        count = Counter(result.outcome for case, result in results if scene in (case.scene, "all"))
        rows.append(f"{scene:10}" + "".join(f"{count[name]:10}" for name in OUTCOMES))
    return "\n".join(rows)


def _play(case: Case) -> Result:
    return play(case)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Слежение за человеком среди других, без Gazebo")
    parser.add_argument("--scene", choices=sorted(SCENES))
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--robot", type=float, default=0.25)
    parser.add_argument("--person", type=float, default=1.0)
    parser.add_argument("--blind", action="store_true", help="робот не видит, кто во что одет")
    parser.add_argument("--jobs", type=int, default=8)
    args = parser.parse_args(argv)
    if args.scene:
        case = Case(args.scene, args.seed, args.robot, args.person, not args.blind)
        print(play(case, watch=lambda now, robot, people, track: print(
            f"{now:6.2f} робот ({robot.x:5.2f}, {robot.y:5.2f}, {math.degrees(robot.yaw):4.0f}°) свой "
            f"({people[0][0]:5.2f}, {people[0][1]:5.2f}) трек ({track.point[0]:5.2f}, {track.point[1]:5.2f}) "
            f"не видно {now - track.seen_at:4.1f} с")))  # fmt: skip
        return 0
    todo = cases(looks=not args.blind)
    with ProcessPoolExecutor(args.jobs) as pool:
        results = list(pool.map(_play, todo, chunksize=2))
    print(table(list(zip(todo, results))))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

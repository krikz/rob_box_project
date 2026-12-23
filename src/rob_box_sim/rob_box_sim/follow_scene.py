"""Слежение за человеком без нейросети (#6080): сцены, что видит камера и куда тул ``follow_person`` шлёт цель.

Кого и куда - шаг самого тула (``rob_box_mcp_tools.core.follow.step``): кадры камеры и точки лидара. Вместо OAK-D и
YOLO - геометрия: точка на ближней к камере стороне человека, если он в поле зрения, не дальше CAMERA_RANGE_M и не за
стеной.

Камера бывает точная (``exact``) и шумная (``noisy``): с ошибкой глубины, пропущенными кадрами и провалами детектора,
как на роботе, - :data:`CAMERAS`. Чего здесь нет: ложных и чужих людей. Стены мира ниже человека, но считаются стенами
до потолка: через них его не видно. Ошибка локализации в точке человека есть.
"""

from __future__ import annotations

import math
import random
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import yaml
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl

from rob_box_sim.geometry2d import Box, Point, Pose2D, signed_distance, wrap_angle
from rob_box_sim.robot_camera import CAMERA, CAMERA_HFOV, CAMERA_Z
from rob_box_sim.walking_person import PERSON_RADIUS_M

CAMERA_RANGE_M = 8.0
# Наблюдений человека на роботе - 2 в секунду (стенд HIL 16.12.2026, core/follow.py). Задержка от кадра до точки -
# допущение: OAK-D, YOLO на Hailo, сеть между платами.
FRAME_PERIOD_S = 0.5
LATENCY_S = 0.3


@dataclass(frozen=True)
class Detector:
    """Чем камера хуже геометрии. Без параметров - ничем."""

    range_m: float = 0.0  # ошибка дальности (сигма), м
    range_per_m2: float = 0.0  # она же у стерео растёт как квадрат дальности: столько на каждый м², м
    bearing_rad: float = 0.0  # ошибка направления (сигма), рад
    miss: float = 0.0  # доля кадров, где человека не нашёл
    gap_s: float = 0.0  # провал: столько подряд никого не видит
    gap_every_s: float = 1.0  # провал раз в столько, с


# Глубина OAK-D на 6 м ошибается до 4 % (паспорт: docs.luxonis.com, depth accuracy). Детектор на ходу теряет человека на
# 3 с и дольше (стенд HIL 16.12.2026); что пропущен каждый пятый кадр, а провал - раз в 15 с, - допущение.
CAMERAS = {
    "exact": Detector(),
    "noisy": Detector(
        range_m=0.02, range_per_m2=0.0067, bearing_rad=math.radians(0.5), miss=0.2, gap_s=3.5, gap_every_s=15.0
    ),
}


@dataclass(frozen=True)
class Scene:
    name: str
    world: str
    route: tuple[Point, ...]
    stand_s: float  # сколько человек стоит после старта слежения
    catch_up_s: float  # сколько ждать робота, когда человек встал


def load_scene(path: Path, name: str) -> Scene:
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    if name not in doc["scenes"]:
        raise SystemExit(f"сцены {name!r} нет в {path}: есть {sorted(doc['scenes'])}")
    fields = {**doc["defaults"], **doc["scenes"][name]}
    return Scene(name=name, **{**fields, "route": tuple((x, y) for x, y in fields["route"])})


def visible(robot: Pose2D, person: Point, boxes: Sequence[Box]) -> bool:
    """Видит ли камера робота человека: дальность, поле зрения, стены между ними."""
    eye = robot.compose(CAMERA)
    dx, dy = person[0] - eye.x, person[1] - eye.y
    if math.hypot(dx, dy) > CAMERA_RANGE_M or abs(wrap_angle(math.atan2(dy, dx) - eye.yaw)) > CAMERA_HFOV / 2.0:
        return False
    ray = [(eye.x, eye.y), person]
    return all(signed_distance(ray, box.corners()) > 0.0 for box in boxes if box.height > CAMERA_Z)


def surface_point(robot: Pose2D, person: Point) -> Point:
    """Точка, которую даёт глубина: ближняя к камере сторона человека."""
    eye = robot.compose(CAMERA)
    dx, dy = person[0] - eye.x, person[1] - eye.y
    reach = math.hypot(dx, dy)
    share = max(0.0, 1.0 - PERSON_RADIUS_M / reach) if reach > 0.0 else 0.0
    return eye.x + dx * share, eye.y + dy * share


class Camera:
    """Кадры камеры: точки человека в карте, доступные тулу через ``latency_s`` после кадра.

    ``seed`` - какие кадры пропустит и как ошибётся ``detector``: с тем же зерном - так же.
    """

    def __init__(
        self,
        boxes: Sequence[Box],
        latency_s: float = LATENCY_S,
        detector: Detector = CAMERAS["exact"],
        seed: int = 0,
    ):
        self.boxes = boxes
        self.latency_s = latency_s
        self.detector = detector
        self.shots = 0
        self.seen = 0
        self._random = random.Random(seed)
        self._gap_shift = self._random.uniform(0.0, detector.gap_every_s)
        self._ready: list[tuple[float, fl.Candidate]] = []

    def shoot(self, now: float, truth: Pose2D, estimate: Pose2D | None, person: Point) -> None:
        """Кадр: видно ли человека - по истинной позе, точка в карте - по позе, которую знает робот."""
        self.shots += 1
        if estimate is None or not visible(truth, person, self.boxes) or self._missed(now):
            return
        self.seen += 1
        point = estimate.compose(truth.inverse().compose(Pose2D(*self._measured(truth, person))))
        self._ready.append((now + self.latency_s, fl.Candidate((point.x, point.y), now)))

    def _missed(self, now: float) -> bool:
        """Человек в кадре, а детектор его не нашёл."""
        gap = (now + self._gap_shift) % self.detector.gap_every_s < self.detector.gap_s
        return gap or self._random.random() < self.detector.miss

    def _measured(self, truth: Pose2D, person: Point) -> Point:
        """Точка человека с ошибкой камеры: вдоль луча - дальность, поперёк - направление."""
        eye, point = truth.compose(CAMERA), surface_point(truth, person)
        dx, dy = point[0] - eye.x, point[1] - eye.y
        reach = math.hypot(dx, dy)
        spread = math.hypot(self.detector.range_m, self.detector.range_per_m2 * reach * reach)
        share = max(0.0, 1.0 + self._random.gauss(0.0, spread) / reach) if reach > 0.0 else 1.0
        turn = self._random.gauss(0.0, self.detector.bearing_rad)
        cos, sin = share * math.cos(turn), share * math.sin(turn)
        return eye.x + dx * cos - dy * sin, eye.y + dx * sin + dy * cos

    def drain(self, now: float) -> list[fl.Candidate]:
        """Кадры, которые к ``now`` дошли до тула; отдаются один раз."""
        frames = [frame for due, frame in self._ready if due <= now]
        self._ready = [(due, frame) for due, frame in self._ready if due > now]
        return frames


class Follower:
    """Слежение, как у тула ``follow_person``: где человек, цель в ``goal_update`` и сколько каких целей было."""

    def __init__(self, first: fl.Candidate, now: float, stop_m: float = ap.STOP_DISTANCE_M):
        self.track = fl.Track(first.point, first.stamp, now)
        self.stop_m = stop_m
        self.goals: Counter[str] = Counter()

    def goal(self, robot: Pose2D, obstacles: Sequence[Point] | None) -> Pose2D:
        """Первая цель."""
        plan = fl.aim(self.track, (robot.x, robot.y), robot.yaw, self.stop_m, obstacles)
        return Pose2D(*plan.goal, plan.heading)

    def step(
        self,
        frames: Sequence[fl.Candidate],
        robot: Pose2D | None,
        now: float,
        obstacles: Sequence[Point] | None = None,
    ) -> Pose2D | None:
        """Новая цель; ``None`` - робот едет к прежней. ``obstacles`` - точки лидара в карте (``None`` - скана нет)."""
        if robot is None:
            return None
        place = robot.x, robot.y
        self.track, plan = fl.step(self.track, frames, place, robot.yaw, self.stop_m, obstacles, now)
        if plan is None:
            return None
        self.goals[plan.option] += 1
        return Pose2D(*plan.goal, plan.heading)

    def lost(self, now: float) -> bool:
        return fl.lost(self.track, now)

    def no_way(self, now: float) -> bool:
        return fl.no_way(self.track, now)

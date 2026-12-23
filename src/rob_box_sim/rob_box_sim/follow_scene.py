"""Слежение за человеком без нейросети (#6080): сцены, что видит камера и куда тул ``follow_person`` шлёт цель.

Кого и куда - шаг самого тула (``rob_box_mcp_tools.core.follow.step``): кадры камеры и точки лидара. Вместо OAK-D и
YOLO - геометрия: точка на ближней к камере стороне человека, если он в поле зрения, не дальше CAMERA_RANGE_M и не за
стеной.

Чего здесь нет: шума глубины, пропусков детектора и ложных людей - отставание на роботе будет не меньше. Стены мира
ниже человека, но считаются стенами до потолка: через них его не видно. Ошибка локализации в точке человека есть.
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import yaml
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl

from rob_box_sim.geometry2d import Box, Point, Pose2D, signed_distance, wrap_angle
from rob_box_sim.walking_person import PERSON_RADIUS_M

# OAK-D в base_footprint и её поле зрения - из rob_box.xacro (сверяет tests/unit/sim/test_sim_follow_scene.py).
CAMERA = Pose2D(-0.1079, -0.0002)
CAMERA_Z = 0.571
CAMERA_HALF_FOV = 1.2165 / 2.0
CAMERA_RANGE_M = 8.0
# Наблюдений человека на роботе - 2 в секунду (стенд HIL 16.12.2026, core/follow.py). Задержка от кадра до точки -
# допущение: OAK-D, YOLO на Hailo, сеть между платами.
FRAME_PERIOD_S = 0.5
LATENCY_S = 0.3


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
    if math.hypot(dx, dy) > CAMERA_RANGE_M or abs(wrap_angle(math.atan2(dy, dx) - eye.yaw)) > CAMERA_HALF_FOV:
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
    """Кадры камеры: точки человека в карте, доступные тулу через ``latency_s`` после кадра."""

    def __init__(self, boxes: Sequence[Box], latency_s: float = LATENCY_S):
        self.boxes = boxes
        self.latency_s = latency_s
        self.shots = 0
        self.seen = 0
        self._ready: list[tuple[float, fl.Candidate]] = []

    def shoot(self, now: float, truth: Pose2D, estimate: Pose2D | None, person: Point) -> None:
        """Кадр: видно ли человека - по истинной позе, точка в карте - по позе, которую знает робот."""
        self.shots += 1
        if estimate is None or not visible(truth, person, self.boxes):
            return
        self.seen += 1
        point = estimate.compose(truth.inverse().compose(Pose2D(*surface_point(truth, person))))
        self._ready.append((now + self.latency_s, fl.Candidate((point.x, point.y), now)))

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

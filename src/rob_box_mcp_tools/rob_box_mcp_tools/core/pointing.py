"""Куда показывает рука (#7602): поза с глубиной суставов → луч от глаз через палец, в осях робота.

Показывая, человек ставит кончик пальца на прямую от глаз к месту, - поэтому луч идёт от глаз, а не от плеча. Кисть модель видит, палец -
нет: он дальше по той же руке. На стенде с шумом стереокамеры у девяти из десяти показавших направление вышло не дальше 6° от настоящего
(``docs/research/2027-01-01-go-there.md``).

Показывает - это рука прямая, поднята от бедра и не к потолку, и держится: три кадра подряд в одну сторону. Ни ROS, ни процессов.
"""

from __future__ import annotations

import math
from typing import Any, Callable, List, NamedTuple, Optional, Sequence, Tuple

from rob_box_nav_common.people_pose import JOINTS, Camera, Person, PoseFrame
from rob_box_nav_common.tf_lookup import RigidTransform

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]

#: Пол ниже ``base_link`` на столько, м (``rob_box.xacro``).
FLOOR_Z = -0.085
#: Сустав видно, если модель уверена в нём хотя бы настолько; у лица - строже.
SEEN, FACE_SEEN = 0.35, 0.5
#: Палец дальше кисти: на такую долю руки от плеча до кисти.
FINGER = 0.325
#: От плеча до кисти, м: у ребёнка - 0,3, у взрослого - 0,6; иначе глубина обманула.
ARM_M = (0.25, 0.80)
#: Прямая рука: от плеча до кисти - не меньше такой доли пути через локоть и не меньше такой доли тела от плеч до таза.
STRAIGHT, LONG = 0.92, 0.75
#: Поднята от бедра хотя бы на столько и к потолку не больше, градусы.
RAISED, STEEPEST = 40.0, 40.0
#: Себе под ноги не показывают: луч упирается в пол не ближе, м.
FEET_M = 0.8
#: Лица не видно - глаза над плечами и перед ними на столько тел от плеч до таза.
ABOVE, AHEAD = 0.44, 0.17
#: Человек обрезан верхом кадра, если рамка начинается не ниже, пикселей.
EDGE_PX = 4.0
#: Держится: столько кадров подряд, расходятся не больше, градусы, и между кадрами проходит не больше, с.
FRAMES, STEADY, GAP_S = 3, 12.0, 0.7
#: Тот же человек: за кадр сдвигается не дальше такой доли своего роста.
STEP = 0.6

_FACE = ("nose", "left_eye", "right_eye", "left_ear", "right_ear")


class Shown(NamedTuple):
    """Луч руки: ``eyes`` - откуда, м, ``line`` - куда, длина единица. Оси робота: вперёд, влево, вверх от ``base_link``."""

    eyes: Vec3
    line: Vec3

    @property
    def side(self) -> float:
        """Направление по полу, рад: 0 - вперёд от робота, плюс - влево."""
        return math.atan2(self.line[1], self.line[0])

    @property
    def floor_m(self) -> float:
        """Сколько метров по полу от человека до места, где луч упирается в пол; выше горизонта - бесконечность."""
        across = math.hypot(self.line[0], self.line[1])
        return (self.eyes[2] - FLOOR_Z) * across / -self.line[2] if self.line[2] < -1e-3 else math.inf


class PointWatch:
    """Кадр за кадром: показывает ли кто-нибудь рукой.

    Не показывает - почему: ``people`` - сколько людей видел, ``deep`` - знал ли, как далеко до них, ``close`` - стоит ли ближний так близко,
    что голова и рука выше кадра.
    """

    def __init__(self) -> None:
        self._held: List[Tuple[float, Person, Shown]] = []
        self.people = 0
        self.deep = False
        self.close = False

    def see(self, frame: PoseFrame) -> Optional[Shown]:
        """Куда показывают, если рука держится уже :data:`FRAMES` кадров; нет - ``None``."""
        self.people = max(self.people, len(frame.people))
        self.deep = self.deep or any(person.deep for person in frame.people)
        self.close = bool(frame.people) and max(frame.people, key=_tall).box[1] <= EDGE_PX
        pointing = [(person, shown) for person in frame.people for shown in rays(frame.camera, person)]
        if not pointing:
            return None
        person, shown = max(pointing, key=lambda one: _tall(one[0]))  # ближний к роботу
        if self._held:
            stamp, before, last = self._held[-1]
            if frame.stamp - stamp > GAP_S or not _same(before, person) or _apart(last.line, shown.line) > STEADY:
                self._held = []
        self._held.append((frame.stamp, person, shown))
        recent = [one for _stamp, _person, one in self._held[-FRAMES:]]
        return steady(recent) if len(recent) == FRAMES else None


def steady(rays_seen: Sequence[Shown]) -> Shown:
    """Один луч из нескольких - их среднее: дальше :data:`STEADY` друг от друга они не бывают."""
    eyes, line = (tuple(sum(values) / len(values) for values in zip(*vectors)) for vectors in zip(*rays_seen))
    return Shown(eyes, _unit(line))


def rays(camera: Optional[Camera], person: Person) -> List[Shown]:
    """Куда показывает каждая его рука; опущена, согнута или глубины нет - её тут нет."""
    if camera is None or camera.mount is None or not person.deep:
        return []
    at = _places(camera, person)
    shoulders, hips = (_between(at(f"left_{joint}"), at(f"right_{joint}")) for joint in ("shoulder", "hip"))
    body = _length(_minus(shoulders, hips)) if shoulders and hips else 0.0
    eyes = _eyes(person, at, body)
    found = []
    for side in ("left", "right"):
        arm = [at(f"{side}_{joint}") for joint in ("shoulder", "elbow", "wrist")]
        if eyes and all(arm) and _raised(*arm, body):
            finger = tuple(end + FINGER * (end - start) for start, end in zip(arm[0], arm[2]))
            found.append(Shown(eyes, _unit(_minus(finger, eyes))))
    return [shown for shown in found if shown.floor_m >= FEET_M]


def _places(camera: Camera, person: Person) -> Callable[..., Optional[Vec3]]:
    """Где какой сустав в осях робота; не видно его или неизвестно, как далеко, - ``None``."""
    robot = RigidTransform(translation=camera.mount[:3], rotation=camera.mount[3:])

    def at(joint: str, least: float = SEEN) -> Optional[Vec3]:
        number = JOINTS.index(joint)
        (x, y, sure), deep = person.points[number], person.deep[number]
        if sure < least or deep is None:
            return None
        return robot.apply(((x - camera.cx) * deep / camera.fx, (y - camera.cy) * deep / camera.fy, deep))

    return at


def _eyes(person: Person, at: Callable[..., Optional[Vec3]], body: float) -> Optional[Vec3]:
    """Откуда он смотрит. В полутора метрах от робота голова взрослого уже выше кадра, а рука ещё видна: тогда глаза - над плечами."""
    if max(person.joint(name)[2] for name in _FACE) >= FACE_SEEN:
        return _between(at("left_eye", 0.0), at("right_eye", 0.0))  # не видно самих глаз - модель всё равно говорит, где они
    left, right = at("left_shoulder"), at("right_shoulder")
    if left is None or right is None or not body:
        return None
    front = _unit((left[1] - right[1], right[0] - left[0], 0.0))
    middle = _between(left, right)
    return middle[0] + AHEAD * body * front[0], middle[1] + AHEAD * body * front[1], middle[2] + ABOVE * body


def _raised(shoulder: Vec3, elbow: Vec3, wrist: Vec3, body: float) -> bool:
    """Рука прямая, не висит и не поднята к потолку. ``body`` - от плеч до таза, м."""
    arm = _minus(wrist, shoulder)
    length = _length(arm)
    if not max(ARM_M[0], LONG * body) <= length <= ARM_M[1]:
        return False
    above = math.degrees(math.asin(max(-1.0, min(1.0, arm[2] / length))))
    bent = length < STRAIGHT * (_length(_minus(elbow, shoulder)) + _length(_minus(wrist, elbow)))
    return not bent and RAISED - 90.0 <= above <= STEEPEST


def _between(*points: Optional[Vec3]) -> Optional[Vec3]:
    """Середина тех, что видно."""
    known = [point for point in points if point is not None]
    return tuple(sum(values) / len(known) for values in zip(*known)) if known else None


def _same(one: Person, other: Person) -> bool:
    middles = [((box[0] + box[2]) / 2, (box[1] + box[3]) / 2) for box in (one.box, other.box)]
    return math.dist(*middles) <= STEP * _tall(one)


def _tall(person: Person) -> float:
    return person.box[3] - person.box[1]


def _apart(one: Vec3, other: Vec3) -> float:
    """Угол между направлениями, градусы."""
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(a * b for a, b in zip(one, other))))))


def _minus(one: Any, other: Any) -> Any:
    return tuple(a - b for a, b in zip(one, other))


def _length(vector: Sequence[float]) -> float:
    return math.sqrt(sum(value * value for value in vector))


def _unit(vector: Any) -> Vec3:
    size = _length(vector) or 1.0
    return tuple(value / size for value in vector)


__all__ = ["FRAMES", "FLOOR_Z", "PointWatch", "Shown", "Vec2", "rays", "steady"]

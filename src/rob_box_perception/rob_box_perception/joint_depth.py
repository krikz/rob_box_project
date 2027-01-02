"""Расстояние до суставов: точки позы и глубина того же кадра (#7602).

Глубина стереокамеры шумит пятнами и рвётся по краям, а рука тоньше такого пятна: одна точка у кисти — это часто стена за
ней. Поэтому руку меряем вдоль всей: двенадцать мест от плеча до кисти, в каждом — ближняя треть окна, а потом прямая:
обратная глубина вдоль прямой линейна. Рука согнута — две прямых, до локтя и после. Остальные суставы — каждый по своему окну.

Камера видит кожу, а сустав за ней: расстояние — до сустава (:data:`SKIN`). У головы — до глаз: смотрит на камеру —
они на виду, стоит боком — за виском, спиной — за затылком. Чистый модуль: numpy, без ROS.
"""

from __future__ import annotations

import math
from itertools import combinations
from typing import Any, Dict, List, Optional, Sequence, Tuple

from rob_box_nav_common.people_pose import JOINTS, Person

#: Сустав видно, если модель уверена в нём хотя бы настолько.
SEEN = 0.35
#: Половина окна, м на теле человека, и меньше скольких пикселей оно не бывает.
FACE_M, BODY_M, ARM_M, LEAST_PX = 0.03, 0.04, 0.02, 2.0
#: От кожи до сустава, м.
SKIN: Dict[str, float] = {"body": 0.10, "limb": 0.04}
#: Между ушами, м: боком они сходятся, со спины меняются местами. На сколько глаза дальше кожи, которую видно, когда стоит боком, м; со
#: спины — вдвое. И насколько лицо бывает ближе или дальше тела, м: иначе это стена за ним.
EARS_M, TEMPLE_M, NECK_M = 0.16, 0.06, 0.45
#: Какая доля окна — уже предмет, а не стена за ним: у руки и ног — ближняя треть, у лица и тела — середина.
NEAR_SHARE, MIDDLE_SHARE = 0.3, 0.5
#: Меньше такой доли окна с глубиной — не меряем.
LEAST_KNOWN = 0.2
#: Мест вдоль руки, с какой доли от плеча (у самого плеча — ещё тело) и меньше скольких прямая не строится.
PLACES, FROM_SHOULDER, FEWEST = 12, 0.15, 5
#: Рука прямая: излом у локтя в кадре не больше, градусы.
STRAIGHT = 25.0
#: Рука вытянута прямо к камере: в кадре она короче, м, и меряем одну кисть. И дальше от тела, чем на руку, она не бывает, м.
SHORT_M, REACH_M = 0.25, 0.85
#: Ближе и дальше глубине не верим, м.
NEAREST_M, FARTHEST_M = 0.3, 12.0

_FACE = ("nose", "left_eye", "right_eye", "left_ear", "right_ear")
_BODY = ("left_shoulder", "right_shoulder", "left_hip", "right_hip")
_LEGS = ("left_knee", "right_knee", "left_ankle", "right_ankle")

Point = Tuple[float, float]


def joint_depths(depth_mm: Any, person: Person, focal: float) -> Tuple[Optional[float], ...]:
    """По числу на сустав: метры вдоль оси камеры; не видно или глубины там нет — ``None``. ``focal`` — фокус в пикселях."""
    seen = {name: (x, y) for name, (x, y, sure) in zip(JOINTS, person.points) if sure >= SEEN}
    body = [_window(depth_mm, seen[name], 6.0, MIDDLE_SHARE) for name in _BODY if name in seen]
    known = [value for value in body if value is not None]
    if not known:
        return (None,) * len(JOINTS)
    torso = sorted(known)[len(known) // 2]
    scale = focal / torso  # пикселей в метре там, где он стоит
    found: Dict[str, Optional[float]] = {}
    for names, half, share, skin in ((_BODY, BODY_M, MIDDLE_SHARE, "body"), (_LEGS, BODY_M, NEAR_SHARE, "limb")):
        for name in names:
            if name in seen:
                found[name] = _past(_window(depth_mm, seen[name], half * scale, share), skin)
    if any(name in seen for name in _FACE):
        found.update(dict.fromkeys(_FACE, _eyes(depth_mm, seen, scale, torso) + _turned(person, scale)))
    for side in ("left", "right"):
        found.update(_arm(depth_mm, seen, side, scale, torso))
    return tuple(found.get(name) for name in JOINTS)


def _eyes(depth_mm: Any, seen: Dict[str, Point], scale: float, torso: float) -> float:
    """Расстояние до той стороны головы, которую видно; одна стена в окнах — как до тела."""
    face = [_window(depth_mm, seen[name], FACE_M * scale, MIDDLE_SHARE) for name in _FACE if name in seen]
    known = sorted(value for value in face if value is not None and abs(value - torso) <= NECK_M)
    return known[len(known) // 2] if known else torso


def _turned(person: Person, scale: float) -> float:
    """На сколько глаза дальше неё: ноль — смотрит на камеру."""
    apart = (person.joint("left_ear")[0] - person.joint("right_ear")[0]) / scale / EARS_M
    return TEMPLE_M * (1.0 - max(-1.0, min(1.0, apart)))


def _arm(depth_mm: Any, seen: Dict[str, Point], side: str, scale: float, torso: float) -> Dict[str, Optional[float]]:
    """Плечо, локоть и кисть одной руки."""
    names = [f"{side}_{joint}" for joint in ("shoulder", "elbow", "wrist")]
    if any(name not in seen for name in names):
        return {}
    arm = [seen[name] for name in names]
    half = max(LEAST_PX, ARM_M * scale)
    short = max(math.dist(*ends) for ends in combinations(arm, 2)) < SHORT_M * scale
    found = _fist(depth_mm, arm[2], half, torso) if short else _along(depth_mm, arm, half, torso)
    return {} if found is None else dict(zip(names, found))


def _fist(depth_mm: Any, wrist: Point, half: float, torso: float) -> Optional[Tuple[Optional[float], ...]]:
    """Рука вытянута к камере: в кадре от неё один кулак, а локоть — на полпути до него."""
    hand = _window(depth_mm, wrist, half, NEAR_SHARE)
    if hand is None or abs(hand - torso) > REACH_M:
        return None
    return _past(torso, "body"), _past((torso + hand) / 2, "limb"), _past(hand, "limb")


def _along(depth_mm: Any, arm: Sequence[Point], half: float, torso: float) -> Optional[Tuple[Optional[float], ...]]:
    """Рука видна вся: прямая вдоль неё, а у согнутой — две, до локтя и после."""
    shoulder, elbow, wrist = arm
    near = (torso - REACH_M, torso + REACH_M)
    if _bend(shoulder, elbow, wrist) <= STRAIGHT:
        whole = _line(depth_mm, shoulder, wrist, half, FROM_SHOULDER, PLACES, near)
        part = math.dist(shoulder, elbow) / math.dist(shoulder, wrist)
        ends = None if whole is None else (whole[0], whole[0] + (whole[1] - whole[0]) * min(1.0, part), whole[1])
    else:
        upper = _line(depth_mm, shoulder, elbow, half, 2 * FROM_SHOULDER, PLACES // 2, near)
        lower = _line(depth_mm, elbow, wrist, half, 0.0, PLACES // 2, near)
        ends = None if upper is None or lower is None else (upper[0], (upper[1] + lower[0]) / 2, lower[1])
    if ends is None or min(ends) <= 1.0 / FARTHEST_M:
        return None
    return tuple(_past(1.0 / inverse, "limb") for inverse in ends)


def _line(
    depth_mm: Any, start: Point, end: Point, half: float, first: float, places: int, near: Tuple[float, float]
) -> Optional[Tuple[float, float]]:
    """Обратная глубина в начале и в конце отрезка — медиана наклонов, и выброс её не сдвинет."""
    found: List[Tuple[float, float]] = []
    for number in range(places):
        share = first + (1.0 - first) * number / (places - 1)
        at = (start[0] + (end[0] - start[0]) * share, start[1] + (end[1] - start[1]) * share)
        deep = _window(depth_mm, at, half, NEAR_SHARE)
        if deep is not None and near[0] <= deep <= near[1]:
            found.append((share, 1.0 / deep))
    if len(found) < min(FEWEST, places):
        return None
    slopes = [(b[1] - a[1]) / (b[0] - a[0]) for index, a in enumerate(found) for b in found[index + 1 :]]
    slope = _middle(slopes)
    shift = _middle([value - slope * share for share, value in found])
    return shift, shift + slope


def _window(depth_mm: Any, at: Point, half: float, share: float) -> Optional[float]:
    """Глубина в окне вокруг точки, м: ``share`` — какая доля окна ближе. За краем кадра или почти без глубины — ``None``."""
    high, wide = depth_mm.shape[:2]
    left, right = max(0, int(at[0] - half)), min(wide, int(at[0] + half) + 1)
    top, bottom = max(0, int(at[1] - half)), min(high, int(at[1] + half) + 1)
    if right <= left or bottom <= top:
        return None
    window = depth_mm[top:bottom, left:right].ravel() / 1000.0
    known = window[(window >= NEAREST_M) & (window <= FARTHEST_M)]
    if len(known) < LEAST_KNOWN * len(window):
        return None
    known.sort()
    return float(known[int(share * (len(known) - 1))])


def _past(skin: Optional[float], part: str) -> Optional[float]:
    return None if skin is None else skin + SKIN[part]


def _bend(shoulder: Point, elbow: Point, wrist: Point) -> float:
    """Излом у локтя в кадре, градусы: 0 — прямая рука."""
    upper = math.atan2(elbow[1] - shoulder[1], elbow[0] - shoulder[0])
    lower = math.atan2(wrist[1] - elbow[1], wrist[0] - elbow[0])
    return abs(math.degrees(math.remainder(lower - upper, 2 * math.pi)))


def _middle(values: Sequence[float]) -> float:
    ranked = sorted(values)
    half = len(ranked) // 2
    return ranked[half] if len(ranked) % 2 else (ranked[half - 1] + ranked[half]) / 2

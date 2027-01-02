"""Куда показывает рука (``core.pointing``, #7602): луч от глаз через палец по позе с глубиной.

Человек - точки в метрах в осях робота, камера - как у робота: 0,44 м над ``base_link`` и 15° вверх. Глубина здесь точная; с шумом
стереокамеры - ``docs/research/2027-01-01-go-there.md``.
"""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from rob_box_mcp_tools.core import pointing
from rob_box_nav_common.people_pose import JOINTS, Camera, Person, PoseFrame
from rob_box_nav_common.tf_lookup import RigidTransform

pytestmark = pytest.mark.unit

TILT = math.radians(15.0)
#: Оси снимка (вправо, вниз, вперёд) в осях корпуса (вперёд, влево, вверх), камера смотрит на 15° вверх.
TURN = (0.4304593, -0.4304593, 0.5609855, -0.5609855)
MOUNT = (-0.108, 0.0, 0.441, *TURN)
LENS = Camera(919.0, 919.0, 640.0, 360.0, up=(0.0, -math.cos(TILT), math.sin(TILT)), mount=MOUNT)
WIDE, HIGH = 1280, 720
FACE = ("nose", "left_eye", "right_eye", "left_ear", "right_ear")


def pixel(point):
    """Точка в осях робота - в кадр: столбец, строка и глубина вдоль оси камеры."""
    ahead, left, up = (value - shift for value, shift in zip(point, MOUNT[:3]))
    deep = ahead * math.cos(TILT) + up * math.sin(TILT)
    down = ahead * math.sin(TILT) - up * math.cos(TILT)
    return 640.0 - 919.0 * left / deep, 360.0 + 919.0 * down / deep, deep


def person(at, target, height=1.75, reach=0.96, arm="right", hang=False, bent=0.0, hidden=(), deep=True):
    """Стоит в ``at`` и показывает на ``target`` (вперёд, влево, вверх от ``base_link``): палец - на прямой от глаз."""
    x, y = at
    floor = pointing.FLOOR_Z
    gaze = math.atan2(target[1] - y, target[0] - x)
    ahead, left = (math.cos(gaze), math.sin(gaze)), (-math.sin(gaze), math.cos(gaze))
    side = 1.0 if arm == "left" else -1.0
    eyes = (x + 0.08 * ahead[0], y + 0.08 * ahead[1], floor + 0.936 * height)

    def joint(aside, tall, forward=0.0):
        return (x + aside * left[0] + forward * ahead[0], y + aside * left[1] + forward * ahead[1], floor + tall * height)

    shoulder = joint(side * 0.105 * height, 0.82)
    line = tuple(t - e for t, e in zip(target, eyes))
    size = math.sqrt(sum(v * v for v in line))
    line = tuple(v / size for v in line)
    shift = tuple(e - s for e, s in zip(eyes, shoulder))
    half = sum(a * b for a, b in zip(line, shift))
    length = reach * 0.44 * height
    along = -half + math.sqrt(half * half - (sum(v * v for v in shift) - length * length))
    finger = (shoulder[0], shoulder[1], shoulder[2] - length) if hang else tuple(e + along * v for e, v in zip(eyes, line))

    def on_arm(share, drop=0.0):
        return tuple(s + (f - s) * share - (drop if axis == 2 else 0.0) for axis, (s, f) in enumerate(zip(shoulder, finger)))

    other = "left" if arm == "right" else "right"
    places = {
        "nose": eyes, "left_eye": eyes, "right_eye": eyes, "left_ear": eyes, "right_ear": eyes,
        f"{arm}_shoulder": shoulder, f"{arm}_elbow": on_arm(0.186 / 0.44, bent), f"{arm}_wrist": on_arm(0.332 / 0.44),
        f"{other}_shoulder": joint(-side * 0.105 * height, 0.82), f"{other}_elbow": joint(-side * 0.11 * height, 0.63),
        f"{other}_wrist": joint(-side * 0.11 * height, 0.49),
    }
    for name, tall in (("hip", 0.53), ("knee", 0.28), ("ankle", 0.045)):
        places.update({f"left_{name}": joint(0.05 * height, tall), f"right_{name}": joint(-0.05 * height, tall)})
    seen = [pixel(places[name]) for name in JOINTS]
    points = tuple((px, py, 0.1 if name in hidden else 0.9) for name, (px, py, _deep) in zip(JOINTS, seen))
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    depths = tuple(None if name in hidden else far for name, (_x, _y, far) in zip(JOINTS, seen)) if deep else ()
    return Person(0.9, (min(xs), max(0.0, min(ys)), max(xs), min(HIGH, max(ys))), points, depths)


def frame(now, *people, camera=LENS):
    return PoseFrame(stamp=now, width=WIDE, height=HIGH, camera=camera, people=tuple(people))


def watched(*scenes, step=0.2):
    watch = pointing.PointWatch()
    return [watch.see(frame(number * step, *people)) for number, people in enumerate(scenes)], watch


def on_floor(x, y):
    return (x, y, pointing.FLOOR_Z)


def test_the_mount_is_the_camera_of_the_robot():
    """Ось камеры - вперёд и на 15° вверх."""
    ahead = RigidTransform(MOUNT[:3], MOUNT[3:]).apply((0.0, 0.0, 1.0))
    assert ahead == pytest.approx((MOUNT[0] + math.cos(TILT), 0.0, MOUNT[2] + math.sin(TILT)), abs=1e-4)


@pytest.mark.parametrize("target", [(1.5, 2.0), (3.0, -2.5), (0.5, 0.8), (-1.0, -1.5), (4.5, 1.5)])
@pytest.mark.parametrize("arm", ["left", "right"])
def test_the_ray_goes_where_the_finger_shows(target, arm):
    """Куда ни показал бы человек в трёх метрах от робота - за робота, вбок, себе под ноги, - луч упирается в то же место."""
    at = (3.0, 0.3)
    [shown] = pointing.rays(LENS, person(at, on_floor(*target), arm=arm))
    place = (shown.eyes[0] + shown.floor_m * math.cos(shown.side), shown.eyes[1] + shown.floor_m * math.sin(shown.side))
    assert math.dist(place, target) < 0.25 + 0.03 * math.dist(at, target)


def test_a_child_points_too():
    [shown] = pointing.rays(LENS, person((2.0, 0.0), on_floor(1.5, 1.2), height=1.15))
    assert math.degrees(shown.side) == pytest.approx(math.degrees(math.atan2(1.2, -0.5)), abs=4)


def test_from_behind_the_ears_are_enough():
    """Стоит к роботу затылком и показывает вперёд: глаз и носа не видно, а где они - модель говорит всё равно."""
    someone = person((2.0, 0.0), on_floor(4.5, 1.0), hidden=("nose", "left_eye", "right_eye"))
    deep = tuple(far if name != "nose" else None for name, far in zip(JOINTS, person((2.0, 0.0), on_floor(4.5, 1.0)).deep))
    [shown] = pointing.rays(LENS, replace(someone, deep=deep))
    assert math.degrees(shown.side) == pytest.approx(math.degrees(math.atan2(1.0, 2.5)), abs=4)


@pytest.mark.parametrize("target", [(1.0, 2.5), (-1.0, -2.0), (4.0, 1.5)])
def test_the_head_is_above_the_frame(target):
    """В полутора метрах от робота лица взрослого в кадре нет: глаза - над плечами."""
    at = (1.3, 0.0)
    [shown] = pointing.rays(LENS, person(at, on_floor(*target), hidden=FACE))
    assert math.degrees(shown.side) == pytest.approx(math.degrees(math.atan2(target[1], target[0] - at[0])), abs=5)


def test_at_a_wall_lamp_there_is_no_floor():
    [shown] = pointing.rays(LENS, person((3.0, 0.0), (3.0, 3.0, 1.9)))
    assert shown.floor_m == math.inf and math.degrees(shown.side) == pytest.approx(90.0, abs=4)


@pytest.mark.parametrize(
    "someone",
    [
        person((3.0, 0.0), on_floor(1.0, 2.0), hang=True),
        person((3.0, 0.0), on_floor(1.0, 2.0), bent=0.25),
        person((3.0, 0.0), (3.0, 0.3, 4.0)),
        person((3.0, 0.0), on_floor(1.0, 2.0), hidden=("right_wrist",)),
        person((3.0, 0.0), on_floor(1.0, 2.0), hidden=(*FACE, "left_shoulder")),
        person((3.0, 0.0), on_floor(2.6, 0.3)),
        person((3.0, 0.0), on_floor(1.0, 2.0), deep=False),
    ],
    ids=["рука висит", "рука согнута", "рука вверх - знак", "кисти не видно", "ни лица, ни второго плеча", "себе под ноги", "глубины нет"],
)
def test_who_does_not_point(someone):
    assert pointing.rays(LENS, someone) == []


def test_the_camera_that_does_not_say_how_it_stands():
    bare = Camera(919.0, 919.0, 640.0, 360.0, up=LENS.up)
    assert pointing.rays(bare, person((3.0, 0.0), on_floor(1.0, 2.0))) == [] and pointing.rays(None, person((3.0, 0.0), on_floor(1.0, 2.0))) == []


def test_three_frames_in_one_direction():
    there, other = person((3.0, 0.0), on_floor(1.5, 2.0)), person((3.0, 0.0), on_floor(1.5, -2.0))
    answers, _ = watched((there,), (there,), (there,))
    assert answers[:2] == [None, None] and math.degrees(answers[2].side) == pytest.approx(127, abs=4)
    answers, _ = watched((there,), (there,), (other,), (other,), (other,))
    assert answers[:4] == [None] * 4 and answers[4].side < 0, "повёл рукой - считаем заново"


def test_the_nearest_of_those_who_point():
    far, near = person((4.5, -1.5), on_floor(4.5, 2.0)), person((2.5, 0.8), on_floor(2.0, -2.0))
    answers, _ = watched(*[(far, near)] * 3)
    assert answers[2].side < 0


def test_why_it_saw_nothing():
    """Никого, рука без глубины, рука опущена - робот объяснит каждое по-своему."""
    _, nobody = watched((), ())
    _, flat = watched((person((3.0, 0.0), on_floor(1.0, 2.0), deep=False),))
    _, idle = watched((person((3.0, 0.0), on_floor(1.0, 2.0), hang=True),))
    assert [(watch.people, watch.deep) for watch in (nobody, flat, idle)] == [(0, False), (1, False), (1, True)]
    _, near = watched((person((1.0, 0.0), on_floor(1.0, 2.0), hang=True), person((4.0, 1.0), on_floor(1.0, 2.0), hang=True)))
    assert (idle.close, near.close) == (False, True), "ближний стоит вплотную: головы в кадре нет"

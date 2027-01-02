"""Рука выше головы (``hand_up``, #7602): кто зовёт робота, а кто тянется к полке.

Человек - точки в метрах, камера - как у робота: 0,54 м от пола и 15° вверх. На настоящих людях - ``docs/research/2027-01-01-hand-up.md``.
"""

from __future__ import annotations

import math

import pytest

from rob_box_nav_common import hand_up
from rob_box_nav_common.people_pose import JOINTS, Camera, Person, PoseFrame

TILT = math.radians(15.0)
LENS = Camera(919.0, 919.0, 640.0, 360.0, up=(0.0, -math.cos(TILT), math.sin(TILT)))
CAMERA_M, WIDE, HIGH = 0.54, 1280, 720
#: Высоты и плечи человека ростом 1: суставы - доли роста, кисть - сколько её выше плеч.
TALL = {"nose": 0.925, "eye": 0.94, "ear": 0.93, "shoulder": 0.82, "hip": 0.53, "knee": 0.28, "ankle": 0.045}
DOWN, AT_FACE, UP = -0.33, 0.12, 0.30


def pixel(across, tall, away):
    """Точка мира в кадр: вправо, вверх от пола и вперёд от камеры, м."""
    up = tall - CAMERA_M
    deep = away * math.cos(TILT) + up * math.sin(TILT)
    return LENS.cx + LENS.fx * across / deep, LENS.cy + LENS.fy * (away * math.sin(TILT) - up * math.cos(TILT)) / deep


def person(right=DOWN, left=DOWN, height=1.75, away=3.0, aside=0.0, back=False, hidden=()):
    """Стоит в ``away`` метрах, кисти - на столько ростов выше плеч; ``back`` - спиной: лица не видно."""
    points = []
    for joint in JOINTS:
        side, _, name = joint.rpartition("_")
        half = {"left": 0.1, "right": -0.1}.get(side, 0.0) * height
        if name in ("wrist", "elbow"):
            hand = {"left": left, "right": right}[side]
            tall, half = TALL["shoulder"] + hand * (1.0 if name == "wrist" else 0.5), half * 1.3
        else:
            tall = TALL[name]
        x, y = pixel(aside + half, tall * height, away)
        unseen = back and name in ("nose", "eye", "ear") or name in hidden or not (0 <= x <= WIDE and 0 <= y <= HIGH)
        points.append((x, y, 0.1 if unseen else 0.9))
    xs, ys = [x for x, _, _ in points], [min(HIGH, max(0.0, y)) for _, y, _ in points]
    return Person(0.9, (min(xs), min(ys), max(xs), max(ys)), tuple(points))


def frame(now, *people, camera=LENS):
    return PoseFrame(stamp=now, width=WIDE, height=HIGH, camera=camera, people=tuple(people))


def shown(*scenes, step=0.2):
    """Что скажет наблюдатель: сцена за сценой, по кадру каждые ``step`` секунд."""
    watch = hand_up.HandWatch()
    return [watch.see(frame(number * step, *people)) for number, people in enumerate(scenes)]


@pytest.mark.parametrize("height", [1.2, 1.75, 1.9])
@pytest.mark.parametrize("away", [3.0, 4.5])
def test_a_hand_above_the_head_is_seen_whoever_raised_it(height, away):
    scene = frame(0.0, person(right=UP, height=height, away=away))
    assert hand_up.is_up(scene, scene.people[0])


@pytest.mark.parametrize("height, near, far", [(1.75, 1.6, 2.3), (1.2, 1.0, 1.4)])
def test_from_two_metres_and_not_closer(height, near, far):
    """Ближе рука взрослого выше кадра; ребёнка видно почти с метра."""
    for away, sees in ((near, False), (far, True)):
        scene = frame(0.0, person(left=UP, height=height, away=away))
        assert hand_up.is_up(scene, scene.people[0]) is sees, away


@pytest.mark.parametrize(
    "someone",
    [
        person(),
        person(right=AT_FACE),  # машет у лица, пьёт, говорит по телефону
        person(right=UP, back=True),  # тянется к полке спиной к роботу
        person(right=UP, hidden=("wrist",)),
        person(right=UP, hidden=("shoulder",)),
    ],
    ids=["руки внизу", "рука у лица", "спиной", "кисти не видно", "плеч не видно"],
)
def test_what_is_not_a_sign(someone):
    scene = frame(0.0, someone)
    assert not hand_up.is_up(scene, someone)


def test_he_who_lies_does_not_call():
    """Лежит, закинув руку: повернём стоящего на бок."""
    stands = person(right=UP)
    points = tuple((640 + (y - 360), 360 + (x - 640) * 0.2 - (y - 360) * 0.2, sure) for x, y, sure in stands.points)
    lies = Person(0.9, stands.box, points)
    assert not hand_up.is_up(frame(0.0, lies), lies)


def test_without_hips_he_sits_at_the_table():
    sits = person(right=UP, hidden=("hip", "knee", "ankle"))
    assert hand_up.is_up(frame(0.0, sits), sits)


def test_the_camera_that_has_not_spoken_yet():
    someone = person(right=UP)
    assert not hand_up.is_up(frame(0.0, someone, camera=None), someone)


def test_one_frame_is_not_a_sign():
    up, down = (person(right=UP),), (person(),)
    assert shown(up, up, down, down, up, down) == [None] * 6
    held = shown(*[up] * 6)
    assert held[:4] == [None] * 4 and held[4] == held[5] == up[0], "держит 0,8 секунды"


def test_a_lost_frame_does_not_lower_the_hand():
    up = (person(right=UP),)
    assert shown(up, up, (), up, up)[-1] is not None
    assert shown(up, up, (), (), (), up, up)[-1] is None, "не было полсекунды - рука новая"


def test_hands_of_two_people_are_not_one_hand():
    """Один опустил, другой поднял: порознь никто не держал."""
    one, other = person(right=UP, aside=-1.0), person(right=UP, aside=1.0)
    assert shown((one,), (one,), (one,), (other,), (other,), (other,)) == [None] * 6


def test_the_nearer_of_two_is_called():
    far, near = person(right=UP, aside=-1.0, away=4.5), person(left=UP, aside=0.6, away=2.6)
    assert shown(*[(far, near)] * 5)[-1] == near


def test_where_he_is_in_the_frame():
    places = [hand_up.place(frame(0.0), person(aside=aside)) for aside in (-1.2, 0.0, 1.2)]
    assert places[0] == pytest.approx(-places[2], abs=0.01) and places[0] < -0.4 and places[1] == pytest.approx(0.0, abs=0.01)

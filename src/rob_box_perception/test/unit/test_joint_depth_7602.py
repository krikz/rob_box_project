"""Расстояние до суставов по глубине кадра (``joint_depth``, #7602): рука тоньше пятна шума, и меряем её вдоль всей.

Глубина рисованная: тело и руки - плоские полосы перед стеной. Шум и дыры - как у стереокамеры, только грубее.
"""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_nav_common.people_pose import JOINTS, Person
from rob_box_perception.joint_depth import SKIN, TEMPLE_M, joint_depths

FOCAL, BODY_M, WALL_M = 919.0, 3.0, 5.0
SPOTS = {
    "nose": (640, 180), "left_eye": (650, 172), "right_eye": (630, 172), "left_ear": (660, 176), "right_ear": (620, 176),
    "left_shoulder": (690, 260), "right_shoulder": (590, 260), "left_elbow": (775, 290), "right_elbow": (580, 350),
    "left_wrist": (850, 316), "right_wrist": (575, 440), "left_hip": (670, 430), "right_hip": (610, 430),
    "left_knee": (670, 560), "right_knee": (610, 560), "left_ankle": (670, 690), "right_ankle": (610, 690),
}


def person(spots=SPOTS, hidden=()):
    return Person(0.9, (560.0, 150.0, 870.0, 710.0), tuple((*map(float, spots[name]), 0.1 if name in hidden else 0.9) for name in JOINTS))


def strip(depth, start, end, near, far, half=11):
    """Полоса от ``start`` до ``end``: глубина вдоль неё - как у прямой, у которой концы на ``near`` и ``far`` метрах."""
    rows, columns = np.mgrid[0 : depth.shape[0], 0 : depth.shape[1]]
    along = np.array(end, float) - start
    share = ((columns - start[0]) * along[0] + (rows - start[1]) * along[1]) / (along @ along)
    off = np.abs((columns - start[0]) * along[1] - (rows - start[1]) * along[0]) / np.hypot(*along)
    inside = (share >= 0) & (share <= 1) & (off <= half)
    depth[inside] = 1000.0 / (1.0 / near + share[inside] * (1.0 / far - 1.0 / near))


def scene(wrist_m=2.6, spots=SPOTS):
    """Человек в трёх метрах, левая рука тянется к ``wrist_m``; за ним стена."""
    depth = np.full((720, 1280), WALL_M * 1000.0)
    depth[130:720, 585:695] = BODY_M * 1000.0
    strip(depth, spots["left_shoulder"], spots["left_wrist"], BODY_M, wrist_m)
    strip(depth, spots["right_shoulder"], spots["right_wrist"], BODY_M, BODY_M)
    return depth


def measured(depth, someone=None):
    return dict(zip(JOINTS, joint_depths(depth.astype(np.uint16), someone or person(), FOCAL)))


@pytest.mark.parametrize("wrist_m", [2.45, 3.0, 3.5])
def test_the_hand_is_where_the_arm_leads(wrist_m):
    found = measured(scene(wrist_m))
    assert found["left_wrist"] == pytest.approx(wrist_m + SKIN["limb"], abs=0.02)
    assert min(3.0, wrist_m) < found["left_elbow"] - SKIN["limb"] + 0.01 and found["left_shoulder"] == pytest.approx(3.0 + SKIN["limb"], abs=0.02)
    assert found["left_hip"] == pytest.approx(3.0 + SKIN["body"], abs=0.01)


@pytest.mark.parametrize("ears, behind", [((665, 615), 0.0), ((640, 640), TEMPLE_M), ((615, 665), 2 * TEMPLE_M)], ids=["лицом", "боком", "спиной"])
def test_eyes_are_behind_what_is_seen_of_the_head(ears, behind):
    """Уши в кадре далеко друг от друга — на камеру смотрит лицо; сошлись — висок, поменялись местами — затылок."""
    spots = {**SPOTS, "left_ear": (ears[0], 176), "right_ear": (ears[1], 176)}
    found = measured(scene(), person(spots, hidden=("left_eye", "right_eye")))
    assert found["left_eye"] == found["right_eye"] == pytest.approx(3.0 + behind, abs=0.01)


def test_a_wall_seen_past_the_ear_is_not_the_head():
    depth = scene()
    depth[130:200, :] = WALL_M * 1000.0
    assert measured(depth)["nose"] == pytest.approx(3.0, abs=0.03)


def test_an_arm_stretched_to_the_camera():
    """В кадре от руки один кулак: до него и меряем, а локоть — на полпути."""
    spots = {**SPOTS, "left_elbow": (700, 275), "left_wrist": (705, 262)}
    depth = scene()
    depth[245:285, 685:725] = 2450.0
    found = measured(depth, person(spots))
    assert found["left_wrist"] == pytest.approx(2.45 + SKIN["limb"], abs=0.01)
    assert found["left_wrist"] < found["left_elbow"] < found["left_shoulder"] == pytest.approx(3.0 + SKIN["body"], abs=0.01)


def test_a_hand_behind_the_body_is_not_the_wall():
    """Точки руки легли мимо неё, на стену: кисть не в двух метрах за спиной, а неизвестно где."""
    depth = np.full((720, 1280), WALL_M * 1000.0)
    depth[130:720, 585:695] = BODY_M * 1000.0
    assert measured(depth)["left_wrist"] is None


def test_noise_and_holes_do_not_throw_the_hand_to_the_wall():
    """Пятна шума по 6 см, восьмая часть кадра без глубины, а точка кисти съехала с руки на стену."""
    rng = np.random.default_rng(3)
    spots = {**SPOTS, "left_wrist": (852, 330)}
    misses = []
    for _ in range(12):
        depth = scene()
        patches = np.kron(rng.normal(0.0, 1.0, (90, 160)), np.ones((8, 8)))
        depth += patches * 60.0 * (depth / 3000.0) ** 2
        depth[np.kron(rng.random((90, 160)) < 0.12, np.ones((8, 8), bool))] = 0.0
        misses.append(abs(measured(depth, person(spots))["left_wrist"] - 2.6 - SKIN["limb"]))
    assert np.median(misses) < 0.06 and max(misses) < 0.25


def test_a_bent_arm_is_two_lines():
    """Локоть в стороне, кисть у груди: предплечье меряем само по себе."""
    spots = {**SPOTS, "left_elbow": (780, 330), "left_wrist": (700, 300)}
    depth = np.full((720, 1280), WALL_M * 1000.0)
    depth[130:720, 585:695] = BODY_M * 1000.0
    strip(depth, spots["left_shoulder"], spots["left_elbow"], 3.0, 2.9)
    strip(depth, spots["left_elbow"], spots["left_wrist"], 2.9, 2.65)
    found = measured(depth, person(spots))
    assert found["left_wrist"] == pytest.approx(2.65 + SKIN["limb"], abs=0.04)
    assert found["left_elbow"] == pytest.approx(2.9 + SKIN["limb"], abs=0.05)


def test_what_is_not_seen_is_not_measured():
    found = measured(scene(), person(hidden=("left_wrist", "right_ankle", "nose", "left_eye", "right_eye", "left_ear", "right_ear")))
    assert found["left_wrist"] is None and found["nose"] is None and found["right_ankle"] is None
    assert found["left_shoulder"] is not None, "плечо видно и без кисти"


def test_no_depth_no_distances():
    assert set(measured(np.zeros((720, 1280))).values()) == {None}

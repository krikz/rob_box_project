"""Сверка танца с образцом: отстал, не та рука, руки ниже, стоит — и танцует как надо."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rob_box_perception import people_pose
from rob_box_perception.dance_check import Judge, Sample, limbs

#: Руки на каждую долю, градусы от корпуса: левое плечо, левое предплечье, правое плечо, правое предплечье.
DANCE = np.array(
    [
        (42, -54, 138, 142),
        (16, 30, 16, 30),
        (138, 142, 42, -54),
        (16, 30, 16, 30),
        (42, -54, 90, 90),
        (90, 90, 90, 90),
        (90, 178, 90, 178),
        (154, 160, 154, 160),
    ],
    dtype=float,
)
#: Кадры камеры робота в долях: пять в секунду при 104 ударах в минуту.
STEP = 104 / 60 / 5


def pose(beat: float) -> np.ndarray:
    """Углы между долями: поза держится треть доли, потом плавно переходит в следующую."""
    number = math.floor(beat)
    part = min(max((beat - number - 0.38) / 0.62, 0), 1)
    part = part * part * (3 - 2 * part)
    here, after = DANCE[number % len(DANCE)], DANCE[(number + 1) % len(DANCE)]
    return here + (after - here) * part


def person(angles, x=640.0, seen=0.9, legs=0.0) -> people_pose.Person:
    """Человек лицом к камере: левая рука — справа в кадре."""
    points = {"nose": (x, 200.0)}
    for side, sign, (upper, fore) in (("left", 1, angles[:2]), ("right", -1, angles[2:])):
        for root, bones in (
            (("shoulder", 40, 250), (("elbow", upper, 60), ("wrist", fore, 55))),
            (("hip", 25, 380), (("knee", legs, 80), ("ankle", legs, 80))),
        ):
            name, aside, height = root
            spot = np.array([x + sign * aside, height], dtype=float)
            points[f"{side}_{name}"] = tuple(spot)
            for joint, angle, length in bones:
                turn = math.radians(angle)
                spot = spot + np.array([sign * math.sin(turn), math.cos(turn)]) * length
                points[f"{side}_{joint}"] = tuple(spot)
    row = tuple((*points.get(name, (x, 200.0)), seen) for name in people_pose.JOINTS)
    return people_pose.Person(score=0.9, box=(x - 60, 100, x + 60, 560), points=row)


@pytest.fixture(scope="module")
def sample():
    made = Sample(len(DANCE))
    for beat in np.arange(0, len(DANCE), STEP):
        made.learn(beat, limbs(person(pose(beat))))
    return made


def judged(sample, how, beats=9.0, begin=0.13):
    """Человек, который на доле ``beat`` стоит в позе ``how(beat)``; модель позы ошибается на несколько градусов."""
    noise = np.random.default_rng(4)
    judge = Judge(sample)
    for beat in np.arange(begin, begin + beats, STEP):
        judge.see(beat, limbs(person(np.asarray(how(beat)) + noise.normal(0, 5, 4))))
    return judge.verdict()


def test_the_one_who_dances_right_has_no_trouble(sample):
    verdict = judged(sample, pose)
    assert verdict.trouble == "" and verdict.match > 0.85 and abs(verdict.late) <= 0.07


@pytest.mark.parametrize("beats, trouble", [(0.5, "late"), (0.3, "late"), (-0.4, "early"), (0.1, "")])
def test_who_is_behind_and_by_how_much(sample, beats, trouble):
    verdict = judged(sample, lambda beat: pose(beat - beats))
    assert verdict.trouble == trouble and verdict.late == pytest.approx(beats, abs=0.1)


@pytest.mark.parametrize("begin", [0.1, 2.6, 5.2])
def test_the_other_arm_from_any_beat(sample, begin):
    """На половине долей обе руки делают одно и то же: по ним перепутавшего не узнать, и судить по ним нельзя."""
    verdict = judged(sample, lambda beat: pose(beat)[[2, 3, 0, 1]], beats=6.5, begin=begin)
    assert verdict.other_arm and verdict.trouble == "other_arm" and verdict.match < 0.7


def test_both_arms_do_the_same_and_nobody_is_wrong():
    even = Sample(4)
    dance = np.array([(16, 30, 16, 30), (90, 90, 90, 90), (90, 178, 90, 178), (154, 160, 154, 160)], dtype=float)
    judge = Judge(even)
    for beat in np.arange(0, 9, STEP):
        seen = limbs(person(dance[int(beat) % 4]))
        even.learn(beat, seen)
        judge.see(beat, seen)
    assert not judge.verdict().other_arm and judge.verdict().trouble == ""


def test_something_is_wrong_but_it_is_not_clear_what(sample):
    """Каждую вторую долю человек делает своё: не отстал, руки не спутал, а совпало меньше семи десятых."""
    verdict = judged(sample, lambda beat: pose(beat) if int(beat) % 2 else (100, 20, 95, 10))
    assert verdict.match < 0.7 and verdict.trouble == "off"


def test_arms_do_not_go_all_the_way(sample):
    verdict = judged(sample, lambda beat: 0.62 * pose(beat))
    assert verdict.trouble == "low" and 25 < verdict.low < 60
    assert judged(sample, lambda beat: 0.95 * pose(beat)).trouble == ""


def test_the_one_who_stands(sample):
    verdict = judged(sample, lambda beat: (8, 4, 8, 4))
    assert verdict.still and verdict.trouble == "still"


def test_after_a_remark_everything_is_judged_anew(sample):
    judge = Judge(sample)
    for beat in np.arange(0, 8, STEP):
        judge.see(beat, limbs(person(pose(beat - 0.5))))
    assert judge.verdict().trouble == "late"
    judge.forget()
    assert judge.verdict() is None
    for beat in np.arange(8, 14, STEP):
        judge.see(beat, limbs(person(pose(beat))))
    assert judge.verdict() is None  # шести долей ещё не было
    for beat in np.arange(14, 16, STEP):
        judge.see(beat, limbs(person(pose(beat))))
    assert judge.verdict().trouble == ""


def test_nothing_to_judge(sample):
    hidden = limbs(person(DANCE[0], seen=0.1))
    assert np.isnan(hidden).all()
    judge = Judge(sample)
    for beat in np.arange(0, 9, STEP):
        judge.see(beat, hidden)
    assert judge.verdict() is None  # человека не видно

    still, watcher = Sample(8), Judge(Sample(8))
    assert np.isnan(still.at(np.array([1.0]))).all()
    judge = Judge(still)
    for beat in np.arange(0, 9, STEP):
        still.learn(beat, limbs(person((8, 4, 8, 4))))
        for one in (judge, watcher):
            one.see(beat, limbs(person(pose(beat))))
    assert judge.verdict() is None and watcher.verdict() is None  # образец стоит, образца нет


def test_angles_are_from_the_body_outwards():
    angles = np.degrees(np.angle(limbs(person((90, 170, 30, -40), legs=12))))
    assert angles == pytest.approx([90, 170, 12, 12, 30, -40, 12, 12], abs=0.01)


def test_the_camera_looks_up_and_the_plumb_line_leans_at_the_edge():
    tilt = math.radians(15)
    camera = people_pose.Camera(919.0, 919.0, 640.0, 360.0, up=(0.0, -math.cos(tilt), math.sin(tilt)))

    def shot(x, y, z):
        """Точка мира (вправо, вверх, вперёд от камеры) в кадре."""
        ahead, height = z * math.cos(tilt) + y * math.sin(tilt), y * math.cos(tilt) - z * math.sin(tilt)
        return 640 + 919 * x / ahead, 360 - 919 * height / ahead, 0.9

    points = dict.fromkeys(people_pose.JOINTS, (0.0, 0.0, 0.0))
    points.update(left_shoulder=shot(3.0, 0.8, 5.0), left_elbow=shot(3.0, 0.5, 5.0), left_wrist=shot(3.0, 0.25, 5.0))
    one = people_pose.Person(0.9, (0, 0, 1, 1), tuple(points[name] for name in people_pose.JOINTS))
    straight, fixed = (np.degrees(np.angle(limbs(one, how)))[:2] for how in (None, camera))
    assert abs(straight[0]) > 5 and fixed == pytest.approx([0, 0], abs=0.6)

"""Стенд «толпа» (#7610): держится ли робот за своим среди других людей. Решает код тула, без Gazebo и без ROS.

Полный счёт - ``python -m rob_box_sim.follow_crowd``; здесь - по сцене каждого вида, где без одежды робот терял человека
или уезжал за чужим, и сам стенд: лидар, дорога, кто кого закрыл, кто во что одет.
"""

from __future__ import annotations

import math
import statistics

import pytest
from follow_modules import follow_crowd as crowd
from follow_modules import person_look
from rob_box_sim.geometry2d import Pose2D

CENTRE = Pose2D(0.0, 0.0)
HALL = crowd.Space(crowd._hall(-3.0, -2.0, 3.0, 2.0))
#: Та же комната, поперёк неё - стена с проходом у дальней стены.
SPLIT = crowd.Space([*crowd._hall(-3.0, -2.0, 3.0, 2.0), crowd._wall(0.0, -2.0, 0.0, 0.8)])


@pytest.mark.parametrize(
    ("scene", "seed"), [("room", 1), ("corner", 3), ("group", 1), ("crossing", 3), ("meeting", 4), ("swap", 1)]
)
def test_by_his_clothes_the_robot_catches_up_with_him(scene, seed):
    assert crowd.play(crowd.Case(scene, seed, robot=0.25, person=1.0)).outcome == "caught_up"


def test_every_scene_counts_with_both_speeds_of_the_robot_and_of_the_person():
    cases = crowd.cases(seeds=5)
    assert len(cases) == len(set(cases)) == len(crowd.SCENES) * 5 * 2 * 2
    rows = crowd.table([(case, crowd.Result("caught_up", 1.0)) for case in cases]).splitlines()
    assert rows[-1].split() == ["all", str(len(cases)), "0", "0", "0", "0"]


@pytest.mark.parametrize("scene", crowd.SCENES)
def test_nobody_walks_through_a_wall_or_through_him(scene):
    """Иначе сцена была бы нечестной: робот видел бы то, чего не бывает."""
    for seed in range(1, 6):
        people = crowd.SCENES[scene](crowd.Director(seed, 1.0))
        space = crowd.Space(people.boxes)
        for step in range(0, 400):
            now = step / 10.0
            him, *others = (one.at(now) for one in (people.him, *people.others))
            assert all(math.dist(him, other) > 0.35 for other in others), (seed, now)
            for place in (him, *others):
                assert space._gap[space._cell(place)] > 0.1, (seed, now, place)


# ---------------------------------------------------------------- лидар, дорога, камера


def test_the_lidar_sees_the_walls_and_who_stands_nearer():
    empty, person = HALL.beams(CENTRE, []), (1.5, 0.0)
    assert max(x for x, _y in empty) == pytest.approx(2.95, abs=0.01)
    assert min(y for _x, y in empty) == pytest.approx(-1.95, abs=0.01)
    ahead = [x for x, y in HALL.beams(CENTRE, [person]) if x > 0.0 and abs(y) < 0.05]
    assert ahead and all(1.2 < x < 1.5 for x in ahead)


def test_the_road_goes_around_a_wall_and_around_a_person():
    assert HALL.path((-2.0, 0.0), (2.0, 0.0), []) == [(2.0, 0.0)]
    around = SPLIT.path((-2.0, -1.0), (2.0, -1.0), [])
    assert max(y for _x, y in around) > 0.8 + crowd.KEEP_M - crowd.CELL_M
    assert len(HALL.path((-2.0, 0.0), (2.0, 0.0), [(0.0, 0.0)])) > 1
    assert SPLIT.path((-2.0, -1.0), (2.0, -1.0), [(0.0, 1.4)]) is None, "в проходе стоит человек"


@pytest.mark.parametrize(
    ("other", "hidden"),
    [((2.0, 0.0), True), ((2.0, 0.6), False), ((4.0, 0.0), False), ((-2.0, 0.0), False)],
    ids=["before_him", "beside", "behind_him", "behind_the_robot"],
)
def test_who_stands_before_him_hides_him(other, hidden):
    assert crowd._hidden((0.0, 0.0), (3.0, 0.0), [other]) is hidden


# ---------------------------------------------------------------- кто во что одет


AWAY = crowd.Person(crowd.Walk(((1.0, 0.0), (3.0, 0.0)), 1.0, 0.0))
COMES = crowd.Person(crowd.Walk(((3.0, 0.0), (1.0, 0.0)), 1.0, 0.0))


def _look(looks, index, person):
    """Взгляд с начала координат на человека ``index``, который сейчас идёт, как ``person``."""
    looks.people = [person] * 2
    return looks.of(index, 1.0, (0.0, 0.0), (2.0, 0.0))


def test_people_are_as_alike_as_they_were_to_the_net():
    """Сеть на PETS09-S2L1: насколько похожи два взгляда и что робот по памяти скажет о своём и о чужом. Там не похожими
    на себя вышли двое из ста, а чужих, одетых почти так же, четверо: стенд не должен быть добрее."""
    same, sides, strangers, his, theirs = [], [], [], [], []
    for seed in range(600):
        looks, clothes = crowd.Wardrobe([AWAY, AWAY], seed), person_look.Clothes()
        for stamp in range(10):
            clothes = clothes.seen(_look(looks, 0, COMES if stamp % 5 == 0 else AWAY), float(stamp))
        back, front, other = _look(looks, 0, AWAY), _look(looks, 0, COMES), _look(looks, 1, AWAY)
        same.append(back.like(_look(looks, 0, AWAY)))
        sides.append(back.like(front))
        strangers.append(back.like(other))
        his += [clothes.like(back), clothes.like(front)]
        theirs += [clothes.like(other), clothes.like(_look(looks, 1, COMES))]
    measured = crowd.SAME_SIDE, crowd.OTHER_SIDE, crowd.STRANGERS
    assert [statistics.median(likes) for likes in (same, sides, strangers)] == pytest.approx(measured, abs=0.06)
    assert sum(like < person_look.UNLIKE for like in his) / len(his) == pytest.approx(0.02, abs=0.02)
    assert sum(like >= person_look.ALIKE for like in theirs) / len(theirs) == pytest.approx(0.04, abs=0.02)

"""Приседания перед камерой (#7602): углы - с любой стороны, подход - от «вижу тебя» до итога.

Человек - палочки в метрах, камера - как у робота: 0,54 м от пола и 15° вверх. Правда известна, поэтому видно и ошибку угла.
На настоящих людях - ``docs/research/2027-01-01-robot-counts-squats.md``.
"""

from __future__ import annotations

import math

import pytest

from rob_box_mcp_tools.core import squats
from rob_box_nav_common.people_pose import JOINTS, Camera, Person, PoseFrame

TILT = math.radians(15.0)
LENS = Camera(919.0, 919.0, 640.0, 360.0, up=(0.0, -math.cos(TILT), math.sin(TILT)))
HEIGHT_M = 0.54
SHIN, THIGH, BACK = 0.42, 0.45, 0.50


def person(thigh=0.0, back=0.0, shin=0.0, turn=0.0, away=3.0, aside=0.0, hidden=()):
    """Человек в ``away`` метрах: наклоны - градусы от отвеса, ``turn`` - куда повёрнут: 0 - лицом к камере, 90 - боком."""
    knee = (SHIN * math.sin(math.radians(shin)), 0.08 + SHIN * math.cos(math.radians(shin)))
    hip = (knee[0] - THIGH * math.sin(math.radians(thigh)), knee[1] + THIGH * math.cos(math.radians(thigh)))
    shoulder = (hip[0] + BACK * math.sin(math.radians(back)), hip[1] + BACK * math.cos(math.radians(back)))
    places = {"ankle": ((0.0, 0.08), 0.1), "knee": (knee, 0.1), "hip": (hip, 0.12), "shoulder": (shoulder, 0.19)}
    ahead = (-math.cos(math.radians(turn)), math.sin(math.radians(turn)))  # лицом - на камеру: к ней, то есть назад по z
    points = []
    for joint in JOINTS:
        side, _, name = joint.partition("_")
        if name not in places:
            points.append((0.0, 0.0, 0.0))
            continue
        (forward, tall), half = places[name]
        half = half if side == "left" else -half
        deep = away + forward * ahead[0] + half * ahead[1]
        across = aside + forward * ahead[1] - half * ahead[0]
        points.append((*pixel(across, tall, deep), 0.0 if joint in hidden or name in hidden else 0.9))
    seen = [point for point in points if point[2] > 0]
    box = (min(x for x, _, _ in seen), min(y for _, y, _ in seen), max(x for x, _, _ in seen), max(y for _, y, _ in seen))
    return Person(0.9, box, tuple(points))


def pixel(across, tall, deep):
    """Точка мира - в кадр: вправо, вверх от пола и вперёд от камеры, м."""
    up, ahead = tall - HEIGHT_M, deep
    z = ahead * math.cos(TILT) + up * math.sin(TILT)
    y = ahead * math.sin(TILT) - up * math.cos(TILT)
    return LENS.cx + LENS.fx * across / z, LENS.cy + LENS.fy * y / z


def frame(now, *people, camera=LENS):
    return PoseFrame(stamp=now, width=1280, height=720, camera=camera, people=tuple(people))


def lean(away, turn, thigh, back, shin):
    """Что намерит робот: человек постоял и присел."""
    posture = squats.Posture()
    for number in range(8):
        seen = squats.spans(frame(number / 5), person(turn=turn, away=away))
        posture.leans(number / 5, seen)
    return posture.leans(2.0, squats.spans(frame(2.0), person(thigh, back, shin, turn, away)))


@pytest.mark.parametrize("away", [1.8, 2.5, 4.0])
@pytest.mark.parametrize("turn", [0, 45, 90, 135, 180])
def test_the_angles_are_the_same_from_every_side(away, turn):
    """Камера - на высоте колена, и глубокий присед она меряет честно, хоть в лицо, хоть в бок. Малые углы занижает: стоя 10° от 0
    она и не отличит."""
    for thigh, back in ((90, 45), (75, 60)):
        seen = lean(away, turn, thigh, back, shin=25)
        assert seen.thigh == pytest.approx(thigh, abs=4)
        assert seen.back == pytest.approx(back, abs=8)
    assert lean(away, turn, thigh=55, back=30, shin=15).thigh == pytest.approx(55, abs=9)


def test_standing_is_standing():
    assert lean(3.0, 0, 0, 0, 0) == (0.0, 0.0)


def test_a_person_who_stepped_back_is_measured_anew():
    posture = squats.Posture()
    for number in range(20):
        posture.leans(number / 5, squats.spans(frame(number / 5), person(away=2.0)))
    far = [posture.leans(now, squats.spans(frame(now), person(away=3.0))) for now in (4.0, 20.0, 21.0, 22.0, 23.0)]
    assert far[0].thigh > 40, "сразу после шага назад бедро кажется короче"
    assert far[-1].thigh == 0.0


def test_without_knees_or_the_camera_there_is_nothing_to_measure():
    assert squats.spans(frame(0.0), person(hidden=("knee",))) is None
    assert squats.spans(frame(0.0), person(hidden=("shoulder",))) is None
    assert squats.spans(frame(0.0, camera=None), person()) is None
    assert squats.spans(frame(0.0), person(hidden=("left_knee",))) is not None, "хватит и одного колена"


def test_a_knee_below_the_frame_is_not_seen():
    """Сеть додумывает сустав за краем кадра, и уверенно."""
    near = person(away=3.0)
    points = tuple((x, 760.0, sure) if name.endswith("knee") else (x, y, sure) for name, (x, y, sure) in zip(JOINTS, near.points))
    assert squats.spans(frame(0.0), Person(0.9, near.box, points)) is None


# ---------------------------------------------------------------- подход


#: Портрет, что висит у двери, - каким его увидел чип робота 01.01.2027: лицо целиком, а ниже плеч ничего.
PORTRAIT = Person(
    0.77,
    (843.0, 280.0, 1268.0, 720.0),
    ((1031.0, 414.0, 0.99), (1059.0, 358.0, 0.99), (968.0, 387.0, 0.99), (1122.0, 379.0, 0.91), (927.0, 452.0, 0.83))
    + ((1242.0, 571.0, 0.33), (939.0, 634.0, 0.59))
    + ((0.0, 0.0, 0.0),) * 10,
)


class Coached:
    """Подход с тренером, который только записывает, что ему прислали."""

    def __init__(self, goal=0):
        self.sent, self.now, self.said = [], 0.0, []
        self.session = squats.Session(lambda now, leans: self.sent.append((now, leans)), goal)

    def see(self, seconds, *people):
        for _ in range(round(seconds * 5)):
            self.said += self.session.see(frame(self.now, *people))
            self.now += 0.2
        return self

    def rep(self, number, word):
        self.said += self.session.told({"is": "rep", "count": number, "say": word})
        return self


def test_it_waits_until_the_person_stands_still_and_says_so_once():
    coached = Coached().see(0.8, person())
    assert coached.said == [] and not coached.sent
    coached.see(3.0, person())
    assert coached.said == [squats.READY]
    assert coached.sent and coached.sent[-1][1] == (0.0, 0.0)


@pytest.mark.parametrize(
    "people, hint",
    [((), squats.NOBODY), ((person(hidden=("knee",)),), squats.NO_KNEES), ((person(90, 30, 25),), squats.BENT)],
    ids=["никого", "не видно коленей", "уже сидит"],
)
def test_it_says_what_is_missing(people, hint):
    coached = Coached().see(8.0, *people)
    assert coached.said == [squats.HINTS[hint]]
    coached.see(4.0, person())
    assert coached.said[-1] == squats.READY


def test_the_portrait_by_the_door_is_not_in_the_way():
    """В кадре он крупнее человека в четырёх метрах, и робот просил портрет отойти, а человека не считал."""
    there = person(away=4.0)
    assert PORTRAIT.box[3] - PORTRAIT.box[1] > there.box[3] - there.box[1]
    assert Coached().see(3.0, PORTRAIT, there).said == [squats.READY]


def test_it_does_not_nag():
    """Портрету у двери робот за минуту восемь раз сказал «отойди немного» (01.01.2027, 23:27). Хватит и трёх, а мешает уже другое - скажет сразу."""
    face_only = person(hidden=("knee",))
    coached = Coached().see(squats.LOOK_S - 1.0, face_only)
    assert coached.said == [squats.HINTS[squats.NO_KNEES]] * 3
    moved = Coached().see(8.0, face_only).see(8.0, person(90, 30, 25))
    assert moved.said == [squats.HINTS[squats.NO_KNEES], squats.HINTS[squats.BENT]]


def test_it_does_not_wait_forever():
    coached = Coached().see(squats.LOOK_S + 1.0)
    assert coached.session.done
    assert coached.session.summary({}) == squats.NEVER_SEEN


def test_it_counts_aloud_and_passes_the_remarks():
    coached = Coached().see(2.0, person()).rep(1, "Раз")
    coached.said += coached.session.told({"is": "say", "say": "Глубже."})
    coached.rep(2, "Два")
    assert coached.said[1:] == ["Раз!", "Глубже.", "Два!"]
    assert coached.session.summary({"say": "Два приседания. Все до низа."}) == "Два приседания. Все до низа."


def test_the_goal_ends_the_set():
    coached = Coached(goal=2).see(2.0, person()).rep(1, "Раз").rep(2, "Два").rep(3, "Три")
    assert coached.said[1:] == ["Раз!", f"Два! {squats.GOAL}"]
    assert coached.session.done and coached.session.count == 2


def test_a_rest_ends_the_set():
    coached = Coached().see(2.0, person()).rep(1, "Раз")
    coached.see(squats.REST_S - 1.0, person())
    assert not coached.session.done
    assert coached.see(2.0, person()).session.done


def test_the_first_squat_is_waited_for_longer():
    coached = Coached().see(squats.REST_S + 3.0, person())
    assert not coached.session.done
    coached.see(squats.FIRST_REST_S, person())
    assert coached.session.done
    assert coached.session.summary({"say": "Ноль приседаний."}) == squats.NONE_SEEN


def test_who_left_is_not_waited_for():
    coached = Coached().see(2.0, person()).rep(1, "Раз").see(squats.LEFT_S + 1.0)
    assert coached.session.done


def test_a_passer_by_is_not_counted():
    """Мимо прошёл другой, ближе к камере: считаем того, с кем начали; а ушёл он - чужой его не заменит."""
    coached = Coached().see(2.0, person())
    sent = len(coached.sent)
    coached.see(1.0, person(away=1.8, aside=1.2, thigh=30), person())
    assert [leans for _, leans in coached.sent[sent:]] == [(0.0, 0.0)] * 5
    coached.see(squats.LEFT_S + 1.0, person(away=1.8, aside=1.2))
    assert coached.session.done


def test_the_row_is_what_the_program_reads():
    """``watch``: секунда, голень Л и П, бедро Л и П, спина; вперёд - плюс, не видно - пусто."""
    assert squats.row(1.5, squats.Leans(62.0, 31.0)) == "1.500,,,-62.0,,31.0"
    assert squats.row(1.5, None).count(",") == 5


def test_the_start_words_name_the_goal():
    assert squats.start_words(0).startswith("Считаю.")
    assert squats.start_words(20).startswith("Считаю до 20.")

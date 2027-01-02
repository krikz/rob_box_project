"""Глаза на лице: робот смотрит на того, кого видит камера (``face_watch``)."""

import math

import pytest

from rob_box_animations.face_director import GazeTrack
from rob_box_animations.face_watch import (
    AWAY_S, CAMERA_HFOV_DEG, FRESH_S, GONE_S, LOOKS_S, STICKS, STILL_S, FaceWatch, left_of_nose,
)

T0 = 1000.0


def seen(watch, deg, width=0.1, seconds=3.0, start=T0, every=0.5):
    """Лицо под углом ``deg`` (число или функция времени) раза два в секунду; вернуть, когда видели последний раз."""
    now = start
    for step in range(int(seconds / every) + 1):
        now = start + step * every
        watch.see(deg(now - start) if callable(deg) else deg, width, now, now)
        watch.where(now)
    return now


def test_the_edge_of_the_frame_is_half_the_view_of_the_camera():
    assert left_of_nose(0.5) == 0.0
    assert left_of_nose(0.0) == pytest.approx(CAMERA_HFOV_DEG / 2.0) == -left_of_nose(1.0)


def test_the_eyes_are_on_the_face_and_travel_after_it():
    watch = FaceWatch()
    assert watch.where(T0) is None
    watch.see(20.0, 0.1, 1, T0)
    assert watch.where(T0) == 20.0, "первый взгляд - сразу на него"
    watch.see(10.0, 0.1, 2, T0 + 0.01)
    path = [watch.where(T0 + step * 0.04) for step in range(1, 13)]
    assert path == sorted(path, reverse=True) and path[0] > 15.0 and path[-1] == pytest.approx(10.0, abs=0.5)
    assert watch.where(T0 + 0.01 + FRESH_S + 0.1) is None, "ушёл"


def test_of_two_faces_the_nearer_one_and_the_eyes_do_not_jump_between_equals():
    watch = FaceWatch()
    for step in range(6):
        now = T0 + step * 0.5
        watch.see(-20.0, 0.10, now, now)
        watch.see(20.0, 0.12, now, now)
        where = watch.where(now)
    assert where == pytest.approx(20.0, abs=0.5)
    for width, side in ((0.13, 20.0), (0.12 * STICKS + 0.01, -20.0)):  # чуть ближе - не повод, подошёл вплотную - повод
        for step in range(6):
            now += 0.5
            watch.see(-20.0, width, now, now)
            watch.see(20.0, 0.12, now, now)
            where = watch.where(now)
        assert where == pytest.approx(side, abs=0.5)


def test_who_walks_by_fast_is_not_lost():
    """Двадцать градусов за кадр: для детектора это уже другое лицо, для робота - тот же человек."""
    watch = FaceWatch()
    for step, deg in enumerate((-30.0, -10.0, 10.0, 30.0, 30.0, 10.0, -10.0, -30.0)):  # и обратно, по своим следам
        now = T0 + step * 0.45
        watch.see(deg, 0.1, step, now)
        for tick in range(11):
            where = watch.where(now + tick * 0.04)
        assert where == pytest.approx(deg, abs=1.0)


def test_a_blink_of_the_detector_does_not_turn_the_eyes_away():
    watch = FaceWatch()
    for step in range(6):
        watch.see(-20.0, 0.2, step, T0 + step * 0.45)
        watch.see(20.0, 0.1, step, T0 + step * 0.45)
        watch.where(T0 + step * 0.45)
    now = T0 + 6 * 0.45
    watch.see(20.0, 0.1, 6, now)  # на этом кадре ближнего нет
    assert watch.where(now + 0.2) == pytest.approx(-20.0)


def test_when_nobody_speaks_the_robot_looks_and_looks_away():
    watch = FaceWatch()
    seen(watch, lambda at: 5.0 * math.sin(at), seconds=LOOKS_S + AWAY_S + 1.0)
    assert [watch.glances(T0 + at) for at in (0.0, LOOKS_S - 0.5, LOOKS_S + 0.5, LOOKS_S + AWAY_S + 0.5)] == [True, True, False, True]


def test_who_comes_again_is_looked_at_again():
    watch = FaceWatch()
    left = seen(watch, 0.0, seconds=LOOKS_S + 1.0)
    assert not watch.glances(left)
    back = left + GONE_S + 1.0
    watch.see(5.0, 0.1, back, back)
    watch.where(back)
    assert watch.glances(back)


def test_a_portrait_gets_boring_and_a_living_face_does_not():
    portrait, living = FaceWatch(), FaceWatch()
    last = seen(portrait, lambda at: 0.5 * math.sin(at), seconds=STILL_S + 5.0)
    assert portrait.where(last) is None
    last = seen(living, lambda at: 4.0 * math.sin(at / 60.0), seconds=STILL_S + 5.0)
    assert living.where(last) is not None


def test_a_man_beside_a_portrait_is_the_one_to_look_at():
    watch = FaceWatch()
    last = seen(watch, 0.0, width=0.3, seconds=STILL_S + 5.0)
    for step in range(4):
        now = last + 0.5 + step * 0.5
        watch.see(0.0, 0.3, now, now)
        watch.see(25.0, 0.1, now, now)
    assert watch.where(now) == pytest.approx(25.0)


def test_two_side_by_side_are_two():
    """Меньше пятнадцати градусов между ними: глаза на том, что ближе, а не мечутся."""
    watch = FaceWatch()
    for step in range(8):
        now = T0 + step * 0.5
        for deg, width in ((0.0, 0.10), (10.0, 0.13))[:: 1 if step % 2 else -1]:
            watch.see(deg, width, step, now)
        assert watch.where(now) == pytest.approx(10.0)


def test_in_a_talk_the_eyes_stay_on_the_face_and_the_sound_waits():
    gaze = GazeTrack()
    gaze.on_vad(True, T0)
    gaze.on_direction(150.0, T0)  # плата повёрнута неизвестно как, и стена отражает
    assert gaze.gaze(T0) == pytest.approx(150.0), "лица не видно - на звук"
    gaze.faces.see(-12.0, 0.1, 1, T0 + 0.1)
    assert gaze.gaze(T0 + 0.1) == pytest.approx(-12.0)
    assert gaze.gaze(T0 + 0.2 + FRESH_S) == pytest.approx(150.0), "отвернулся от камеры"


@pytest.mark.parametrize("speaking, looks", [(True, True), (False, False)])
def test_the_robot_that_speaks_looks_at_the_listener_all_the_time(speaking, looks):
    gaze = GazeTrack()
    now = seen(gaze.faces, lambda at: 5.0 * math.sin(at), seconds=LOOKS_S + 1.0)
    assert (gaze.gaze(now, speaking) is not None) is looks

"""Портрет - не человек (#7610): чехол с напечатанным лицом пять суток был для робота знакомым."""

from __future__ import annotations

import json
import random

import pytest

from rob_box_perception.portrait_watch import GONE_S, KEPT_S, PORTRAIT, SAVE_S, STILL_S, PortraitWatch

STEP_S = 0.5


class Clock:
    """Часы стенда: одни и те же секунды с загрузки и настенные."""

    def __init__(self) -> None:
        self.now = 1000.0
        self.epoch = 1_798_824_600.0

    def __call__(self) -> float:
        return self.now

    def wall(self) -> float:
        return self.epoch + self.now

    def reboot(self) -> None:
        """Перезапуск: секунды с загрузки - с нуля, настенные идут дальше."""
        self.epoch += self.now
        self.now = 0.0


def face(cx=0.8045, cy=0.5567, w=0.1645, h=0.3122, **more):
    """Лицо, каким его отдаёт детектор; место - чехла у двери."""
    return {'event_type': 'face', 'class_name': 'face', 'bbox_cx': cx, 'bbox_cy': cy, 'bbox_w': w, 'bbox_h': h, **more}


def look(watch, clock, seconds, *faces):
    """Столько секунд в кадре ровно эти лица; последний ответ."""
    answer = None
    for _ in range(round(seconds / STEP_S)):
        clock.now += STEP_S
        answer = watch.split([dict(one) for one in faces])
    return answer


@pytest.fixture()
def clock():
    return Clock()


@pytest.fixture()
def watch(clock):
    return PortraitWatch(clock=clock, wall=clock.wall)


def test_a_still_face_becomes_a_portrait(watch, clock):
    alive, portraits = look(watch, clock, STILL_S - 1, face(confidence=0.99))
    assert len(alive) == 1 and not portraits
    alive, portraits = look(watch, clock, 2, face(confidence=0.99))
    assert alive == []
    assert [one['event_type'] for one in portraits] == [PORTRAIT] and portraits[0]['class_name'] == PORTRAIT
    assert portraits[0]['confidence'] == 0.99 and watch.count == 1


@pytest.mark.parametrize('seed', range(5))
def test_the_jitter_of_the_detector_is_not_a_move(watch, clock, seed):
    """Разброс рамки чехла, снятый с робота 1 января: 1800 кадров за 15 минут, крайние значения - четыре отклонения."""
    noise = random.Random(seed)

    def around(middle, spread):
        return middle + spread * max(-4.0, min(4.0, noise.gauss(0.0, 1.0)))

    for _ in range(round(STILL_S / STEP_S) + 2):
        clock.now += STEP_S
        alive, portraits = watch.split(
            [face(around(0.8046, 0.0008), around(0.5591, 0.0016), around(0.1628, 0.0014), around(0.3071, 0.0037))]
        )
    assert not alive and len(portraits) == 1


def test_a_man_at_the_desk_moves_once_in_ten_minutes(watch, clock):
    """Полтора сантиметра за десять минут - уже человек, и так весь день."""
    for shift in (0.0, 0.018, 0.0, 0.02, -0.001):
        alive, portraits = look(watch, clock, STILL_S - 30, face(cx=0.5 + shift))
        assert len(alive) == 1 and not portraits


def test_he_leans_closer_and_it_is_a_move_too(watch, clock):
    look(watch, clock, STILL_S - 30, face())
    look(watch, clock, 5, face(w=0.1645 * 1.2, h=0.3122 * 1.2))
    alive, portraits = look(watch, clock, 40, face(w=0.1645 * 1.2, h=0.3122 * 1.2))
    assert len(alive) == 1 and not portraits


def test_a_man_beside_the_portrait_stays_a_man(watch, clock):
    look(watch, clock, STILL_S + 1, face())
    alive, portraits = look(watch, clock, 3, face(), face(cx=0.4, w=0.2, h=0.4))
    assert [one['bbox_cx'] for one in alive] == [0.4] and len(portraits) == 1


def test_a_man_passes_in_front_and_the_portrait_is_still_a_portrait(watch, clock):
    look(watch, clock, STILL_S + 1, face())
    alive, portraits = look(watch, clock, 4, face(cx=0.79, cy=0.45, w=0.3, h=0.55))
    assert len(alive) == 1 and not portraits
    look(watch, clock, 1800)
    alive, portraits = look(watch, clock, 1, face())
    assert not alive and len(portraits) == 1


def test_night_without_light_and_it_is_still_remembered(watch, clock):
    look(watch, clock, STILL_S + 1, face())
    clock.now += KEPT_S - 60
    assert not look(watch, clock, 1, face())[0]
    clock.now += KEPT_S + 60
    assert look(watch, clock, 1, face())[0]


def test_a_face_that_left_for_a_while_starts_anew(watch, clock):
    look(watch, clock, STILL_S - 10, face())
    clock.now += GONE_S + 1
    alive, portraits = look(watch, clock, 60, face())
    assert len(alive) == 1 and not portraits


def test_the_portrait_moved_to_another_wall_starts_anew(watch, clock):
    look(watch, clock, STILL_S + 1, face())
    alive, portraits = look(watch, clock, 60, face(cx=0.3))
    assert len(alive) == 1 and not portraits


def test_two_portraits_side_by_side(watch, clock):
    alive, portraits = look(watch, clock, STILL_S + 1, face(cx=0.3), face(cx=0.305, cy=0.9))
    assert not alive and len(portraits) == 2


def test_an_invented_event_and_an_empty_box_pass_through(watch, clock):
    stub = face(event_type='stub')
    empty = face(w=0.0)
    alive, portraits = look(watch, clock, STILL_S + 1, stub, empty)
    assert alive == [stub, empty] and not portraits


def test_it_survives_a_restart(tmp_path, clock):
    path = tmp_path / 'data' / 'portraits.json'
    watch = PortraitWatch(path, clock=clock, wall=clock.wall)
    look(watch, clock, STILL_S + 1, face())
    (row,) = json.loads(path.read_text(encoding='utf-8'))['portraits']
    assert row.pop('seen') == pytest.approx(clock.wall(), abs=2)
    assert row == {'cx': 0.8045, 'cy': 0.5567, 'w': 0.1645, 'h': 0.3122}
    clock.reboot()
    said = []
    again = PortraitWatch(path, said.append, clock=clock, wall=clock.wall)
    alive, portraits = look(again, clock, STEP_S, face())
    assert not alive and len(portraits) == 1
    assert said == ['🖼 помню портретов: 1']


def test_a_portrait_that_hangs_for_weeks_stays_fresh_in_the_file(tmp_path, clock):
    path = tmp_path / 'portraits.json'
    watch = PortraitWatch(path, clock=clock, wall=clock.wall)
    look(watch, clock, STILL_S + 1, face())
    clock.now += KEPT_S / 2
    look(watch, clock, 1, face())
    clock.now += KEPT_S / 2 + SAVE_S
    look(watch, clock, 1, face())
    clock.reboot()
    assert not look(PortraitWatch(path, clock=clock, wall=clock.wall), clock, STEP_S, face())[0]


def test_yesterdays_portrait_is_forgotten(tmp_path, clock):
    path = tmp_path / 'portraits.json'
    look(PortraitWatch(path, clock=clock, wall=clock.wall), clock, STILL_S + 1, face())
    clock.now += KEPT_S + 60
    clock.reboot()
    assert look(PortraitWatch(path, clock=clock, wall=clock.wall), clock, STEP_S, face())[0]


@pytest.mark.parametrize(
    'body',
    ['', '{', '[]', '{"portraits": 5}', '{"portraits": [{"cx": 1}]}', '{"portraits": [{"cx": 1, "cy": 1, "w": 0, "h": 1, "seen": 9e9}]}'],
)
def test_a_broken_file_is_a_fresh_start(tmp_path, clock, body):
    path = tmp_path / 'portraits.json'
    path.write_text(body, encoding='utf-8')
    assert look(PortraitWatch(path, clock=clock, wall=clock.wall), clock, STEP_S, face())[0]


def test_a_full_disk_does_not_stop_the_eyes(tmp_path, clock):
    (tmp_path / 'data').write_text('тут файл, а не папка', encoding='utf-8')
    said = []
    watch = PortraitWatch(tmp_path / 'data' / 'portraits.json', said.append, clock=clock, wall=clock.wall)
    alive, portraits = look(watch, clock, STILL_S + 1, face())
    assert not alive and len(portraits) == 1
    assert said[-1].startswith('🖼 место портрета не записано')

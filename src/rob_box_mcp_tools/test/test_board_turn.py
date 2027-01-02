"""Поворот платы микрофонов по разговорам: верим, когда звук ходит за человеком, и не верим вентилятору."""

import json
import math

import numpy as np
import pytest

from rob_box_mcp_tools.core import board_turn
from rob_box_mcp_tools.core.board_turn import Talks, Turn, side, solve
from rob_box_nav_common.heard_status import HeardStatus

YAW = math.radians(213.0)


def talks_of(count, seed=3, strangers=0.0, mirrored=False, people_deg=12.0):
    """Пары «где человек, где звук»: ухо и камера ошибаются на 5°, ``strangers`` - говорил не тот, кто в кадре."""
    luck = np.random.default_rng(seed)
    people = np.radians(luck.normal(0.0, people_deg, count))
    sounds = (people - YAW) * (-1.0 if mirrored else 1.0) + np.radians(luck.normal(0.0, 5.0, count))
    other = luck.random(count) < strangers
    sounds[other] = luck.uniform(-math.pi, math.pi, other.sum())
    return [(float(person), math.remainder(float(sound), math.tau)) for person, sound in zip(people, sounds)]


def off(turn, yaw=YAW):
    return abs(math.degrees(math.remainder(turn.yaw - yaw, math.tau)))


@pytest.mark.parametrize("seed", range(5))
def test_thirty_talks_are_enough_even_when_a_third_are_not_his(seed):
    turn = solve(talks_of(30, seed, strangers=0.3))
    assert turn is not None and not turn.mirrored and off(turn) < 5.0


def test_a_board_face_down_is_noticed():
    """Поворот - тот, при котором звук впереди робота оказывается впереди."""
    turn = solve(talks_of(40, mirrored=True))
    assert turn.mirrored
    people, sounds = np.array(talks_of(40, mirrored=True)).T
    assert abs(math.degrees(turn.on_robot(sounds[0]) - people[0])) < 20.0


def test_a_fan_is_not_a_talk_and_a_few_talks_are_not_enough():
    luck = np.random.default_rng(1)
    fan = [(math.radians(luck.normal(0.0, 12.0)), math.radians(70.0 + luck.normal(0.0, 3.0))) for _ in range(100)]
    assert solve(fan) is None, "звук с одной стороны платы, где бы ни стоял человек"
    assert solve(talks_of(board_turn.NEED - 1)) is None
    assert solve(talks_of(60, people_deg=1.0)) is None, "все стояли прямо перед носом: от вентилятора не отличить"


def test_the_robot_hears_forward_as_zero_and_left_as_plus():
    assert Turn(YAW).on_robot(-YAW) == pytest.approx(0.0, abs=1e-9)
    assert Turn(YAW).on_robot(-YAW + 0.5) == pytest.approx(0.5)
    assert Turn(YAW, mirrored=True).on_robot(YAW - 0.5) == pytest.approx(0.5)


def beam(angle, sure=0.8, parts=180):
    """Вероятность углов: горб у ``angle`` и ровная доля сомнений."""
    turns = np.arange(parts) * math.tau / parts
    hump = np.exp(-0.5 * np.square(np.angle(np.exp(1j * (turns - angle))) / math.radians(3.0)))
    return tuple(sure * hump / hump.sum() + (1.0 - sure) / parts)


def test_one_side_or_nothing():
    assert side(beam(math.radians(-91.0))) == pytest.approx(math.radians(-91.0), abs=math.radians(1.0))
    assert side(beam(1.0, sure=0.2)) is None and side([1.0 / 180] * 180) is None


class Clock:
    def __init__(self):
        self.now = 1_798_800_000.0

    def __call__(self):
        return self.now


def talk(talks, clock, person, sound, faces=8, spoken=2.0, moves=0.0, sure=0.8):
    """Четыре секунды: лицо в кадре, из них ``spoken`` человек говорит; потом приходит услышанное."""
    began = clock.now
    talks.on_vad(True)
    for number in range(faces):
        clock.now = began + 4.0 * number / faces
        talks.on_face(person + moves * number / faces)
    clock.now = began + spoken
    talks.on_vad(False)
    clock.now = began + 5.0
    talks.on_heard(HeardStatus(began + 4.0, 4.0, -40.0, True, beam(sound, sure)))


def test_talks_teach_and_the_lesson_outlives_a_restart(tmp_path):
    path, clock, said = tmp_path / "ear" / "board_turn.json", Clock(), []
    talks = Talks(path, lambda level, line: said.append(line), clock)
    for person, sound in talks_of(30):
        talk(talks, clock, person, sound)
    assert off(talks.turn) < 5.0 and len(said) == 1 and "повёрнута на -14" in said[0]
    assert off(Talks(path, print, clock).turn) < 5.0
    assert off(board_turn.known(str(path))) < 5.0


def test_a_portrait_under_a_radio_does_not_outvote_the_living(tmp_path):
    """Робот записал подряд 159 таких пар; держи он их все, ждал бы сотню разговоров, а до того не раз ошибся бы стороной."""
    luck = np.random.default_rng(2)
    radio = [(math.radians(-23.0), math.radians(-81.0 + luck.normal(0.0, 1.5))) for _ in range(160)]
    path, clock = tmp_path / "board_turn.json", Clock()
    path.write_text(json.dumps({"turn": None, "pairs": radio}), encoding="utf-8")
    told, written = Talks(None, lambda level, line: None, clock), Talks(path, lambda level, line: None, clock)
    for person, sound in radio:
        talk(told, clock, person, sound)
    for talks in (told, written):
        assert talks.turn is None
        for person, sound in talks_of(20):
            talk(talks, clock, person, sound)
        assert off(talks.turn) < 10.0


@pytest.mark.parametrize("trouble", [{"faces": 1}, {"spoken": 0.5}, {"moves": 0.5}, {"sure": 0.2}])
def test_only_a_clear_talk_counts(trouble):
    clock = Clock()
    talks = Talks(None, lambda level, line: None, clock)
    for person, sound in talks_of(30):
        talk(talks, clock, person, sound, **trouble)
    assert talks.turn is None


def test_a_broken_file_is_learned_anew(tmp_path):
    path = tmp_path / "board_turn.json"
    path.write_text('{"turn": {"yaw": "вперёд"}}', encoding="utf-8")
    assert board_turn.known(str(path)) is None and board_turn.known(str(tmp_path / "нет.json")) is None
    assert Talks(path, print).turn is None

#!/usr/bin/env python3
"""Замки руля по запросу (``wheel.py``): 2×20 сообщений в секунду слушаем, только пока о руле спрашивают."""

from __future__ import annotations

import threading
from types import SimpleNamespace

from rob_box_telegram.wheel import LOCKS, WheelLocks


class Robot:
    """Узел, который умеет только подписки; ``say`` — сообщение замка с робота."""

    def __init__(self):
        self.subs = []

    def create_subscription(self, _type, topic, callback, _qos, callback_group=None):
        sub = SimpleNamespace(topic=topic, callback=callback)
        self.subs.append(sub)
        return sub

    def destroy_subscription(self, sub):
        self.subs.remove(sub)

    def say(self, topic, value):
        next(sub for sub in self.subs if sub.topic == topic).callback(SimpleNamespace(data=value))


def make(wait_s=0.0):
    robot, now = Robot(), [100.0]
    return robot, WheelLocks(robot, None, None, wait_s=wait_s, linger_s=15.0, clock=lambda: now[0]), now


def test_nobody_listens_until_somebody_asks():
    robot, wheel, _ = make()
    assert robot.subs == []
    wheel.look()
    wheel.look()
    assert [sub.topic for sub in robot.subs] == list(LOCKS)


def test_silence_is_not_a_free_wheel():
    robot, wheel, _ = make()
    first = wheel.look()
    assert (first.who, first.heard) == (None, False)
    robot.say("/teleop_lock", False)
    robot.say("/joystick_lock", False)
    free = wheel.look()
    assert (free.who, free.heard) == (None, True)


def test_the_raised_lock_names_the_driver_and_the_helmet_is_senior():
    robot, wheel, _ = make()
    wheel.look()
    robot.say("/joystick_lock", True)
    assert wheel.look().who == LOCKS["/joystick_lock"]
    robot.say("/teleop_lock", True)
    assert wheel.look().who == LOCKS["/teleop_lock"]
    robot.say("/teleop_lock", False)
    robot.say("/joystick_lock", False)
    assert wheel.look().who is None


def test_the_first_question_waits_for_the_answer():
    robot, wheel, _ = make(wait_s=5.0)
    threading.Timer(0.05, lambda: robot.say("/teleop_lock", True)).start()
    assert wheel.look().who == LOCKS["/teleop_lock"]


def test_subscriptions_go_away_with_the_questions_and_old_answers_are_forgotten():
    robot, wheel, now = make()
    wheel.look()
    robot.say("/teleop_lock", True)
    now[0] += 14.0
    wheel.reap()
    assert robot.subs, "спрашивали недавно"
    now[0] += 2.0
    wheel.reap()
    assert robot.subs == []
    assert wheel.look().heard is False, "прежний замок уже ничего не значит"

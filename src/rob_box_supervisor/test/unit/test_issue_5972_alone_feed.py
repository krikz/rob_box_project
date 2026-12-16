"""Тема режима «наедине» ТАРС (#5972): ``AloneFeed`` издаёт смену кадра сессии оператора - вход, продление, выход,
и «выключен», когда срок вышел сам (хост ТАРС ``Session.expire`` не зовёт)."""

import json

from rob_box_dialog import alone
from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import Session
from rob_box_supervisor.alone_mode import AloneFeed


class Clock:
    def __init__(self):
        self.now = 1_797_400_000.0

    def __call__(self):
        return self.now


def _feed():
    clock = Clock()
    session = Session("operator", clock=clock)
    sent = []
    feed = AloneFeed(session, sent.append, wall=clock)
    session.subscribe(feed.update)
    feed.update()
    return clock, session, feed, sent


def _sent(raw):
    return [json.loads(item) for item in raw]


def test_start_says_off_and_entry_says_on_with_the_deadline():
    clock, session, _feed_, raw = _feed()
    alone.apply(session, kn.ALONE_ON_KIND)
    got = _sent(raw)
    assert [m["on"] for m in got] == [False, True]
    assert got[-1]["until"] == clock.now + kn.ALONE_IDLE_S


def test_a_turn_in_the_mode_moves_the_deadline_and_exit_says_off():
    clock, session, _feed_, raw = _feed()
    alone.apply(session, kn.ALONE_ON_KIND)
    clock.now += 100
    alone.touch(session)
    alone.apply(session, kn.ALONE_OFF_KIND)
    got = _sent(raw)
    assert [m["on"] for m in got] == [False, True, True, False]
    assert got[2]["until"] == clock.now + kn.ALONE_IDLE_S


def test_the_deadline_passing_by_itself_says_off_on_the_tick():
    clock, session, feed, raw = _feed()
    alone.apply(session, kn.ALONE_ON_KIND)
    clock.now += kn.ALONE_IDLE_S + 1
    feed.update()  # тик хоста
    feed.update()  # повтор - ничего нового
    assert [m["on"] for m in _sent(raw)] == [False, True, False]

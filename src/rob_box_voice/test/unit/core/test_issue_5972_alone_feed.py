"""Темы режима «наедине» (#5972, ``core.alone_feed``): лента издаёт смену кадра сессии - вход, продление, выход, и
«выключен», когда срок вышел сам: у ТАРС по тику хоста (``Session.expire`` хост ТАРС не зовёт), у Личности по
``Session.expire`` хоста dialog_node."""

import json

from rob_box_dialog import alone
from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import Session
from rob_box_voice.core import alone_feed
from rob_box_voice.core.alone_feed import AloneFeed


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


def test_the_personalitys_mode_ends_by_the_hosts_expire_without_a_tick():
    """Хост Личности зовёт ``Session.expire`` раз в секунду: снятие кадра - событие сессии, лента издаёт «выключен»."""
    clock = Clock()
    session = Session("personality", clock=clock)
    sent = []
    alone_feed.follow(session, sent.append)
    alone.apply(session, kn.ALONE_ON_KIND)
    clock.now += kn.ALONE_IDLE_S + 1
    session.expire()
    assert [m["on"] for m in _sent(sent)] == [False, True, False]


def test_to_topic_publishes_the_json_as_a_string_message():
    published = []

    class Publisher:
        def publish(self, message):
            published.append(message)

    class String:
        def __init__(self, data):
            self.data = data

    alone_feed.to_topic(Publisher(), String)('{"on": false}')
    assert [m.data for m in published] == ['{"on": false}']


def test_the_topics_are_the_tars_and_the_personalitys():
    assert alone_feed.TARS_TOPIC == "/avatar/alone_mode"
    assert alone_feed.PERSONALITY_TOPIC == "/dialog/alone_mode"

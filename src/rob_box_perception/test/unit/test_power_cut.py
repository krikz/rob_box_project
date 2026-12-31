"""Просьба снять питание со всего робота: HTTP на своей плате -> команда плате датчиков -> её ответ."""

import json
import logging
import threading
import time
import urllib.error
import urllib.request

import pytest

from rob_box_perception import power_cut
from rob_box_perception.sensor_hub import messages as m
from rob_box_perception.sensor_hub.session import HubSession

from .sensor_hub.fake_hub import command_types, commands_in, FakeHub


class Node:
    """Поток узла: десять раз в секунду отдаёт просьбы плате и читает её ответы."""

    def __init__(self, cut, status=m.AckStatus.OK, plugged=True):
        self.cut, self.status, self.plugged = cut, status, plugged
        self.hub, self.session = FakeHub(), HubSession()
        self.session.feed(self.hub.info(), 0.0)
        self.sent = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.wait(0.02):
            self.cut.pass_on(self.session if self.plugged else None)
            for frame in commands_in(self.session.output(time.monotonic())):
                if frame.type == m.Cmd.POWER_OFF:
                    self.sent.append(frame.payload)
                    if self.status is not None:
                        self.answer(frame)

    def answer(self, frame):
        for message in self.session.feed(self.hub.ack(frame.type, frame.seq, self.status), 0.0):
            self.cut.answered(message)

    def stop(self):
        self._stop.set()
        self._thread.join()


def post(url, body):
    request = urllib.request.Request(url, data=body)
    try:
        with urllib.request.urlopen(request, timeout=5) as reply:
            return reply.status, json.loads(reply.read().decode('utf-8'))
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read().decode('utf-8'))


@pytest.fixture
def service():
    """Служба на свободном порту: просьбы и её адрес."""
    cut = power_cut.PowerCut()
    cut.listen('0', logging.getLogger('power_cut'))
    yield cut, f'http://127.0.0.1:{cut.server.server_address[1]}{power_cut.PATH}'
    cut.close()


def test_request_reaches_the_board_and_its_answer_comes_back(service):
    cut, url = service
    node = Node(cut)
    try:
        assert post(url, b'{"after_s": 75.2}') == (200, {'cut': True})
        assert post(url, b'{"after_s": 0}') == (200, {'cut': False}), 'отмена: питание остаётся'
    finally:
        node.stop()
    assert node.sent == [m.cmd_power_off(76)[1], m.cmd_cancel_power_off()[1]]


@pytest.mark.parametrize(
    'status, why',
    [
        (m.AckStatus.UNAVAILABLE, 'no_power_board'),
        (m.AckStatus.UNKNOWN_COMMAND, 'old_firmware'),
        (m.AckStatus.BAD_VALUE, 'status_3'),
        (None, 'hub_silent'),
    ],
)
def test_refusal_is_named(service, status, why):
    cut, url = service
    node = Node(cut, status=status)
    try:
        assert post(url, b'{"after_s": 76}') == (200, {'cut': False, 'why': why})
    finally:
        node.stop()


def test_without_the_board_the_answer_is_immediate(service):
    cut, url = service
    node = Node(cut, plugged=False)
    try:
        started = time.monotonic()
        assert post(url, b'{"after_s": 76}') == (200, {'cut': False, 'why': 'no_hub'})
        assert time.monotonic() - started < power_cut.ANSWER_TIMEOUT_S
    finally:
        node.stop()
    assert node.sent == []


def test_answer_that_came_too_late_is_not_taken_for_the_next_one():
    cut, session = power_cut.PowerCut(), HubSession()
    session.feed(FakeHub().info(), 0.0)
    assert cut.ask(76, timeout=0.01)['why'] == 'hub_silent'
    cut.pass_on(session)
    assert m.Cmd.POWER_OFF not in command_types(session.output(0.0)), 'просьба, которую не дождались, снята'
    cut.answered(m.Ack(m.Cmd.POWER_OFF, 1, m.AckStatus.OK))
    assert cut.ask(80, timeout=0.01)['why'] == 'hub_silent'


@pytest.mark.parametrize(
    'body', [b'', b'{', b'[1]', b'{}', b'{"after_s": "soon"}', b'{"after_s": -1}', b'{"after_s": 256}', b'{"after_s": 1e999}']
)
def test_broken_request_does_not_reach_the_board(service, body):
    cut, url = service
    node = Node(cut)
    try:
        assert post(url, body)[0] == 400
    finally:
        node.stop()
    assert node.sent == []


def test_other_paths_are_not_served(service):
    _, url = service
    assert post(url.replace(power_cut.PATH, '/power_off'), b'{"after_s": 5}')[0] == 404

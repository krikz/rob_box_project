"""Голова оператора в шлеме ведёт глаза робота: команда ``head_pose`` и тема ``/avatar/head_pose``."""

from __future__ import annotations

import asyncio
import math
import sys
import types

import pytest

from rob_box_quest.head_relay import LEAD_FRESH_S, HeadLead, HeadRelay
from rob_box_quest.server.head_cmd import json_cmd_head_pose, parse_head_pose
from rob_box_quest.server.session import ErrorCode
from rob_box_quest.server.ws_server import JSON_CMD_HANDLERS


class _Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def test_without_the_floor_the_first_head_leads_until_it_falls_silent():
    clock = _Clock()
    lead = HeadLead(clock)
    assert lead.takes("quest:a", None)
    clock.now += 0.1
    assert not lead.takes("quest:b", None)
    assert lead.takes("quest:a", None)
    clock.now += LEAD_FRESH_S + 0.1
    assert lead.takes("quest:b", None)


def test_the_floor_holder_takes_the_eyes_at_once_and_nobody_else_leads_meanwhile():
    clock = _Clock()
    lead = HeadLead(clock)
    assert lead.takes("quest:a", None)
    assert lead.takes("quest:b", "quest:b")
    assert not lead.takes("quest:a", "quest:b")
    assert not lead.takes("quest:a", "telegram:1")       # за рулём Telegram: в шлеме только смотрят


def test_messages_that_come_too_often_are_dropped():
    clock = _Clock()
    lead = HeadLead(clock)
    taken = 0
    for _ in range(90):                                  # секунда кадров шлема
        taken += lead.takes("quest:a", None)
        clock.now += 1 / 90
    assert 15 <= taken <= 20


@pytest.mark.parametrize(
    "payload, pose",
    [
        ({"left_deg": 30, "up_deg": -12.5}, (30.0, -12.5)),
        ({"left_deg": 190, "up_deg": 120}, (-170.0, 90.0)),
        ({"left_deg": "30", "up_deg": 0}, None),
        ({"left_deg": math.nan, "up_deg": 0}, None),
        ({"left_deg": True, "up_deg": 0}, None),
        ({"up_deg": 0}, None),
    ],
)
def test_parse_head_pose(payload, pose):
    assert parse_head_pose(payload) == pose


def _server(bridge, arbiter_holder=None, local_holder=None):
    errors = []

    async def send_error(ws, stream_id, code, message):
        errors.append(code)

    view = types.SimpleNamespace(holder_hint=lambda local: arbiter_holder or local)
    server = types.SimpleNamespace(
        bridge=bridge,
        _send_error=send_error,
        _arbiter_floor=view,
        _avatar_arbiter=types.SimpleNamespace(floor_holder=local_holder),
    )
    return server, errors


def _send(server, payload, client_id="quest:a"):
    session = types.SimpleNamespace(server_client_id=client_id, session_id="s1")
    asyncio.run(json_cmd_head_pose(server, object(), session, payload))


def test_the_command_reaches_the_relay_with_who_sent_it_and_who_holds_the_floor():
    turned = []
    server, errors = _server(types.SimpleNamespace(head=types.SimpleNamespace(turn=lambda *a: turned.append(a))), "quest:b")
    _send(server, {"cmd": "head_pose", "left_deg": 20, "up_deg": 5})
    assert turned == [("quest:a", "quest:b", 20.0, 5.0)] and errors == []


def test_garbage_is_answered_and_a_bridge_without_a_face_is_not_an_error():
    server, errors = _server(types.SimpleNamespace())
    _send(server, {"cmd": "head_pose", "left_deg": 20, "up_deg": 5})
    assert errors == []
    _send(server, {"cmd": "head_pose"})
    assert errors == [ErrorCode.BAD_PAYLOAD]


def test_the_command_never_touches_the_drive_or_its_watchdogs():
    calls = []

    class _Bridge:
        head = types.SimpleNamespace(turn=lambda *a: None)

        def __getattr__(self, name):
            calls.append(name)
            raise AttributeError(name)

    server, _ = _server(_Bridge())
    _send(server, {"cmd": "head_pose", "left_deg": 0, "up_deg": 0})
    assert calls == []


def test_the_command_is_registered():
    assert JSON_CMD_HANDLERS["head_pose"] is json_cmd_head_pose


def test_the_relay_publishes_radians_about_the_body_axes(monkeypatch):
    message = type("Vector3", (), {"x": 0.0, "y": 0.0, "z": 0.0})
    monkeypatch.setitem(sys.modules, "geometry_msgs", types.ModuleType("geometry_msgs"))
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", types.SimpleNamespace(Vector3=message))
    qos = types.SimpleNamespace(
        QoSProfile=lambda **kw: kw, ReliabilityPolicy=types.SimpleNamespace(BEST_EFFORT="best effort")
    )
    monkeypatch.setitem(sys.modules, "rclpy", types.ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    sent, made = [], []

    def create_publisher(message_type, topic, profile):
        made.append((message_type, topic, profile))
        return types.SimpleNamespace(publish=sent.append)

    clock = _Clock()
    relay = HeadRelay(types.SimpleNamespace(create_publisher=create_publisher), clock)
    assert made == [(message, "/avatar/head_pose", {"depth": 1, "reliability": "best effort"})]
    assert relay.turn("quest:a", None, 90.0, 10.0)
    (msg,) = sent
    assert (msg.x, msg.y, msg.z) == pytest.approx((0.0, math.radians(-10.0), math.pi / 2))
    assert not relay.turn("quest:b", None, 0.0, 0.0) and len(sent) == 1

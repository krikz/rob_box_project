"""Лица для экрана «ЛИЦА» (ADR-0135, #6033): FacesRelay и команды face_list / face_photo без ROS."""

from __future__ import annotations

import asyncio
import base64
import json
from types import SimpleNamespace

from rob_box_quest import faces_relay as fr
from rob_box_quest.server.faces_cmd import json_cmd_face_list, json_cmd_face_photo


class FakeFuture:
    def __init__(self) -> None:
        self.callbacks = []
        self.value = None
        self.error = None

    def add_done_callback(self, callback) -> None:
        self.callbacks.append(callback)

    def result(self):
        if self.error is not None:
            raise self.error
        return self.value

    def complete(self, value=None, error=None) -> None:
        self.value = value
        self.error = error
        for callback in self.callbacks:
            callback(self)


class FakeClient:
    def __init__(self) -> None:
        self.calls = []
        self.forgotten = []

    def call_async(self, request):
        future = FakeFuture()
        self.calls.append((request, future))
        return future

    def remove_pending_request(self, future) -> None:
        self.forgotten.append(future)


class FakeNode:
    def __init__(self) -> None:
        self.client = FakeClient()
        self.created = []

    def create_client(self, srv_type, name):
        self.created.append((srv_type, name))
        return self.client


class FakeTimer:
    made = []

    def __init__(self, seconds, function) -> None:
        self.seconds = seconds
        self.function = function
        self.cancelled = False
        self.daemon = False
        FakeTimer.made.append(self)

    def start(self) -> None:
        pass

    def cancel(self) -> None:
        self.cancelled = True

    def fire(self) -> None:
        if not self.cancelled:
            self.function()


class People:
    class Request(SimpleNamespace):
        pass


def response(ok=True, reason="", data=None, jpeg=b""):
    return SimpleNamespace(ok=ok, reason=reason, data_json=json.dumps(data or {}), jpeg=list(jpeg))


def make_relay():
    FakeTimer.made = []
    node = FakeNode()
    relay = fr.FacesRelay(node, people_type=People, shrink=lambda jpeg: jpeg[:2], timer=FakeTimer)
    return relay, node


def test_relay_calls_the_owner_service_by_its_full_name() -> None:
    _, node = make_relay()
    assert node.created == [(People, "/perception/people")]


def test_list_reply_carries_owner_rows_and_counts() -> None:
    relay, node = make_relay()
    replies = []
    relay.request_list("today", replies.append)
    request, future = node.client.calls[0]
    assert (request.op, request.filter) == (fr.OP_LIST, "today")
    rows = [{"id": "a1b2c3d4", "name": "Вася", "encounters": 3}, "мусор"]
    future.complete(response(data={"people": rows, "total": 5, "shown": 1}))
    event = replies[0]
    assert (event["type"], event["ok"], event["filter"]) == ("face_list", True, "today")
    assert event["people"] == [rows[0]]
    assert (event["total"], event["shown"]) == (5, 1)
    assert FakeTimer.made[0].cancelled


def test_photo_reply_is_shrunk_base64_with_name() -> None:
    relay, node = make_relay()
    replies = []
    relay.request_photo("A1B2C3D4", replies.append)
    request, future = node.client.calls[0]
    assert (request.op, request.person_id) == (fr.OP_PHOTO, "a1b2c3d4")
    future.complete(response(data={"name": "Вася"}, jpeg=b"\xff\xd8\xff\xe0"))
    event = replies[0]
    assert event["ok"] and event["person_id"] == "a1b2c3d4" and event["name"] == "Вася"
    assert base64.b64decode(event["jpeg_b64"]) == b"\xff\xd8"


def test_owner_refusal_passes_its_reason() -> None:
    relay, node = make_relay()
    replies = []
    relay.request_photo("a1b2c3d4", replies.append)
    node.client.calls[0][1].complete(response(ok=False, reason="exhibition_mode"))
    assert replies[0]["ok"] is False and replies[0]["reason"] == "exhibition_mode"
    assert "jpeg_b64" not in replies[0]


def test_silent_service_gets_timeout_once_and_late_answer_is_dropped() -> None:
    relay, node = make_relay()
    replies = []
    relay.request_list("all", replies.append)
    future = node.client.calls[0][1]
    FakeTimer.made[0].fire()
    future.complete(response(data={"people": []}))
    assert [event.get("reason") for event in replies] == ["timeout"]
    assert node.client.forgotten == [future]
    # Слот освободился: следующий вызов идёт.
    relay.request_list("all", replies.append)
    assert len(node.client.calls) == 2


def test_failed_call_is_reported() -> None:
    relay, node = make_relay()
    replies = []
    relay.request_list("today", replies.append)
    node.client.calls[0][1].complete(error=RuntimeError("boom"))
    assert replies[0]["reason"] == "call_failed"


def test_calls_in_flight_are_limited() -> None:
    relay, node = make_relay()
    replies = []
    for _ in range(fr.MAX_IN_FLIGHT + 1):
        relay.request_photo("a1b2c3d4", replies.append)
    assert len(node.client.calls) == fr.MAX_IN_FLIGHT
    assert replies == [replies[0]] and replies[0]["reason"] == "busy"


def test_bad_filter_and_bad_id_are_refused_without_a_call() -> None:
    relay, node = make_relay()
    replies = []
    relay.request_list("yesterday", replies.append)
    relay.request_photo("не id", replies.append)
    assert [event["reason"] for event in replies] == ["bad_filter", "bad_id"]
    assert node.client.calls == []


def test_without_message_type_relay_is_unavailable(monkeypatch) -> None:
    monkeypatch.setattr(fr, "_people_type", lambda: None)
    node = FakeNode()
    relay = fr.FacesRelay(node)
    replies = []
    relay.request_list("today", replies.append)
    assert node.created == []
    assert replies[0]["ok"] is False and replies[0]["reason"] == "unavailable"


class FakeServer:
    def __init__(self, faces=None) -> None:
        self.bridge = SimpleNamespace(faces=faces) if faces is not None else SimpleNamespace()
        self.sent = []

    def _schedule_ws_send(self, ws, body) -> None:
        self.sent.append((ws, body))


class FakeRelay:
    def __init__(self) -> None:
        self.asked = []

    def request_list(self, flt, reply) -> None:
        self.asked.append(("list", flt))
        reply({"type": "face_list", "ok": True, "filter": flt, "people": []})

    def request_photo(self, person_id, reply) -> None:
        self.asked.append(("photo", person_id))


def test_commands_hand_requests_to_the_relay_and_answer_the_same_socket() -> None:
    relay = FakeRelay()
    server = FakeServer(relay)
    asyncio.run(json_cmd_face_list(server, "ws1", None, {"cmd": "face_list"}))
    asyncio.run(json_cmd_face_photo(server, "ws1", None, {"cmd": "face_photo", "person_id": "a1b2c3d4"}))
    assert relay.asked == [("list", "today"), ("photo", "a1b2c3d4")]
    assert server.sent == [("ws1", {"type": "face_list", "ok": True, "filter": "today", "people": []})]


def test_bridge_without_faces_answers_unavailable() -> None:
    server = FakeServer()
    asyncio.run(json_cmd_face_list(server, "ws1", None, {"cmd": "face_list", "filter": "all"}))
    asyncio.run(json_cmd_face_photo(server, "ws1", None, {"cmd": "face_photo", "person_id": 7}))
    reasons = [(body["type"], body["reason"]) for _, body in server.sent]
    assert reasons == [("face_list", "unavailable"), ("face_photo", "unavailable")]


def test_node_hands_faces_relay_to_the_server_bridge() -> None:
    """Мост сервера — QuestBridge, не узел: обработчики face_* ищут ``server.bridge.faces`` (консоль площадки 16.12 18:41Z
    отвечала «unavailable», пока узел держал FacesRelay только у себя)."""
    from pathlib import Path

    # Текстом: узел без ROS-сообщений не импортируется.
    source = (Path(fr.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    assert "self.faces = FacesRelay(self)" in source
    assert "self.bridge.faces = self.faces" in source
    assert source.index("self.bridge.faces = self.faces") > source.index("self.ws_server.bridge = self.bridge")

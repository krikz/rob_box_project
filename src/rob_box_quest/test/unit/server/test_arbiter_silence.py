"""Консоль площадки и молчащий арбитр (#5621).

Срок свежести снимка ``/avatar/state`` (``arbiter_state_max_age_s > 0``) включает стек площадки: арбитр робота слышен
только через линк. Без свежего снимка руль неизвестен — узел его не выдаёт, не держит и не рассылает устаревшее
состояние. Со сроком 0 (консоль на роботе) всё остаётся как было.

Запуск:
    PYTHONPATH=src/rob_box_quest pytest src/rob_box_quest/test/unit/server/test_arbiter_silence.py -v
"""

from __future__ import annotations

import asyncio
import json
import time

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

from rob_box_quest.core.floor import ArbiterFloorView, AvatarFloorSnapshot, make_server_client_id
from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server.arbiter_watch import ARBITER_SILENT
from rob_box_quest.server.session import ErrorCode
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, apply_arbiter_state, build_app

pytestmark = pytest.mark.asyncio

MAX_AGE_S = 3.0
STATE_PAYLOAD = b"\x80"  # пустая карта msgpack: содержимое кадра сервер не разбирает


class _Clock:
    """Часы вида арбитра: срок свежести истекает по команде теста, а не по настоящему времени."""

    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class _SpyBridge(NoOpBridge):
    """Мост, который помнит, что узел опубликовал роботу и о чём спросил супервизор."""

    def __init__(self) -> None:
        super().__init__()
        self.twists: list[tuple[float, float]] = []
        self.heartbeats: list[str] = []
        self.acquire_calls: list[tuple[str, str]] = []

    def publish_quest(self, linear: float, angular: float) -> None:
        self.twists.append((linear, angular))

    def relay_teleop_heartbeat(self, client_id: str, ts_ms: int, seq: int) -> None:
        self.heartbeats.append(client_id)

    def supervisor_acquire_floor(self, client_id: str, floor: str) -> dict:
        self.acquire_calls.append((client_id, floor))
        return {"granted": True, "applied": True, "reason": "granted"}


@pytest.fixture
def fixed_pin(monkeypatch):
    pin = "123456"
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", pin)
    return pin


def _site_server(pin: str, bridge: NoOpBridge, clock: _Clock) -> WSSServer:
    """Сервер консоли площадки: срок свежести включён, часы вида — у теста."""
    server = WSSServer(bridge=bridge, pin=pin, require_teleop_floor=True, arbiter_state_max_age_s=MAX_AGE_S)
    assert server._arbiter_floor.requires_arbiter is True
    assert server._arbiter_floor.max_age_s == MAX_AGE_S
    server._arbiter_floor = ArbiterFloorView(max_age_s=MAX_AGE_S, now_fn=clock)
    return server


async def _enter(client, pin: str) -> tuple:
    """Вход подпротоколом v2. Возвращает сокет и тело ``WELCOME``."""
    ws = await client.ws_connect("/quest", protocols=("robbox-quest-v2",))
    hello = {"client_version": "0.1.0", "capabilities": ["webxr"], "session_pin": pin}
    await ws.send_bytes(encode_frame(FrameType.HELLO, 0, json.dumps(hello).encode("utf-8")))
    while True:
        msg = await ws.receive(timeout=1.0)
        assert msg.type == WSMsgType.BINARY, f"до WELCOME пришло {msg.type}"
        ftype, _sid, payload = decode_frame(msg.data)
        if ftype == FrameType.WELCOME:
            return ws, json.loads(payload.decode("utf-8"))


async def _send_cmd(ws, body: dict) -> None:
    await ws.send_bytes(encode_frame(FrameType.JSON_CMD, 0, json.dumps(body).encode("utf-8")))


async def _send_twist(ws, seq: int = 1) -> None:
    await _send_cmd(
        ws,
        {
            "cmd": "teleop_twist",
            "ts_ms": int(time.time() * 1000),
            "seq": seq,
            "linear": {"x": 0.3, "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
            "deadman": True,
        },
    )


async def _frames_for(ws, seconds: float) -> list[tuple]:
    """Кадры сервера за ``seconds`` без служебного ``heartbeat``: (тип кадра, тело JSON или None).

    Пока читает, шлёт ping: сторож сеанса (0,6 с) не должен закрыть сокет посреди теста.
    """
    seen: list[tuple] = []
    deadline = time.monotonic() + seconds
    last_ping = 0.0
    while time.monotonic() < deadline:
        if time.monotonic() - last_ping > 0.15:
            await _send_cmd(ws, {"cmd": "ping", "ts_ms": int(time.time() * 1000)})
            last_ping = time.monotonic()
        try:
            msg = await ws.receive(timeout=0.05)
        except asyncio.TimeoutError:
            continue
        if msg.type != WSMsgType.BINARY:
            continue
        ftype, _sid, payload = decode_frame(msg.data)
        body = None
        if ftype in (FrameType.JSON_EVENT, FrameType.ERROR):
            body = json.loads(payload.decode("utf-8"))
            if body.get("type") in ("heartbeat", "pong"):
                continue
        seen.append((ftype, body))
    return seen


def _events(frames: list[tuple], event_type: str) -> list[dict]:
    return [body for ftype, body in frames if ftype == FrameType.JSON_EVENT and body.get("type") == event_type]


def _errors(frames: list[tuple]) -> list[dict]:
    return [body for ftype, body in frames if ftype == FrameType.ERROR]


def _state_updates(frames: list[tuple]) -> int:
    return sum(1 for ftype, _body in frames if ftype == FrameType.STATE_UPDATE)


# ── вход ────────────────────────────────────────────────────────────────────


async def test_welcome_without_arbiter_says_silent_and_names_no_holder(fixed_pin):
    """Линк до робота лежит, снимков арбитра не было: руль неизвестен, узел его сам не выдаёт.

    До #5621 ``WELCOME`` называл держателем вошедший сеанс — клик стика давал ``ARM`` без связи с роботом.
    """
    server = _site_server(fixed_pin, _SpyBridge(), _Clock())
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)

        assert welcome["arbiter_silent"] is True
        assert welcome["teleop_floor_held_by"] is None
        assert server._avatar_arbiter.floor_holder is None, "запись руля в узле на площадке не ведётся"
        await ws.close()


async def test_welcome_with_a_fresh_snapshot_answers_for_the_arbiter(fixed_pin):
    clock = _Clock()
    server = _site_server(fixed_pin, _SpyBridge(), clock)
    async with TestClient(TestServer(build_app(server))) as client:
        server.update_floor_cache(AvatarFloorSnapshot(teleop_holder="telegram:7"))
        clock.advance(1.0)
        ws, welcome = await _enter(client, fixed_pin)

        assert welcome["arbiter_silent"] is False
        assert welcome["teleop_floor_held_by"] == "telegram:7"
        await ws.close()


async def test_robot_console_is_unchanged(fixed_pin):
    """Срок свежести 0 — консоль на роботе: руль при входе записан в узле, о молчании арбитра никто не говорит."""
    server = WSSServer(bridge=_SpyBridge(), pin=fixed_pin, require_teleop_floor=True)
    assert server._arbiter_floor.requires_arbiter is False
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)
        me = make_server_client_id(welcome["session_id"])

        assert welcome["arbiter_silent"] is False
        assert welcome["teleop_floor_held_by"] == me
        assert server._avatar_arbiter.floor_holder == me

        frames = await _frames_for(ws, 0.5)
        assert _events(frames, ARBITER_SILENT) == []
        await ws.close()


# ── шлюз руля ────────────────────────────────────────────────────────────────


async def test_twist_without_arbiter_is_dropped(fixed_pin):
    """Арбитра не слышно: команда движения роботу не публикуется. Ошибкой узел не отвечает — о молчании клиент
    знает из ``WELCOME`` (и из события, если арбитр замолчал посреди сеанса)."""
    bridge = _SpyBridge()
    server = _site_server(fixed_pin, bridge, _Clock())
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)
        assert welcome["arbiter_silent"] is True

        await _send_twist(ws)
        frames = await _frames_for(ws, 0.3)

        assert bridge.twists == [], "команда движения без арбитра роботу не публикуется"
        assert bridge.heartbeats == []
        assert _errors(frames) == []
        await ws.close()


async def test_twist_passes_for_the_holder_named_by_a_fresh_snapshot(fixed_pin):
    bridge = _SpyBridge()
    clock = _Clock()
    server = _site_server(fixed_pin, bridge, clock)
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)
        me = make_server_client_id(welcome["session_id"])
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=me))
        clock.advance(1.0)

        await _send_twist(ws)
        frames = await _frames_for(ws, 0.3)

        assert bridge.twists == [(0.3, 0.0)]
        assert bridge.heartbeats == [me], "twist держателя — он же heartbeat для сторожа арбитра"
        assert _errors(frames) == []
        await ws.close()


@pytest.mark.parametrize("new_holder", [None, "telegram:7"])
async def test_twist_in_flight_after_the_floor_was_lost_is_dropped_silently(fixed_pin, new_holder):
    """Арбитр снял руль или отдал другому, а команды клиента ещё в пути: их не публикуют и ошибкой не отвечают.

    О потере клиент уже извещён (``floor_lost`` и состояние). Ошибка пришла бы после них и дописала на плитку
    второе пояснение — «руль у другого» поверх настоящей причины.
    """
    bridge = _SpyBridge()
    clock = _Clock()
    server = _site_server(fixed_pin, bridge, clock)
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)
        me = make_server_client_id(welcome["session_id"])
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=me))
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=new_holder))
        lost_frames = await _frames_for(ws, 0.2)
        assert len(_events(lost_frames, "floor_lost")) == 1

        await _send_twist(ws)
        frames = await _frames_for(ws, 0.3)

        assert bridge.twists == []
        assert _errors(frames) == []
        await ws.close()


# ── арбитр замолчал посреди сеанса ───────────────────────────────────────────


async def test_arbiter_going_silent_tells_the_holder_then_everyone(fixed_pin):
    """Срок свежести истёк: держателю — ``floor_lost`` и следом ``arbiter_silent``; остальным — ``arbiter_silent``.

    Роботу уходит нулевой twist: если линк жив, а молчит сам арбитр, последняя команда стика не должна доехать
    до ``twist_mux`` ещё раз.
    """
    bridge = _SpyBridge()
    clock = _Clock()
    server = _site_server(fixed_pin, bridge, clock)
    async with TestClient(TestServer(build_app(server))) as client:
        holder_ws, holder_welcome = await _enter(client, fixed_pin)
        other_ws, _other_welcome = await _enter(client, fixed_pin)
        holder = make_server_client_id(holder_welcome["session_id"])
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=holder))
        await asyncio.gather(_frames_for(holder_ws, 0.2), _frames_for(other_ws, 0.2))

        clock.advance(MAX_AGE_S + 0.5)
        holder_frames, other_frames = await asyncio.gather(
            _frames_for(holder_ws, 0.7), _frames_for(other_ws, 0.7)
        )

        told_holder = [body["type"] for _ftype, body in holder_frames if body is not None]
        assert told_holder == ["floor_lost", ARBITER_SILENT], "сначала потеря руля, затем причина для всех"
        assert _events(holder_frames, "floor_lost")[0]["reason"] == ARBITER_SILENT
        assert _events(holder_frames, ARBITER_SILENT)[0]["silent_ms"] == 3500
        assert [body["type"] for _ftype, body in other_frames if body is not None] == [ARBITER_SILENT]
        assert bridge.twists == [(0.0, 0.0)]

        await _send_twist(holder_ws)
        late_frames = await _frames_for(holder_ws, 0.2)
        assert bridge.twists == [(0.0, 0.0)], "после молчания команды прежнего держателя роботу не идут"
        assert _errors(holder_frames + late_frames) == [], "о молчании говорит событие, а не ошибка на twist"
        await holder_ws.close()
        await other_ws.close()


async def test_silence_noticed_by_a_twist_still_reads_loss_first_and_no_error(fixed_pin):
    """Срок истёк между тиками сеанса, и первым его заметил шлюз руля на очередном twist держателя.

    Клиент и тут получает ``floor_lost``, затем ``arbiter_silent`` — и никакого ``ERROR`` на сам twist. На стенде
    13.12.2026 ошибка на twist обгоняла событие на 28 мс: она уходила сразу, а события — через очередь отправки.
    """
    bridge = _SpyBridge()
    clock = _Clock()
    server = _site_server(fixed_pin, bridge, clock)
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)
        me = make_server_client_id(welcome["session_id"])
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=me))
        await _frames_for(ws, 0.15)
        bridge.twists.clear()

        clock.advance(MAX_AGE_S + 0.1)
        await _send_twist(ws)
        frames = await _frames_for(ws, 0.5)

        assert [body["type"] for ftype, body in frames if ftype == FrameType.JSON_EVENT] == ["floor_lost", ARBITER_SILENT]
        assert _errors(frames) == []
        assert bridge.twists == [(0.0, 0.0)], "вместо команды стика роботу ушёл один нулевой twist"
        await ws.close()


async def test_silence_with_a_foreign_holder_sends_no_zero_twist(fixed_pin):
    """Руль держал не наш сеанс (Telegram): нулевой twist консоль от себя не шлёт, ``floor_lost`` слать некому."""
    bridge = _SpyBridge()
    clock = _Clock()
    server = _site_server(fixed_pin, bridge, clock)
    async with TestClient(TestServer(build_app(server))) as client:
        ws, _welcome = await _enter(client, fixed_pin)
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder="telegram:7"))
        await _frames_for(ws, 0.2)

        clock.advance(MAX_AGE_S + 0.5)
        frames = await _frames_for(ws, 0.5)

        assert [body["type"] for _ftype, body in frames if body is not None] == [ARBITER_SILENT]
        assert bridge.twists == []
        await ws.close()


async def test_stale_snapshot_is_not_resent_by_keepalive(fixed_pin, monkeypatch):
    """Keep-alive рассылает снимок арбитра, только пока он свеж.

    До #5621 последний снимок («руль наш») уходил клиенту раз в секунду, сколько бы ему ни было.
    """
    monkeypatch.setattr("rob_box_quest.server.ws_server.STATE_UPDATE_KEEPALIVE_S", 0.05)
    clock = _Clock()
    server = _site_server(fixed_pin, _SpyBridge(), clock)
    async with TestClient(TestServer(build_app(server))) as client:
        ws, _welcome = await _enter(client, fixed_pin)
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=None))
        assert _state_updates(await _frames_for(ws, 0.4)) >= 3, "пока снимок свеж, keep-alive идёт"

        clock.advance(MAX_AGE_S + 0.5)
        await _frames_for(ws, 0.3)
        assert _state_updates(await _frames_for(ws, 0.4)) == 0
        await ws.close()


async def test_first_snapshot_after_silence_brings_the_state_back_without_a_second_loss(fixed_pin):
    clock = _Clock()
    server = _site_server(fixed_pin, _SpyBridge(), clock)
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)
        me = make_server_client_id(welcome["session_id"])
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=me))
        clock.advance(MAX_AGE_S + 0.5)
        silent_frames = await _frames_for(ws, 0.5)
        assert len(_events(silent_frames, "floor_lost")) == 1

        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=None))
        frames = await _frames_for(ws, 0.3)

        assert _state_updates(frames) >= 1, "STATE_UPDATE — знак клиенту, что арбитр снова слышен"
        assert _events(frames, "floor_lost") == [], "о потере держатель извещён в момент молчания"
        assert _events(frames, ARBITER_SILENT) == []

        second_ws, second_welcome = await _enter(client, fixed_pin)
        assert second_welcome["arbiter_silent"] is False
        assert second_welcome["teleop_floor_held_by"] is None
        await second_ws.close()
        await ws.close()


# ── заявка на руль ───────────────────────────────────────────────────────────


async def test_acquire_is_refused_at_once_while_the_arbiter_is_silent(fixed_pin):
    """Заявку передать некому: отказ сразу, супервизор не вызывается (вызов ушёл бы в тот же стоящий линк)."""
    bridge = _SpyBridge()
    server = _site_server(fixed_pin, bridge, _Clock())
    async with TestClient(TestServer(build_app(server))) as client:
        ws, _welcome = await _enter(client, fixed_pin)

        await _send_cmd(ws, {"cmd": "avatar_acquire_floor", "ts_ms": int(time.time() * 1000), "kind": "teleop"})
        frames = await _frames_for(ws, 0.4)

        assert bridge.acquire_calls == []
        assert _errors(frames) == [{"code": ErrorCode.FLOOR_HELD, "message": ARBITER_SILENT}]
        await ws.close()


async def test_acquire_goes_to_the_arbiter_when_it_is_heard(fixed_pin):
    bridge = _SpyBridge()
    server = _site_server(fixed_pin, bridge, _Clock())
    async with TestClient(TestServer(build_app(server))) as client:
        ws, welcome = await _enter(client, fixed_pin)
        me = make_server_client_id(welcome["session_id"])
        apply_arbiter_state(server, STATE_PAYLOAD, AvatarFloorSnapshot(teleop_holder=None))

        await _send_cmd(ws, {"cmd": "avatar_acquire_floor", "ts_ms": int(time.time() * 1000), "kind": "teleop"})
        frames = await _frames_for(ws, 0.4)

        assert bridge.acquire_calls == [(me, "teleop")]
        assert _errors(frames) == []
        await ws.close()

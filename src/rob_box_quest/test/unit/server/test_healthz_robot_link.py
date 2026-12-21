"""/healthz консоли отдаёт связь с роботом — по ней сторож площадки решает, перезапускать ли ворота (#5847).

Сторож (``docker/site/scripts/site_gate_watchdog.py``) не опрашивает админку роутера: опрос таблиц zenohd 1.10 во время
объявлений вешает роутер (eclipse-zenoh/zenoh#2581, 15.12.2026 — 19 минут на площадке). Слышен ли робот и видна ли
служба руля, он спрашивает у консоли — она это знает сама (одометрия робота, ``ServiceWatch`` из #5817).

Запуск:
    PYTHONPATH=src/rob_box_quest pytest src/rob_box_quest/test/unit/server/test_healthz_robot_link.py -v
"""

from __future__ import annotations

import pytest
from aiohttp.test_utils import TestClient, TestServer

from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, build_app
from rob_box_quest.streams.status import StatusAggregator

PIN = "246810"


@pytest.mark.asyncio
async def test_healthz_reports_the_robot_link_from_the_status_aggregator():
    status = StatusAggregator()
    status.update_velocity(0.1, 0.0, now_monotonic=100.0)
    status.set_supervisor_service("missing")
    server = WSSServer(bridge=NoOpBridge(), pin=PIN)
    app = build_app(server, robot_health=lambda: status.link_health(now_monotonic=102.5))
    async with TestClient(TestServer(app)) as client:
        response = await client.get("/healthz")
        body = await response.json()
    assert response.status == 200
    assert body["status"] == "ok"
    assert body["robot"] == {
        "age_ms": 2500,
        "supervisor_service": "missing",
        "dock_service": "unknown",
        "type_mismatch": [],
    }


@pytest.mark.asyncio
async def test_healthz_without_a_source_keeps_its_old_shape():
    server = WSSServer(bridge=NoOpBridge(), pin=PIN)
    async with TestClient(TestServer(build_app(server))) as client:
        body = await (await client.get("/healthz")).json()
    assert body["status"] == "ok"
    assert "robot" not in body and "hil" not in body


@pytest.mark.asyncio
async def test_healthz_reports_the_hil_stand_for_the_site_watchdog():
    """Робот на стенде HIL — одометрия молчит по замыслу стенда; сторож площадки читает это здесь (#6565)."""
    server = WSSServer(bridge=NoOpBridge(), pin=PIN)
    app = build_app(
        server,
        robot_health=lambda: {"age_ms": 68000, "supervisor_service": "ok", "type_mismatch": []},
        hil_health=lambda: {"on": True, "world": "building_recess", "since": 1797550000.0},
    )
    async with TestClient(TestServer(app)) as client:
        body = await (await client.get("/healthz")).json()
    assert body["hil"] == {"on": True, "world": "building_recess", "since": 1797550000.0}
    assert body["robot"]["age_ms"] == 68000


def test_link_health_before_any_odometry_says_the_robot_was_never_heard():
    status = StatusAggregator()
    assert status.link_health(now_monotonic=5.0) == {
        "age_ms": -1,
        "supervisor_service": "unknown",
        "dock_service": "unknown",
        "type_mismatch": [],
    }


def test_link_health_says_whether_the_docking_server_is_seen():
    """Станция без шлема: проверка после выкатки читает видимость сервера стыковки в /healthz (#6302)."""
    status = StatusAggregator()
    status.set_dock_service("missing")
    assert status.link_health(now_monotonic=5.0)["dock_service"] == "missing"
    status.set_dock_service("ok")
    assert status.link_health(now_monotonic=5.0)["dock_service"] == "ok"


def test_link_health_names_the_topics_with_another_message_version():
    """Темы, которые молча не идут из-за разных версий сообщения, — оператору в /healthz (#6302)."""
    status = StatusAggregator()
    status.set_type_mismatch(("/teleop_heartbeat", "/voice/speech/event"))
    assert status.link_health(now_monotonic=5.0)["type_mismatch"] == ["/teleop_heartbeat", "/voice/speech/event"]
    status.set_type_mismatch(())
    assert status.link_health(now_monotonic=5.0)["type_mismatch"] == []


def test_robot_status_carries_how_many_topics_have_another_message_version():
    """Мостику — число: ячейка «ВЕРСИИ» таблицы статуса. Имена остаются в /healthz и в журнале узла (#6302)."""
    import msgpack

    status = StatusAggregator()
    assert msgpack.unpackb(status.payload(), raw=False)["type_mismatch_count"] == 0
    status.set_type_mismatch(("/teleop_heartbeat", "/voice/speech/event", "/supervisor/execute"))
    assert msgpack.unpackb(status.payload(), raw=False)["type_mismatch_count"] == 3
    status.set_type_mismatch(())
    assert msgpack.unpackb(status.payload(), raw=False)["type_mismatch_count"] == 0

"""Потоки без источника: честный отказ подписки и признак в stream_list (issue #5752)."""

from __future__ import annotations

from types import SimpleNamespace

from rob_box_core.bridge_protocol import STREAMS, StreamKind

from rob_box_quest.server import stream_sources as ss

# Что узел консоли отдаёт по требованию (QuestNode._camera_factories): камеры из ROS и слои навигации.
_DEMAND = ("camera_rear", "camera_ceiling", "camera_oak_depth", "nav_path", "costmap_local", "nav_local_path")
# Потоки каталога без источника на консоли — так их видела проба 14.12 (camera_front, camera_oak_color) и Phase 2.
_NO_SOURCE = {"camera_front", "lidar_3d", "person_detections"}


def _sources(failed=()):
    return ss.StreamSources(
        served=(*_DEMAND, *ss.ROS_STREAMS_ALWAYS),
        direct=("camera_oak_color",),
        direct_failed=lambda name: name in failed,
    )


def _session(state="authenticated"):
    return SimpleNamespace(state=SimpleNamespace(value=state))


def test_every_catalog_stream_is_classified() -> None:
    """Новый поток каталога без решения «есть ли у консоли источник» — красный тест, а не тихий ack без кадров."""
    sources = _sources()
    for spec in STREAMS:
        name = spec.ui_name
        known = name in _NO_SOURCE or sources.has_source(name)
        assert known, name
        if name in _NO_SOURCE:
            assert not sources.has_source(name), name
    direct = {spec.ui_name for spec in STREAMS if spec.kind == StreamKind.CAMERA_DIRECT}
    assert direct == {"camera_oak_color"}


def test_direct_camera_has_source_until_its_open_failed() -> None:
    assert _sources().has_source("camera_oak_color")
    assert not _sources(failed={"camera_oak_color"}).has_source("camera_oak_color")


def test_subscribe_to_stream_without_source_is_nacked() -> None:
    server = SimpleNamespace(stream_sources=_sources(failed={"camera_oak_color"}))
    assert ss.no_source_nack(server, _session(), {"topic": "camera_front"}) == {
        "type": "subscribe_nack",
        "topic": "camera_front",
        "reason": "no_source",
    }
    assert ss.no_source_nack(server, _session(), {"topic": "camera_oak_color"})["reason"] == "no_source"
    # С источником — подписку разбирает сервер, как раньше.
    assert ss.no_source_nack(server, _session(), {"topic": "camera_rear"}) is None


def test_nack_leaves_other_errors_to_the_server() -> None:
    server = SimpleNamespace(stream_sources=_sources())
    assert ss.no_source_nack(server, _session("connected"), {"topic": "camera_front"}) is None
    assert ss.no_source_nack(server, _session(), {"topic": "нет такого"}) is None
    assert ss.no_source_nack(server, _session(), {"topic": 5}) is None
    assert ss.no_source_nack(server, _session(), ["camera_front"]) is None
    # Без правила (тесты сервера, старый узел) — всё «есть».
    assert ss.no_source_nack(SimpleNamespace(), _session(), {"topic": "camera_front"}) is None


def test_stream_list_marks_streams_with_and_without_source() -> None:
    items = [{"topic": "camera_rear"}, {"topic": "camera_front"}]
    server = SimpleNamespace(stream_sources=_sources())
    assert ss.with_sources(server, items) == [
        {"topic": "camera_rear", "has_source": True},
        {"topic": "camera_front", "has_source": False},
    ]
    assert ss.with_sources(SimpleNamespace(), items) == items

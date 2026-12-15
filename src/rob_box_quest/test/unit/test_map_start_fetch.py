"""Карта для консоли, вставшей позже rtabmap: просить ``get_map``, пока карты нет (issue #5657)."""

import sys
import types
from types import SimpleNamespace

import pytest

from rob_box_quest.map_start_fetch import (
    FIRST_REQUEST_AFTER_S,
    GET_MAP_SERVICE,
    REPLY_TIMEOUT_S,
    RETRY_AFTER_S,
    MapStartFetch,
    MapStartFetcher,
    usable_grid,
)


def _grid(width: int = 4, height: int = 3, cells: int | None = None) -> SimpleNamespace:
    count = width * height if cells is None else cells
    return SimpleNamespace(info=SimpleNamespace(width=width, height=height), data=[0] * count)


# ─────────────── правило «когда просить» ───────────────


def test_first_request_only_after_the_latched_map_had_its_chance() -> None:
    policy = MapStartFetch(started_at=100.0)
    assert not policy.should_request(100.0 + FIRST_REQUEST_AFTER_S - 0.1, has_map=False)
    assert policy.should_request(100.0 + FIRST_REQUEST_AFTER_S, has_map=False)


def test_never_asks_when_the_map_is_already_there() -> None:
    policy = MapStartFetch(started_at=0.0)
    for now in (5.0, 30.0, 300.0):
        assert not policy.should_request(now, has_map=True)


def test_one_request_in_flight_and_the_next_one_only_after_the_retry_period() -> None:
    policy = MapStartFetch(started_at=0.0)
    assert policy.should_request(5.0, has_map=False)
    policy.note_attempt(5.0, sent=True)
    # Ответа ещё нет — не дублируем просьбу.
    assert not policy.should_request(6.0, has_map=False)
    assert not policy.should_request(5.0 + REPLY_TIMEOUT_S - 0.1, has_map=False)
    # Ответ потерялся — но и после срока ответа ждём общий срок повтора.
    assert not policy.should_request(5.0 + REPLY_TIMEOUT_S + 0.1, has_map=False)
    assert policy.should_request(5.0 + RETRY_AFTER_S, has_map=False)


def test_reply_without_a_usable_map_waits_for_the_retry_period() -> None:
    policy = MapStartFetch(started_at=0.0)
    policy.note_attempt(5.0, sent=True)
    policy.note_reply()
    assert policy.pending_since is None
    assert not policy.should_request(10.0, has_map=False)
    assert policy.should_request(5.0 + RETRY_AFTER_S, has_map=False)


def test_unavailable_service_is_an_attempt_too() -> None:
    policy = MapStartFetch(started_at=0.0)
    policy.note_attempt(5.0, sent=False)
    assert policy.pending_since is None
    assert policy.attempts == 1
    assert not policy.should_request(5.0 + RETRY_AFTER_S - 0.1, has_map=False)
    assert policy.should_request(5.0 + RETRY_AFTER_S, has_map=False)


def test_map_arriving_while_waiting_clears_the_pending_request() -> None:
    policy = MapStartFetch(started_at=0.0)
    policy.note_attempt(5.0, sent=True)
    assert not policy.should_request(6.0, has_map=True)
    assert policy.pending_since is None


@pytest.mark.parametrize(
    "grid, usable",
    [
        (_grid(), True),
        (_grid(width=0), False),
        (_grid(height=0), False),
        (_grid(cells=5), False),
        (None, False),
        (SimpleNamespace(info=None, data=[]), False),
    ],
)
def test_usable_grid(grid, usable: bool) -> None:
    assert usable_grid(grid) is usable


# ─────────────── клиент на узле ───────────────


class _Future:
    def __init__(self) -> None:
        self.callbacks = []
        self._result = None
        self._error = None

    def add_done_callback(self, callback) -> None:
        self.callbacks.append(callback)

    def finish(self, result=None, error: Exception | None = None) -> None:
        self._result = result
        self._error = error
        for callback in self.callbacks:
            callback(self)

    def result(self):
        if self._error is not None:
            raise self._error
        return self._result


class _Client:
    def __init__(self) -> None:
        self.ready = True
        self.calls: list[_Future] = []

    def service_is_ready(self) -> bool:
        return self.ready

    def call_async(self, request) -> _Future:
        future = _Future()
        self.calls.append(future)
        return future


class _Logger:
    def __init__(self) -> None:
        self.lines: list[tuple[str, str]] = []

    def info(self, text: str) -> None:
        self.lines.append(("info", text))

    def warning(self, text: str) -> None:
        self.lines.append(("warning", text))


class _Node:
    def __init__(self) -> None:
        self.client = _Client()
        self.logger = _Logger()
        self.services: list[str] = []
        self.timers: list[float] = []

    def get_logger(self) -> _Logger:
        return self.logger

    def create_client(self, service_type, name: str) -> _Client:
        self.services.append(name)
        return self.client

    def create_timer(self, period: float, callback) -> object:
        self.timers.append(period)
        return object()


class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


@pytest.fixture()
def fetcher_parts(monkeypatch):
    """Узел-заглушка, часы и получатель карт; ``nav_msgs.srv`` — настоящий, если ROS есть, иначе заглушка."""
    try:
        from nav_msgs.srv import GetMap  # noqa: F401
    except ImportError:
        package = sys.modules.get("nav_msgs") or types.ModuleType("nav_msgs")
        services = types.ModuleType("nav_msgs.srv")
        services.GetMap = type("GetMap", (), {"Request": type("Request", (), {})})
        monkeypatch.setitem(sys.modules, "nav_msgs", package)
        monkeypatch.setitem(sys.modules, "nav_msgs.srv", services)
    node = _Node()
    clock = _Clock()
    received: list = []
    fetcher = MapStartFetcher(node, received.append, clock=clock)
    return node, clock, received, fetcher


def test_fetcher_asks_the_rtabmap_service_once_and_hands_the_map_over(fetcher_parts) -> None:
    node, clock, received, fetcher = fetcher_parts
    assert node.services == [GET_MAP_SERVICE]
    assert node.timers, "таймер сверки не заведён"
    fetcher.tick()
    assert node.client.calls == []
    clock.now += FIRST_REQUEST_AFTER_S
    fetcher.tick()
    assert len(node.client.calls) == 1
    grid = _grid()
    node.client.calls[0].finish(SimpleNamespace(map=grid))
    assert received == [grid]
    # Узел отмечает карту в _on_map — дальше просить нечего.
    fetcher.note_map()
    clock.now += RETRY_AFTER_S * 3
    fetcher.tick()
    assert len(node.client.calls) == 1


def test_fetcher_does_not_overwrite_a_map_that_came_by_topic_meanwhile(fetcher_parts) -> None:
    node, clock, received, fetcher = fetcher_parts
    clock.now += FIRST_REQUEST_AFTER_S
    fetcher.tick()
    fetcher.note_map()
    node.client.calls[0].finish(SimpleNamespace(map=_grid()))
    assert received == []


def test_fetcher_without_the_service_waits_and_says_so_once(fetcher_parts) -> None:
    node, clock, received, fetcher = fetcher_parts
    node.client.ready = False
    clock.now += FIRST_REQUEST_AFTER_S
    fetcher.tick()
    fetcher.tick()
    assert node.client.calls == []
    warnings = [text for level, text in node.logger.lines if level == "warning"]
    assert len(warnings) == 1 and GET_MAP_SERVICE in warnings[0]
    node.client.ready = True
    clock.now += RETRY_AFTER_S
    fetcher.tick()
    assert len(node.client.calls) == 1


def test_fetcher_survives_a_failed_or_empty_reply_and_retries(fetcher_parts) -> None:
    node, clock, received, fetcher = fetcher_parts
    clock.now += FIRST_REQUEST_AFTER_S
    fetcher.tick()
    node.client.calls[0].finish(error=RuntimeError("связь"))
    clock.now += RETRY_AFTER_S
    fetcher.tick()
    node.client.calls[1].finish(SimpleNamespace(map=_grid(width=0)))
    assert received == []
    clock.now += RETRY_AFTER_S
    fetcher.tick()
    assert len(node.client.calls) == 3
    assert fetcher.policy.attempts == 3

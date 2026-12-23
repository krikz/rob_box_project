"""Рабочий поток кадров камер: свежий кадр вместо очереди, ошибка кадра не останавливает поток (#2618)."""

from __future__ import annotations

import logging
import threading

import pytest

from rob_box_quest.streams.frame_worker import FAILURE_LOG_PERIOD_S, FrameWorker

WAIT_S = 5.0


@pytest.fixture
def worker():
    created = FrameWorker()
    yield created
    created.stop()


class Held:
    """Кадр, который держит рабочий поток, пока тест его не отпустит."""

    def __init__(self) -> None:
        self.started = threading.Event()
        self.release = threading.Event()

    def __call__(self) -> None:
        self.started.set()
        assert self.release.wait(WAIT_S)


def _hold(worker: FrameWorker, stream: str = "held") -> Held:
    held = Held()
    worker.submit(stream, held)
    assert held.started.wait(WAIT_S)
    return held


def _drain(worker: FrameWorker) -> None:
    """Дождаться, пока рабочий поток доделает всё, что ждало до этого вызова."""
    done = threading.Event()
    worker.submit("drain", done.set)
    assert done.wait(WAIT_S)


def test_submit_does_not_wait_for_the_frame(worker):
    """Исполнитель ROS отдаёт кадр и сразу идёт дальше — ради этого поток и заведён."""
    held = _hold(worker)
    worker.submit("camera_rear", lambda: None)  # рабочий поток занят, а submit вернулся
    held.release.set()
    _drain(worker)


def test_newer_frame_replaces_the_one_still_waiting(worker):
    """Не успеваем — теряем старые кадры, а не копим очередь."""
    held = _hold(worker)
    sent = []
    for number in range(5):
        worker.submit("camera_oak_depth", lambda number=number: sent.append(number))
    held.release.set()
    _drain(worker)

    assert sent == [4]


def test_frequent_stream_does_not_push_a_rare_one_back(worker):
    """Свежий кадр встаёт на место прежнего: редкий поток, пришедший раньше, раньше и уйдёт."""
    held = _hold(worker)
    sent = []
    worker.submit("camera_rear", lambda: sent.append("цвет, старый"))
    worker.submit("camera_ceiling", lambda: sent.append("потолок"))
    worker.submit("camera_rear", lambda: sent.append("цвет, свежий"))
    held.release.set()
    _drain(worker)

    assert sent == ["цвет, свежий", "потолок"]


def test_frames_are_processed_outside_the_calling_thread(worker):
    seen = []
    worker.submit("camera_rear", lambda: seen.append(threading.current_thread()))
    _drain(worker)

    assert seen[0] is not threading.current_thread()
    assert seen[0].daemon, "зависший кадр не должен держать процесс узла"


def test_broken_frame_is_logged_and_the_next_one_goes_through(worker, caplog):
    def broken():
        raise ValueError("cv2 не смог декодировать PNG")

    sent = []
    with caplog.at_level(logging.WARNING, logger="rob_box_quest.streams.frame_worker"):
        worker.submit("camera_oak_depth", broken)
        _drain(worker)
        worker.submit("camera_oak_depth", lambda: sent.append("целый"))
        _drain(worker)

    assert sent == ["целый"]
    messages = [record.getMessage() for record in caplog.records]
    assert messages == ["camera_oak_depth: кадров пропущено 1, последняя ошибка: cv2 не смог декодировать PNG"]


def test_broken_stream_does_not_flood_the_journal(caplog):
    now = [100.0]
    worker = FrameWorker(clock=lambda: now[0])

    def broken():
        raise ValueError("битый кадр")

    with caplog.at_level(logging.WARNING, logger="rob_box_quest.streams.frame_worker"):
        for _ in range(20):
            worker.submit("camera_oak_depth", broken)
            _drain(worker)
        now[0] += FAILURE_LOG_PERIOD_S
        worker.submit("camera_oak_depth", broken)
        _drain(worker)
    worker.stop()

    counts = [record.args[1] for record in caplog.records]
    assert counts == [1, 20], "первая ошибка — сразу, дальше — счётом раз в период"


def test_stop_drops_waiting_frames_and_finishes_the_current_one():
    worker = FrameWorker()
    held = _hold(worker)
    sent = []
    worker.submit("camera_rear", lambda: sent.append("ждавший"))
    stopper = threading.Thread(target=worker.stop)
    stopper.start()
    held.release.set()
    stopper.join(WAIT_S)

    assert not stopper.is_alive()
    worker.submit("camera_rear", lambda: sent.append("после остановки"))
    assert sent == []


def test_stop_without_any_frame_is_harmless():
    FrameWorker().stop()

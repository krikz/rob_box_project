"""Запись опорного канала воспроизведения ReSpeaker в WAV по флажку (``rob_box_voice.core.playback_tap``).

Звук для роликов со стенда: шестой канал захвата ReSpeaker - то, что робот сыграл в динамик. Тесты без ROS и без
звуковой карты: кадры захвата - массивы numpy, писатель шагает вручную (``poll``), часы подставные.
"""

import json
import wave
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import pytest

from rob_box_voice.core import playback_tap as pt

RATE = 16000
CHUNK = 4096


def chunk(value, channels=6, frames=CHUNK):
    """Кусок захвата: в канале ``c`` отсчёты ``value * 10 + c`` - опорный канал отличим от микрофонов."""
    data = np.empty((frames, channels), dtype=np.int16)
    for index in range(channels):
        data[:, index] = value * 10 + index
    return data


class Clock:
    def __init__(self, now=1_797_260_000.0):
        self.now = now

    def __call__(self):
        return self.now


def tap_in(tmp_path, **kwargs):
    log = []
    tap = pt.PlaybackTap(str(tmp_path), sample_rate=RATE, log=log.append, clock=kwargs.pop("clock", Clock()), **kwargs)
    return tap, log


def arm(tmp_path, name="route_eV1"):
    (tmp_path / pt.ARM_FILE).write_text(name + "\n", encoding="utf-8")


def disarm(tmp_path):
    (tmp_path / pt.ARM_FILE).unlink()


def recorded(tmp_path):
    (path,) = sorted(tmp_path.glob("*.wav"))
    with wave.open(str(path), "rb") as reader:
        frames = np.frombuffer(reader.readframes(reader.getnframes()), dtype=np.int16)
        return path, reader.getnchannels(), reader.getsampwidth(), reader.getframerate(), frames


def test_without_the_flag_nothing_is_written_and_feed_is_idle(tmp_path):
    tap, log = tap_in(tmp_path)
    tap.feed(chunk(1))
    tap.poll()
    assert list(tmp_path.iterdir()) == [] and log == []


def test_flag_starts_a_recording_of_the_reference_channel_only(tmp_path):
    tap, log = tap_in(tmp_path)
    arm(tmp_path)
    tap.poll()  # писатель увидел флажок
    for value in (1, 2, 3):
        tap.feed(chunk(value))
    tap.poll()
    disarm(tmp_path)
    tap.poll()
    path, channels, width, rate, frames = recorded(tmp_path)
    stamp = datetime.fromtimestamp(Clock().now, timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    assert path.name == f"route_eV1_{stamp}.wav" and (channels, width, rate) == (1, 2, RATE)
    assert frames.size == 3 * CHUNK
    assert set(frames[:CHUNK]) == {15} and set(frames[CHUNK:2 * CHUNK]) == {25} and set(frames[2 * CHUNK:]) == {35}
    assert any("запись начата" in line for line in log) and any("флажок снят" in line for line in log)


def test_sidecar_tells_when_the_first_sample_sounded(tmp_path):
    """Колбэк отдаёт кусок, когда тот уже записан: первый отсчёт прозвучал на длину куска раньше."""
    clock = Clock(1000.0)
    tap, _log = tap_in(tmp_path, clock=clock)
    arm(tmp_path)
    tap.poll()
    clock.now = 1010.0
    tap.feed(chunk(1))
    clock.now = 1010.256
    tap.feed(chunk(2))
    disarm(tmp_path)
    tap.poll()
    (sidecar,) = tmp_path.glob("*.json")
    report = json.loads(sidecar.read_text(encoding="utf-8"))
    assert report["started_unix"] == pytest.approx(1010.0 - CHUNK / RATE)
    assert report["frames"] == 2 * CHUNK and report["seconds"] == pytest.approx(2 * CHUNK / RATE, abs=1e-3)
    assert report["dropped_chunks"] == 0 and report["channel"] == pt.REFERENCE_CHANNEL
    assert report["file"] == Path(sidecar).with_suffix(".wav").name and report["closed"] == "флажок снят"


def test_recording_stops_itself_at_the_limit_and_takes_the_flag_away(tmp_path):
    tap, log = tap_in(tmp_path, max_seconds=2 * CHUNK / RATE)
    arm(tmp_path)
    tap.poll()
    for value in range(5):
        tap.feed(chunk(value))
    tap.poll()
    assert not (tmp_path / pt.ARM_FILE).exists(), "флажок снят: забытый флажок не заполнит диск"
    _path, _channels, _width, _rate, frames = recorded(tmp_path)
    assert frames.size == 2 * CHUNK and any("предел" in line for line in log)
    tap.feed(chunk(9))
    tap.poll()
    assert len(list(tmp_path.glob("*.wav"))) == 1  # без нового флажка новой записи нет


def test_full_queue_drops_chunks_and_counts_them_instead_of_blocking_capture(tmp_path, monkeypatch):
    monkeypatch.setattr(pt, "QUEUE_CHUNKS", 2)
    tap, _log = tap_in(tmp_path)
    arm(tmp_path)
    tap.poll()
    for value in range(5):
        tap.feed(chunk(value))  # писатель не шагал: в очередь влезли два куска
    disarm(tmp_path)
    tap.poll()
    report = json.loads(next(tmp_path.glob("*.json")).read_text(encoding="utf-8"))
    assert report["frames"] == 2 * CHUNK and report["dropped_chunks"] == 3


def test_capture_without_the_reference_channel_records_nothing(tmp_path):
    """Одноканальный захват (не ReSpeaker с шестиканальной прошивкой): опорного канала нет - кадры не берутся."""
    tap, _log = tap_in(tmp_path)
    arm(tmp_path)
    tap.poll()
    tap.feed(chunk(1, channels=1))
    tap.feed(np.zeros(CHUNK, dtype=np.int16))
    disarm(tmp_path)
    tap.poll()
    _path, _channels, _width, _rate, frames = recorded(tmp_path)
    assert frames.size == 0


@pytest.mark.parametrize("raw, name", [
    ("route_eV1\n", "route_eV1"), ("  take-2  \nлишняя строка", "take-2"), ("", "tap"), ("../../etc/passwd", "tap"),
    ("имя по-русски", "tap"), ("a" * 49, "tap"), ("ok name", "tap"),
])
def test_record_name_is_safe_for_a_file_name(raw, name):
    assert pt.record_name(raw) == name


def test_second_flag_makes_a_second_file(tmp_path):
    clock = Clock(1000.0)
    tap, _log = tap_in(tmp_path, clock=clock)
    for take, moment in (("take1", 1000.0), ("take2", 1100.0)):
        clock.now = moment
        arm(tmp_path, take)
        tap.poll()
        tap.feed(chunk(1))
        disarm(tmp_path)
        tap.poll()
    assert sorted(path.name.split("_")[0] for path in tmp_path.glob("*.wav")) == ["take1", "take2"]


def test_chunks_fed_before_the_writer_saw_the_flag_are_not_recorded(tmp_path):
    """Флажок поставили, писатель его ещё не видел: кадры до его шага в запись не идут, очередь не копится."""
    tap, _log = tap_in(tmp_path)
    arm(tmp_path)
    tap.feed(chunk(7))
    tap.poll()
    tap.feed(chunk(8))
    disarm(tmp_path)
    tap.poll()
    _path, _channels, _width, _rate, frames = recorded(tmp_path)
    assert set(frames) == {85}


def test_writer_thread_records_and_stops_with_the_node(tmp_path):
    """Живой поток-писатель: флажок, кадры, остановка узла закрывает файл."""
    import time

    tap, log = tap_in(tmp_path, poll_s=0.01)
    arm(tmp_path)
    tap.start()
    deadline = time.time() + 3.0
    while not any("запись начата" in line for line in log) and time.time() < deadline:
        time.sleep(0.01)
    tap.feed(chunk(4))
    tap.stop()
    _path, _channels, _width, _rate, frames = recorded(tmp_path)
    assert set(frames) == {45} and any("узел остановлен" in line for line in log)


@pytest.mark.parametrize("directory, channels, rate", [
    ("", 6, RATE), (None, 6, RATE), ("/data/playback_tap", 1, RATE), ("/data/playback_tap", 5, RATE),
    ("/data/playback_tap", "шесть", RATE), ("/data/playback_tap", 6, 0), (object(), 6, RATE),
])
def test_node_gets_no_writer_without_a_directory_or_the_reference_channel(directory, channels, rate):
    tap = pt.tap_for(directory, channels, rate)
    assert tap is pt.NO_TAP
    assert tap.feed(chunk(1)) is None and tap.stop() is None


def test_node_gets_a_running_writer_for_six_channel_capture(tmp_path):
    log = []
    tap = pt.tap_for(str(tmp_path), 6, RATE, log.append)
    try:
        assert isinstance(tap, pt.PlaybackTap) and tap.sample_rate == RATE and tap.directory == str(tmp_path)
        assert tap._thread is not None and tap._thread.is_alive()
    finally:
        tap.stop()

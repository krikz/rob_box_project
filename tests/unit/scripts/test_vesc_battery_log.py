"""scripts/diagnostics/vesc_battery_log.py — запись напряжения батареи с CAN и разбор разряда (#5396, номер 1).

Кадры собираются здесь по формату прошивки VESC, а не берутся из модуля; строки журнала проверяются ещё и соседним
``vesc_can_plot.py`` — его формат и есть договор.
"""

from __future__ import annotations

import importlib.util
import os
import socket
import struct
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
DIAGNOSTICS = REPO / "scripts" / "diagnostics"
VESC_IDS = (49, 94, 81, 124)


def load(name: str):
    spec = importlib.util.spec_from_file_location(f"{name}_under_test", DIAGNOSTICS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def tool():
    return load("vesc_battery_log")


def raw_frame(can_id: int, volts: float, packet: int = 27, length: int = 8) -> bytes:
    """Кадр SocketCAN: расширенный id = (пакет << 8) | id VESC, вольты ×10 в байтах 4–5."""
    data = struct.pack(">ihh", 1754, round(volts * 10), 0)
    return struct.pack("=IB3x8s", 0x80000000 | (packet << 8) | can_id, length, data)


class Clock:
    """Часы, которые идут только от приёма кадров и сна: тест не ждёт настоящих секунд."""

    def __init__(self) -> None:
        self.now = 1000.0

    def monotonic(self) -> float:
        return self.now

    def time(self) -> float:
        return 1797956704.0 + self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


class Bus:
    """Шина на приём: метода ``send`` нет, любая отправка уронит тест. Кадр — каждые ``step`` секунд."""

    def __init__(self, clock: Clock, frames, step: float = 0.05) -> None:
        self.clock, self.frames, self.step = clock, iter(frames), step
        self.closed = False

    def settimeout(self, _seconds: float) -> None:
        pass

    def recv(self, _size: int) -> bytes:
        self.clock.now += self.step
        item = next(self.frames, None)
        if item is None:
            raise socket.timeout
        if isinstance(item, OSError):
            raise item
        return item

    def close(self) -> None:
        self.closed = True


@pytest.fixture
def clock(tool, monkeypatch):
    fake = Clock()
    monkeypatch.setattr(tool, "time", fake)
    return fake


def record(tool, buses, path, seconds, sync=2.0):
    supply = iter(buses)
    with open(path, "a", encoding="utf-8") as handle:
        return tool.record(lambda: next(supply), handle, "can0", frozenset(VESC_IDS), 1.0, sync, seconds)


def test_every_vesc_gets_a_line_per_second_however_often_it_talks(tool, clock, tmp_path):
    # 49-й говорит втрое чаще: «каждая двадцатая строка candump» оставляла в журнале почти одного его
    talk = [raw_frame(can_id, 41.0) for can_id in (49, 94, 49, 81, 49, 124)] * 100
    written = record(tool, [Bus(clock, talk)], tmp_path / "battery.log", seconds=10)

    series = tool.read_voltages((tmp_path / "battery.log").read_text(encoding="utf-8").splitlines())
    assert set(series) == set(VESC_IDS)
    assert {len(samples) for samples in series.values()} <= {9, 10}
    assert written == sum(len(samples) for samples in series.values())


def test_lines_are_candump_lines_the_plot_tool_reads(tool, clock, tmp_path):
    record(tool, [Bus(clock, [raw_frame(94, 41.3)] * 40)], tmp_path / "battery.log", seconds=2)
    plot = load("vesc_can_plot")

    stamp, can_id, packet, data = plot.parse_line(
        (tmp_path / "battery.log").read_text(encoding="utf-8").splitlines()[0]
    )
    assert (can_id, packet) == (94, plot.STATUS_5)
    assert plot.decode(packet, data) == (pytest.approx(41.3),)
    assert stamp == pytest.approx(clock.time(), abs=3)


def test_foreign_and_short_frames_are_not_written(tool, clock, tmp_path):
    foreign = [raw_frame(49, 41.0, packet=9), raw_frame(77, 41.0), raw_frame(49, 41.0, length=4)] * 20
    assert record(tool, [Bus(clock, foreign)], tmp_path / "battery.log", seconds=3) == 0


def test_file_reaches_the_disk_every_two_seconds_and_at_the_end(tool, clock, tmp_path, monkeypatch):
    synced = []
    real_fsync = os.fsync

    def fsync(descriptor):
        real_fsync(descriptor)
        synced.append((clock.now, os.fstat(descriptor).st_size))

    monkeypatch.setattr(tool.os, "fsync", fsync)
    record(tool, [Bus(clock, [raw_frame(49, 41.0)] * 1000)], tmp_path / "battery.log", seconds=9)

    moments = [1000.0] + [moment for moment, _ in synced]
    assert max(later - earlier for earlier, later in zip(moments, moments[1:])) <= 2.1
    assert synced[-1][1] == (tmp_path / "battery.log").stat().st_size > 0


def test_bus_that_went_down_is_opened_again(tool, clock, tmp_path):
    first = Bus(clock, [raw_frame(49, 41.0)] * 30 + [OSError(100, "Network is down")])
    second = Bus(clock, [raw_frame(49, 40.0)] * 60)
    record(tool, [first, second], tmp_path / "battery.log", seconds=5)

    volts = [v for _, v in tool.read_voltages((tmp_path / "battery.log").read_text(encoding="utf-8").splitlines())[49]]
    assert first.closed and second.closed
    assert volts[0] == pytest.approx(41.0) and volts[-1] == pytest.approx(40.0)


def test_line_torn_by_the_power_cut_is_skipped(tool):
    lines = [
        "(1797956704.492707) can0 00001B5E#00000868019D0000",
        "(1797956705.49",
        "\x00\x00\x00",
        "(1.0) can0 1B5E#01",
    ]
    assert tool.read_voltages(lines) == {94: [(pytest.approx(1797956704.492707), pytest.approx(41.3))]}


def discharge(on_wire: int, on_battery: int, sag: float, slope: float, bump_at: int | None = None) -> dict:
    """Кривая: полка 41,4 В, в момент снятия — ступень ``sag``, дальше ``slope`` В/мин; секунды от нуля."""
    shifts = {49: 0.15, 94: 0.1, 81: -0.2, 124: -0.05}
    series = {can_id: [] for can_id in shifts}
    for second in range(on_wire + on_battery):
        volts = 41.4
        if second >= on_wire:
            volts -= sag + slope * (second - on_wire) / 60
        elif bump_at is not None and bump_at <= second < bump_at + 30:
            volts -= 0.8  # колёса крутятся на проводе
        for can_id, shift in shifts.items():
            series[can_id].append((float(second), round(volts + shift, 1)))
    return series


@pytest.mark.parametrize("sag, slope", [(0.25, 0.01), (1.5, 0.2)], ids=["живая батарея", "мёртвая батарея"])
def test_unplug_moment_is_found_and_wheel_sag_is_not_it(tool, sag, slope):
    series = discharge(on_wire=1800, on_battery=1980, sag=sag, slope=slope, bump_at=600)
    assert tool.unplugged_at(series, 0.15) == pytest.approx(1800, abs=60)


def test_report_says_how_long_the_robot_lived(tool):
    report = tool.format_report(discharge(1800, 1980, 1.5, 0.05), drop=0.15, step_minutes=10)
    assert "на батарее 33 мин" in report
    assert [line.split()[0] for line in report.splitlines()[4:]] == ["0", "10", "20", "30"]


def test_report_with_the_wire_in_place(tool):
    assert "провод не снят" in tool.format_report(discharge(1800, 0, 0, 0, bump_at=900), drop=0.15, step_minutes=5)
    assert "нет напряжения" in tool.format_report({}, drop=0.15, step_minutes=5)


def test_moment_from_telegram_wins_over_the_curve(tool):
    args = tool.parse_args(["report", "x.log", "--unplugged", "1970-01-01T00:20:00Z"])
    report = tool.format_report(discharge(1800, 1980, 1.5, 0.05), args.drop, args.step, args.unplugged)
    assert "провод снят: 1970-01-01 00:20:00Z" in report


def test_kernel_filter_passes_data_frames(tool, monkeypatch):
    """Бит ошибок (0x20000000) в маске превращает фильтр в «только кадры ошибок»: на живой шине — ни одного кадра."""
    options = {}

    class KernelSocket:
        def setsockopt(self, _level, option, value):
            options[option] = struct.unpack("=II", value)

        def bind(self, address):
            options["bind"] = address

    for name in ("AF_CAN", "SOL_CAN_RAW", "CAN_RAW", "CAN_RAW_FILTER"):
        monkeypatch.setattr(tool.socket, name, name, raising=False)
    monkeypatch.setattr(tool.socket, "socket", lambda *_: KernelSocket())
    tool.open_socket("can0")

    wanted, mask = options["CAN_RAW_FILTER"]
    status5, status1 = 0x80000000 | (27 << 8) | 94, 0x80000000 | (9 << 8) | 94
    assert options["bind"] == ("can0",)
    assert not mask & 0x20000000
    assert status5 & mask == wanted & mask
    assert status1 & mask != wanted & mask

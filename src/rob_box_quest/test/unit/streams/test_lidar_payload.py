"""Unit-тесты streams.lidar: чистая функция поверх encode_lidar_2d и передатчик скана ``LidarScanRelay``."""

import logging
import math
import struct
from types import SimpleNamespace

import pytest

from rob_box_quest.protocol.topics import encode_lidar_2d
from rob_box_quest.streams import lidar as lidar_stream
from rob_box_quest.streams.lidar import LidarScanRelay, scan_to_payload


def test_scan_to_payload_passes_through():
    n = 360
    kwargs = dict(
        angle_min=-3.14159,
        angle_max=3.14159,
        angle_increment=0.01745,
        range_min=0.05,
        range_max=30.0,
        time_increment=0.0,
        scan_time=0.1,
        ranges=[1.0] * n,
        intensities=[0.5] * n,
    )
    direct = encode_lidar_2d(**kwargs)
    through = scan_to_payload(**kwargs)
    assert direct == through
    # Размер: 8 floats header + 2 * n floats data.
    assert len(through) == 8 * 4 + n * 4 * 2


def test_scan_to_payload_matches_laser_scan_fields():
    n = 4
    payload = scan_to_payload(
        angle_min=-1.0,
        angle_max=1.0,
        angle_increment=0.5,
        range_min=0.1,
        range_max=10.0,
        time_increment=0.01,
        scan_time=0.05,
        ranges=[1.0, 2.0, 3.0, 4.0],
        intensities=[0.5, 0.6, 0.7, 0.8],
    )
    header = struct.unpack_from("<ffffffff", payload, 0)
    # n_points = float(4) в последнем поле.
    assert header[-1] == float(n)


def test_scan_to_payload_mismatched_lengths_raises():
    with pytest.raises(ValueError):
        scan_to_payload(
            angle_min=0,
            angle_max=1,
            angle_increment=0.1,
            range_min=0,
            range_max=10,
            time_increment=0,
            scan_time=0,
            ranges=[1.0, 2.0],
            intensities=[0.5],
        )


def test_scan_without_intensities_is_padded_with_zeros():
    """По описанию LaserScan устройство без данных яркости оставляет ``intensities`` пустым — это законный скан.

    До правки такой скан давал ``ValueError`` в обработчике ``/scan``, и узел консоли падал (проба 19.12.2026).
    """
    payload = scan_to_payload(
        angle_min=-1.0,
        angle_max=1.0,
        angle_increment=1.0,
        range_min=0.1,
        range_max=10.0,
        time_increment=0.0,
        scan_time=0.1,
        ranges=[1.0, 2.0, 3.0],
        intensities=[],
    )
    assert len(payload) == 8 * 4 + 3 * 4 * 2
    assert struct.unpack_from("<3f", payload, 8 * 4) == (1.0, 2.0, 3.0)
    assert struct.unpack_from("<3f", payload, 8 * 4 + 3 * 4) == (0.0, 0.0, 0.0)


def test_empty_scan_is_an_empty_frame():
    payload = scan_to_payload(
        angle_min=0, angle_max=0, angle_increment=0, range_min=0, range_max=0, time_increment=0, scan_time=0,
        ranges=[], intensities=[],
    )  # fmt: skip
    assert len(payload) == 8 * 4


def _scan(ranges, intensities):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="lslidar_n10"),
        angle_min=-1.0,
        angle_max=1.0,
        angle_increment=0.5,
        range_min=0.1,
        range_max=10.0,
        time_increment=0.0,
        scan_time=0.1,
        ranges=ranges,
        intensities=intensities,
    )


def _straight(_frame):
    """Курс лидара на стенде HIL и в симе: стоит ровно."""
    return 0.0


def test_relay_publishes_the_encoded_scan():
    frames: list[bytes] = []
    relay = LidarScanRelay(frames.append, _straight)

    relay.on_scan(_scan([1.0, 2.0], [0.5, 0.6]))

    assert frames == [
        scan_to_payload(
            angle_min=-1.0,
            angle_max=1.0,
            angle_increment=0.5,
            range_min=0.1,
            range_max=10.0,
            time_increment=0.0,
            scan_time=0.1,
            ranges=[1.0, 2.0],
            intensities=[0.5, 0.6],
        )
    ]


def test_relay_skips_a_broken_scan_with_one_log_line_per_period(monkeypatch, caplog):
    """Битый скан не выходит исключением (оно уронило бы узел консоли) и не заливает журнал: строка раз в срок."""
    clock = [5000.0]
    monkeypatch.setattr(lidar_stream.time, "monotonic", lambda: clock[0])
    frames: list[bytes] = []
    relay = LidarScanRelay(frames.append, _straight)

    def skipped_lines() -> list[str]:
        return [record.getMessage() for record in caplog.records if "скан пропущен" in record.getMessage()]

    with caplog.at_level(logging.WARNING, logger=lidar_stream.__name__):
        for _ in range(25):  # 2,5 с битых сканов при 10 Гц
            relay.on_scan(_scan([1.0, 2.0, 3.0], [0.5]))
            clock[0] += 0.1
        assert frames == [], "битый скан на шлем не идёт"
        assert len(skipped_lines()) == 1, "одна строка журнала, а не строка на скан"
        assert "ranges (3) and intensities (1)" in skipped_lines()[0]

        clock[0] += lidar_stream.BAD_SCAN_LOG_PERIOD_S
        relay.on_scan(_scan([1.0, 2.0], [0.5]))
        assert len(skipped_lines()) == 2, "через срок дросселя журнал напоминает снова"

    relay.on_scan(_scan([1.0, 2.0], [0.5, 0.6]))
    assert len(frames) == 1, "следующий целый скан идёт как обычно"


def _angles(payload: bytes) -> tuple[float, float]:
    return struct.unpack_from("<2f", payload, 0)


def test_scan_angles_are_in_the_body_axes(caplog):
    """Лидар на роботе повёрнут на −7,7°: 0 кадра — вперёд робота, а не вперёд лидара."""
    mount = math.radians(-7.7)
    asked: list[str] = []
    frames: list[bytes] = []

    def yaw_of(frame):
        asked.append(frame)
        return mount

    relay = LidarScanRelay(frames.append, yaw_of)
    with caplog.at_level(logging.INFO, logger=lidar_stream.__name__):
        relay.on_scan(_scan([1.0, 2.0], [0.5, 0.6]))
        relay.on_scan(_scan([1.0, 2.0], [0.5, 0.6]))

    assert asked == ["lslidar_n10"] * 2, "курс спрашивают по кадру самого скана"
    assert _angles(frames[0]) == pytest.approx((-1.0 + mount, 1.0 + mount), abs=1e-6)
    said = [record.getMessage() for record in caplog.records]
    assert len(said) == 1 and "-7.7°" in said[0], "курс — одной строкой журнала, а не строкой на скан"


def test_scan_without_a_known_course_goes_as_is_and_is_reported_once(monkeypatch, caplog):
    """Шлюз без /tf_static или старт раньше робота: скан рисуется, а о нехватке — одна строка, не сразу."""
    clock = [5000.0]
    monkeypatch.setattr(lidar_stream.time, "monotonic", lambda: clock[0])
    course: list = [None]
    frames: list[bytes] = []
    relay = LidarScanRelay(frames.append, lambda _frame: course[0])

    def said() -> list[str]:
        return [record.getMessage() for record in caplog.records]

    with caplog.at_level(logging.INFO, logger=lidar_stream.__name__):
        relay.on_scan(_scan([1.0], [0.5]))
        assert _angles(frames[-1]) == (-1.0, 1.0)
        clock[0] += lidar_stream.MOUNT_WAIT_S / 2
        relay.on_scan(_scan([1.0], [0.5]))
        assert said() == [], "на старте /tf_static часто приходит позже первого скана"

        for _ in range(3):
            clock[0] += lidar_stream.MOUNT_WAIT_S
            relay.on_scan(_scan([1.0], [0.5]))
        assert len(said()) == 1 and "lslidar_n10" in said()[0]

        course[0] = 0.5
        relay.on_scan(_scan([1.0], [0.5]))
        assert _angles(frames[-1]) == pytest.approx((-0.5, 1.5)), "курс пришёл — скан сразу с ним"
        assert len(said()) == 2

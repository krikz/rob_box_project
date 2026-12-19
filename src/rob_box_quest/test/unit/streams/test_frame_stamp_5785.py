"""Время съёмки кадра в JPEG (#5785): комментарий ``rbts:<секунды>`` после ``SOI``; уменьшение кадра его сохраняет."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_quest.server.stream_size import JpegResizer
from rob_box_quest.streams.frame_stamp import STAMP_TAG, jpeg_stamp, restamp, stamp_jpeg, stamp_seconds

cv2 = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")


def _jpeg(width=320, height=180) -> bytes:
    image = np.zeros((height, width, 3), np.uint8)
    image[:, : width // 2] = (255, 0, 0)
    ok, buf = cv2.imencode(".jpg", image)
    assert ok
    return bytes(buf)


def test_stamp_goes_right_after_soi_and_reads_back():
    frame = _jpeg()
    stamped = stamp_jpeg(frame, 1797468556.475123)
    assert stamped[:2] == b"\xff\xd8" and stamped[2:4] == b"\xff\xfe"
    assert STAMP_TAG in stamped[:40]
    assert jpeg_stamp(stamped) == pytest.approx(1797468556.475123, abs=1e-6)
    assert stamped[len(stamped) - len(frame) + 2:] == frame[2:]  # кадр после комментария — байт в байт
    decoded = cv2.imdecode(np.frombuffer(stamped, np.uint8), cv2.IMREAD_COLOR)
    assert decoded is not None and decoded.shape[:2] == (180, 320)


def test_not_a_jpeg_no_stamp_or_already_stamped_stays_as_is():
    frame = _jpeg()
    assert stamp_jpeg(b"\x89PNG....", 10.0) == b"\x89PNG...."
    assert stamp_jpeg(frame, 0.0) == frame
    once = stamp_jpeg(frame, 5.5)
    assert stamp_jpeg(once, 7.0) == once
    assert jpeg_stamp(frame) is None
    assert jpeg_stamp(b"\xff\xd8\xff\xfe\x00\x09rbts:xyz") is None


def test_ros_stamp_to_seconds():
    assert stamp_seconds(SimpleNamespace(sec=1797468556, nanosec=475123000)) == pytest.approx(1797468556.475123)
    assert stamp_seconds(None) == 0.0


def test_resized_frame_keeps_the_stamp():
    stamped = stamp_jpeg(_jpeg(1280, 720), 1797468556.25)
    outcome = JpegResizer().resize(stamped, 640)
    assert outcome.target == (640, 360)
    assert jpeg_stamp(outcome.payload) == pytest.approx(1797468556.25, abs=1e-6)
    assert restamp(b"\xff\xd8nostamp", outcome.payload) == outcome.payload

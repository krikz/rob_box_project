"""Поток камеры сима в HIL (rob_box_sim.camera_stream): решения — чистые функции, rclpy не нужен.

Шаг 2b плана HIL (docs/research/2026-11-04-hil-robot-on-gazebo-data.md): мостик шлема показывает камеру сима.
Сырой кадр по сети робота не идёт — только JPEG в тему настоящей OAK-D, с ограничением частоты.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from rob_box_sim import camera_stream as cs

MS = 1_000_000
REPO = Path(__file__).resolve().parents[3]
LAUNCH = REPO / "src" / "rob_box_sim" / "launch" / "sim.launch.py"
BRIDGE_HIL = REPO / "src" / "rob_box_sim" / "config" / "bridge_camera_hil.yaml"
BRIDGE_SIM = REPO / "src" / "rob_box_sim" / "config" / "bridge_camera.yaml"
QUEST_NODE = REPO / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py"
GATEWAY_WHITELIST = REPO / "docker" / "main" / "config" / "site_gateway" / "whitelist.yaml"

numpy = pytest.importorskip("numpy")


def _published(stamps_ns, hz):
    period, last, out = cs.period_ns(hz), None, []
    for stamp in stamps_ns:
        if cs.should_publish(stamp, last, period):
            last = stamp
            out.append(stamp)
    return out


def _gradient(width, height, channels):
    """Кадр с плавным переходом: левый край тёмный, правый светлый; каналы различаются."""
    frame = numpy.zeros((height, width, channels), dtype=numpy.uint8)
    ramp = numpy.linspace(0, 255, width, dtype=numpy.uint8)
    frame[:, :, 0] = ramp
    if channels >= 3:
        frame[:, :, 1] = 40
        frame[:, :, 2] = 255 - ramp
    if channels == 4:
        frame[:, :, 3] = 255
    return frame


# ---------------------------------------------------------------- частота


def test_five_hz_is_a_frame_every_200_ms():
    assert cs.period_ns(5) == 200 * MS


@pytest.mark.parametrize("bad", [0, -1, float("nan")])
def test_rate_must_be_positive(bad):
    with pytest.raises(ValueError):
        cs.period_ns(bad)


def test_sensor_at_30_hz_is_thinned_to_5_hz_of_sim_time():
    stamps = [index * 33_333_333 for index in range(90)]  # три секунды sim-времени
    out = _published(stamps, 5)
    assert len(out) == 15  # каждый шестой кадр: его штамп на 2 нс раньше 200 мс, допуск его пропускает
    assert all(later - earlier >= 180 * MS for earlier, later in zip(out, out[1:]))


def test_sensor_set_exactly_to_the_limit_passes_every_frame_despite_stamp_jitter():
    """В HIL частота сенсора равна частоте потока: дрожание штампа не должно выбрасывать каждый второй кадр."""
    jitter = [0, -3, 2, -1, 4, -2, 1, -4, 3, 0]
    stamps = [index * 200 * MS + jitter[index % len(jitter)] for index in range(50)]
    assert _published(stamps, 5) == stamps


def test_slack_never_lets_the_stream_run_more_than_a_ninth_faster_than_the_limit():
    stamps = [index * MS for index in range(10_000)]  # сенсор 1 кГц, десять секунд sim-времени
    out = _published(stamps, 5)
    assert all(later - earlier >= 180 * MS for earlier, later in zip(out, out[1:]))
    assert len(out) <= 56  # 10 с / 0.18 с + первый кадр


def test_sensor_slower_than_the_limit_passes_every_frame():
    stamps = [index * 500 * MS for index in range(10)]  # 2 Гц
    assert _published(stamps, 5) == stamps


def test_first_frame_and_frame_after_sim_restart_are_published():
    assert cs.should_publish(7 * MS, None, 200 * MS)
    assert cs.should_publish(1 * MS, 900_000 * MS, 200 * MS)


def test_stamps_are_never_invented():
    stamps = [index * 20 * MS for index in range(300)]
    assert set(_published(stamps, 5)) <= set(stamps)


# ---------------------------------------------------------------- кадр


def test_raw_frame_is_two_thirds_of_a_megabyte_and_jpeg_is_tens_of_kilobytes():
    """Довод всей схемы: сырой кадр 640×360 — 691200 байт, его JPEG на порядок меньше."""
    cv2 = pytest.importorskip("cv2")
    frame = _gradient(640, 360, 3)
    raw = frame.tobytes()
    assert len(raw) == 691_200
    jpeg = cs.encode_jpeg(640, 360, 640 * 3, "rgb8", raw, 70)
    assert jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"
    assert len(jpeg) < len(raw) // 10
    decoded = cv2.imdecode(numpy.frombuffer(jpeg, dtype=numpy.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (360, 640, 3)


@pytest.mark.parametrize("encoding, channels", [("rgb8", 3), ("bgr8", 3), ("rgba8", 4), ("bgra8", 4)])
def test_colours_survive_whatever_the_channel_order(encoding, channels):
    """Красное слева остаётся красным слева: порядок каналов кадра приводится к BGR перед сжатием."""
    cv2 = pytest.importorskip("cv2")
    width, height = 64, 32
    frame = numpy.zeros((height, width, channels), dtype=numpy.uint8)
    red = 0 if encoding.startswith("rgb") else 2
    frame[:, : width // 2, red] = 255
    if channels == 4:
        frame[:, :, 3] = 255
    jpeg = cs.encode_jpeg(width, height, width * channels, encoding, frame.tobytes(), 90)
    decoded = cv2.imdecode(numpy.frombuffer(jpeg, dtype=numpy.uint8), cv2.IMREAD_COLOR)  # BGR
    left, right = decoded[height // 2, width // 4], decoded[height // 2, 3 * width // 4]
    assert left[2] > 200 and left[0] < 60 and left[1] < 60
    assert max(right) < 60


def test_mono_frame_is_compressed_as_grey():
    cv2 = pytest.importorskip("cv2")
    frame = _gradient(64, 32, 1)
    jpeg = cs.encode_jpeg(64, 32, 64, "mono8", frame.tobytes(), 80)
    decoded = cv2.imdecode(numpy.frombuffer(jpeg, dtype=numpy.uint8), cv2.IMREAD_GRAYSCALE)
    assert decoded.shape == (32, 64)
    assert decoded[16, 2] < 40 and decoded[16, 61] > 215


def test_row_padding_is_dropped():
    """step больше width × каналы: хвост строки в кадр не попадает."""
    width, height, step = 4, 2, 16
    rows = numpy.full((height, step), 99, dtype=numpy.uint8)
    rows[:, : width * 3] = 7
    pixels = cs.frame_rows(width, height, step, "rgb8", rows.tobytes())
    assert pixels.shape == (height, width, 3)
    assert int(pixels.max()) == 7


@pytest.mark.parametrize(
    "width, height, step, encoding, size",
    [
        (64, 32, 192, "yuv422", 64 * 32 * 3),  # незнакомая кодировка
        (64, 32, 100, "rgb8", 64 * 32 * 3),  # строка короче кадра
        (64, 32, 192, "rgb8", 64 * 32 * 3 - 1),  # данных меньше заявленного
        (0, 32, 0, "rgb8", 0),
    ],
)
def test_frame_that_cannot_be_read_is_not_compressed(width, height, step, encoding, size):
    pytest.importorskip("cv2")
    assert cs.encode_jpeg(width, height, step, encoding, bytes(size), 70) is None


@pytest.mark.parametrize("bad", [0, 101, -5])
def test_quality_outside_1_to_100_is_refused(bad):
    with pytest.raises(ValueError):
        cs.checked_quality(bad)


# ---------------------------------------------------------------- глубина


def _depth(rows):
    return numpy.array(rows, dtype=numpy.float32)


def test_depth_goes_in_millimetres_and_nothing_seen_is_zero():
    """Gazebo: метры вдоль оси, бесконечность - пусто, минус бесконечность - ближе предела. У OAK-D пусто - ноль."""
    cv2 = pytest.importorskip("cv2")
    metres = _depth([[0.4567, 2.0, numpy.inf], [-numpy.inf, numpy.nan, 14.9994]])
    png = cs.encode_depth(3, 2, 12, "32FC1", metres.tobytes())
    decoded = cv2.imdecode(numpy.frombuffer(png, dtype=numpy.uint8), cv2.IMREAD_UNCHANGED)
    assert decoded.dtype == numpy.uint16
    assert decoded.tolist() == [[457, 2000, 0], [0, 0, 14999]]


def test_depth_row_padding_is_dropped_and_the_far_end_does_not_wrap():
    cv2 = pytest.importorskip("cv2")
    rows = _depth([[1.0, 80.0, 9.0], [2.0, 3.0, 9.0]])  # третий столбец - хвост строки
    png = cs.encode_depth(2, 2, 12, "32FC1", rows.tobytes())
    decoded = cv2.imdecode(numpy.frombuffer(png, dtype=numpy.uint8), cv2.IMREAD_UNCHANGED)
    assert decoded.tolist() == [[1000, cs.DEPTH_MAX_MM], [2000, 3000]]


@pytest.mark.parametrize(
    "width, height, step, encoding, size",
    [(4, 2, 16, "16UC1", 32), (4, 2, 12, "32FC1", 32), (4, 2, 16, "32FC1", 31), (0, 2, 0, "32FC1", 0)],
)
def test_depth_that_cannot_be_read_is_not_sent(width, height, step, encoding, size):
    pytest.importorskip("cv2")
    assert cs.encode_depth(width, height, step, encoding, bytes(size)) is None


# ---------------------------------------------------------------- проводка


def test_raw_depth_stays_on_the_sandbox_too():
    assert cs.RAW_DEPTH_TOPIC.startswith("/sim/")
    bridge = BRIDGE_HIL.read_text(encoding="utf-8")
    assert f"ros_topic_name: {cs.RAW_DEPTH_TOPIC}\n  gz_topic_name: /camera/depth/image_raw\n" in bridge


def test_raw_frame_stays_on_the_sandbox_and_jpeg_goes_to_the_topic_of_the_real_camera():
    """Сырой кадр — в частную тему /sim/…, JPEG — в ту тему, которую слушает консоль шлема и пропускает шлюз."""
    assert cs.RAW_TOPIC.startswith("/sim/")
    assert cs.OUT_TOPIC == "/camera/camera/color/image_raw/compressed"
    assert f'"{cs.OUT_TOPIC}"' in QUEST_NODE.read_text(encoding="utf-8")
    assert f"- {cs.OUT_TOPIC}" in GATEWAY_WHITELIST.read_text(encoding="utf-8")
    bridge = BRIDGE_HIL.read_text(encoding="utf-8")
    assert f"ros_topic_name: {cs.RAW_TOPIC}" in bridge
    # Имя темы Gazebo — то же, что у обычного моста камеры: его задаёт сенсор в rob_box.xacro.
    gz_topic = re.search(r"gz_topic_name: (\S+image_raw)", BRIDGE_SIM.read_text(encoding="utf-8")).group(1)
    assert f"gz_topic_name: {gz_topic}" in bridge
    # Боевое имя сырого кадра в HIL не публикуется вовсе.
    assert "ros_topic_name: /camera/camera/color/image_raw" not in bridge


def test_launch_starts_the_hil_camera_only_in_hil_with_camera_on():
    text = LAUNCH.read_text(encoding="utf-8")
    # Обычный мост камеры (сырой кадр под боевым именем) — только вне HIL.
    assert re.search(r"LaunchConfiguration\(\"camera\"\), \"' == 'true' and '\", hil, \"' != 'true'\"", text)
    # Мост HIL и поток — при camera:=true и hil:=true, оба под одним условием.
    assert re.search(r"LaunchConfiguration\(\"camera\"\), \"' == 'true' and '\", hil, \"' == 'true'\"", text)
    assert text.count("condition=hil_camera") == 2
    assert "bridge_camera_hil.yaml" in text
    assert "rob_box_sim.camera_stream" in text
    for argument in ("camera_stream_hz", "camera_stream_quality"):
        assert f'"{argument}"' in text
    body = text[text.index("return LaunchDescription(["):]
    assert "bridge_camera_hil," in body and "camera_stream," in body

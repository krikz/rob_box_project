"""Декодер камеры сима для узлов зрения в HIL (scripts/hil/vision/camera_decoder.py, #5801).

Решения - чистые функции, rclpy не нужен. Узел работает в образе vision-hailo на Vision Pi: там нет пакета
rob_box_sim, поэтому счёт периода у декодера свой - тест сверяет его с rob_box_sim.camera_stream.
"""

from __future__ import annotations

import array
import importlib.util
import math
import re
import sys
import types
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "hil" / "vision" / "camera_decoder.py"
_spec = importlib.util.spec_from_file_location("hil_vision_camera_decoder", SCRIPT)
cd = importlib.util.module_from_spec(_spec)
sys.modules["hil_vision_camera_decoder"] = cd
_spec.loader.exec_module(cd)

XACRO = ROOT / "src" / "rob_box_description" / "urdf" / "rob_box.xacro"
GAZE = ROOT / "src" / "rob_box_perception" / "rob_box_perception" / "gaze.py"
CAMERA_STREAM = ROOT / "src" / "rob_box_sim" / "rob_box_sim" / "camera_stream.py"
OAK_CONFIG = ROOT / "docker" / "vision" / "config" / "oak-d" / "oak_d_config.yaml"
MS = 1_000_000

numpy = pytest.importorskip("numpy")


def _forwarded(stamps_ns, hz):
    period, last, out = cd.period_ns(hz), None, []
    for stamp in stamps_ns:
        if cd.should_forward(stamp, last, period):
            last = stamp
            out.append(stamp)
    return out


# ---------------------------------------------------------------- темы и числа камеры


def test_topics_are_those_the_vision_nodes_and_the_sim_use():
    """Декодер читает то, что отдаёт сим, и пишет туда, где кадр ждут узлы зрения."""
    gaze = GAZE.read_text(encoding="utf-8")
    oak_source = gaze[gaze.index("class OakDSource") : gaze.index("class CeilingCameraSource")]
    assert f"topic = '{cd.OUT_TOPIC}'" in oak_source
    assert f"camera_info_topic = '{cd.INFO_TOPIC}'" in oak_source
    assert f"depth_topic = '{cd.OUT_DEPTH_TOPIC}'" in oak_source
    stream = CAMERA_STREAM.read_text(encoding="utf-8")
    assert f'OUT_TOPIC = "{cd.IN_TOPIC}"' in stream and f'OUT_DEPTH_TOPIC = "{cd.IN_DEPTH_TOPIC}"' in stream


def test_default_angle_is_the_angle_of_the_sim_camera():
    xacro = XACRO.read_text(encoding="utf-8")
    sensor = xacro[xacro.index('<sensor name="oak_rgb_sensor"') :]
    assert float(re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", sensor).group(1)) == cd.DEFAULT_HFOV


def test_default_rate_is_the_rate_of_the_real_colour_stream():
    config = yaml.safe_load(OAK_CONFIG.read_text(encoding="utf-8"))
    assert config["/camera/camera"]["ros__parameters"]["color"]["i_fps"] == cd.DEFAULT_HZ


def test_intrinsics_of_the_sim_camera():
    fx, fy, cx, cy = cd.intrinsics(1280, 720, cd.DEFAULT_HFOV)
    assert fx == fy == pytest.approx(640 / math.tan(cd.DEFAULT_HFOV / 2))
    # как K цвета робота на Lyrical (v3, 20.12.2026): fx 919,1; с углом Humble (1.133) было 1006,2
    assert fx == pytest.approx(919.1, abs=0.1)
    assert (cx, cy) == (640.0, 360.0)
    # Вдвое меньший кадр - вдвое меньший фокус: угол тот же.
    assert cd.intrinsics(640, 360, cd.DEFAULT_HFOV)[0] == pytest.approx(fx / 2)


@pytest.mark.parametrize("width, height, hfov", [(0, 720, 1.0), (1280, 0, 1.0), (1280, 720, 0.0), (1280, 720, math.pi)])
def test_nonsense_camera_is_refused(width, height, hfov):
    with pytest.raises(ValueError):
        cd.intrinsics(width, height, hfov)


# ---------------------------------------------------------------- частота


def test_period_and_slack_are_those_of_the_sim_stream():
    stream = CAMERA_STREAM.read_text(encoding="utf-8")
    assert float(re.search(r"^PERIOD_SLACK = ([\d.]+)$", stream, re.M).group(1)) == cd.PERIOD_SLACK
    assert cd.period_ns(5) == 200 * MS


@pytest.mark.parametrize("bad", [0, -1, float("nan")])
def test_rate_must_be_positive(bad):
    with pytest.raises(ValueError):
        cd.period_ns(bad)


def test_ten_hz_stream_is_thinned_to_five_frames_a_second():
    """Сим отдаёт JPEG 10 раз в секунду (его же смотрит мостик), узлам зрения идёт 5 - как от настоящей камеры."""
    jitter = [0, -3, 2, -1, 4, -2, 1, -4, 3, 0]
    stamps = [index * 100 * MS + jitter[index % len(jitter)] for index in range(50)]  # пять секунд
    out = _forwarded(stamps, 5)
    assert len(out) == 25
    assert all(later - earlier >= 180 * MS for earlier, later in zip(out, out[1:]))


def test_stream_at_the_limit_passes_every_frame_despite_stamp_jitter():
    jitter = [0, -3, 2, -1, 4, -2, 1, -4, 3, 0]
    stamps = [index * 200 * MS + jitter[index % len(jitter)] for index in range(30)]
    assert _forwarded(stamps, 5) == stamps


def test_first_frame_and_time_going_back_are_always_forwarded():
    period = cd.period_ns(5)
    assert cd.should_forward(123, None, period)
    assert cd.should_forward(5 * MS, 900 * MS, period)  # сим перезапущен: время началось заново
    assert not cd.should_forward(950 * MS, 900 * MS, period)


# ---------------------------------------------------------------- кадр


def _header():
    return types.SimpleNamespace(frame_id="camera_color_optical_frame", stamp=types.SimpleNamespace(sec=12, nanosec=5))


def test_frame_bytes_go_as_an_array_not_as_bytes():
    """bytes сеттер сообщения rclpy проверяет поэлементно: 2,8 млн проверок на кадр, 0,4 с (стенд 14.12.2026)."""
    pixels = numpy.arange(4 * 6 * 3, dtype=numpy.uint8).reshape(4, 6, 3)
    payload = cd.image_payload(pixels)
    assert isinstance(payload, array.array)
    assert payload.typecode == "B"
    assert payload.tobytes() == pixels.tobytes()


def test_image_message_describes_the_frame():
    pixels = numpy.zeros((720, 1280, 3), dtype=numpy.uint8)
    pixels[100, 200] = (10, 20, 30)
    header = _header()
    message = cd.fill_image(types.SimpleNamespace(), header, pixels)
    assert message.header is header  # время сима и frame_id кадра - как пришли
    assert (message.height, message.width, message.step) == (720, 1280, 1280 * 3)
    assert message.encoding == "bgr8"
    assert message.is_bigendian == 0
    assert isinstance(message.data, array.array)
    assert len(message.data) == 720 * 1280 * 3
    offset = 100 * message.step + 200 * 3
    assert list(message.data[offset : offset + 3]) == [10, 20, 30]


def test_depth_of_the_sim_becomes_the_raw_depth_of_the_camera():
    """PNG сима -> 16UC1 в миллиметрах: так глубину OAK-D читает gaze."""
    cv2 = pytest.importorskip("cv2")
    millimetres = numpy.array([[457, 2000, 0], [0, 14999, 65535]], dtype=numpy.uint16)
    depth = cd.decode_depth(cv2.imencode(".png", millimetres)[1].tobytes())
    message = cd.fill_image(types.SimpleNamespace(), _header(), depth)
    assert (message.height, message.width, message.step, message.encoding) == (2, 3, 6, "16UC1")
    assert numpy.frombuffer(message.data.tobytes(), dtype=numpy.uint16).tolist() == millimetres.ravel().tolist()


def test_what_is_not_depth_is_not_published():
    cv2 = pytest.importorskip("cv2")
    colour = cv2.imencode(".png", numpy.zeros((2, 3, 3), dtype=numpy.uint8))[1].tobytes()
    assert [cd.decode_depth(data) for data in (b"", b"not a picture", colour)] == [None, None, None]


def test_camera_info_is_a_pinhole_without_distortion():
    header = _header()
    info = cd.fill_camera_info(types.SimpleNamespace(), header, 1280, 720, cd.DEFAULT_HFOV)
    fx = 640 / math.tan(cd.DEFAULT_HFOV / 2)
    assert info.header is header
    assert (info.width, info.height) == (1280, 720)
    assert info.distortion_model == "plumb_bob"
    assert info.d == [0.0] * 5
    assert info.k == pytest.approx([fx, 0.0, 640.0, 0.0, fx, 360.0, 0.0, 0.0, 1.0])
    assert info.r == [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    assert info.p == pytest.approx([fx, 0.0, 640.0, 0.0, 0.0, fx, 360.0, 0.0, 0.0, 0.0, 1.0, 0.0])


def test_jpeg_is_decoded_to_bgr_and_garbage_is_refused():
    cv2 = pytest.importorskip("cv2")
    frame = numpy.zeros((72, 128, 3), dtype=numpy.uint8)
    frame[:, :64] = (200, 30, 10)  # левая половина синяя в BGR
    frame[:, 64:] = (10, 30, 200)  # правая красная
    done, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    assert done
    pixels = cd.decode_bgr(encoded.tobytes())
    assert pixels.shape == (72, 128, 3)
    assert pixels[36, 20, 0] > 150 and pixels[36, 20, 2] < 60  # порядок каналов не перевернулся
    assert pixels[36, 110, 2] > 150 and pixels[36, 110, 0] < 60
    assert cd.decode_bgr(b"") is None
    assert cd.decode_bgr(b"not a jpeg at all") is None

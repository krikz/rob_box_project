"""Глубина через шов «Взгляд» (gaze.py, ADR-0138, этап 1 ADR-0130).

Что покрываем (без rclpy и без cv2):
  1. Frame: поля глубины опциональны, по умолчанию — честное «нет глубины».
  2. select_nearest_by_stamp: ближайший в допуске / вне допуска / пусто.
  3. _decode_depth_msg: 16UC1 с padding строки, big-endian, чужая кодировка.
  4. _intrinsics_from_camera_info: K → (fx, fy, cx, cy, w, h), нулевая K.
  5. OakDSource со стаб-нодой и стаб-``sensor_msgs``: подписки на depth +
     camera_info, связывание по stamp (в т.ч. depth пришёл ПОЗЖЕ RGB),
     рассинхрон, несовпадение размеров, нет camera_info, depth выключен.
  6. Сообщения ждут в очередях подписок, источник берёт их на вопрос (#6925):
     из накопленных кадров нужен один, самый свежий.
  7. CeilingCameraSource/StubSource: глубины нет.

Живые подписки rclpy — ``test_pull_subscription_6925.py``.

Запуск:
    python -m pytest src/rob_box_perception/test/unit/test_gaze_depth.py -q --no-cov
"""

from __future__ import annotations

import collections
import importlib
import sys
import types
from pathlib import Path

import pytest

np = pytest.importorskip('numpy')

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
_CORE_ROOT = _HERE.parents[3] / 'rob_box_core'
for _root in (_PKG_ROOT, _CORE_ROOT):
    if str(_root) not in sys.path:
        sys.path.insert(0, str(_root))

gaze = importlib.import_module('rob_box_perception.gaze')
geo = importlib.import_module('rob_box_perception.observation_geometry')

W, H = 64, 36
COLOR = '/camera/camera/color/image_raw'
DEPTH = '/camera/camera/depth/image_rect_raw'
INFO = '/camera/camera/color/camera_info'
CEILING = '/ceiling_camera/image_raw/compressed'
#: Группа, которую исполнитель не крутит; настоящую собирает ``pull_group``.
GATE = object()


# ---------- fakes -----------------------------------------------------------

class _Stamp:
    def __init__(self, t: float) -> None:
        self.sec = int(t)
        self.nanosec = int(round((t - int(t)) * 1e9))


class _Header:
    def __init__(self, t: float, frame_id: str = 'camera_color_optical_frame'):
        self.stamp = _Stamp(t)
        self.frame_id = frame_id


def _depth_msg(t: float, value_mm: int = 1500, w: int = W, h: int = H,
               encoding: str = '16UC1', pad: int = 0, bigendian: bool = False):
    row = np.full((h, w + pad), value_mm, dtype='>u2' if bigendian else '<u2')
    return types.SimpleNamespace(
        header=_Header(t), height=h, width=w, encoding=encoding,
        is_bigendian=int(bigendian), step=(w + pad) * 2, data=row.tobytes(),
    )


def _info_msg(w: int = W, h: int = H, fx: float = 50.0):
    # rclpy отдаёт поле фиксированной длины float64[9] как numpy.ndarray,
    # а не list — именно на этом вся нода падала на роботе (#3126).
    return types.SimpleNamespace(
        header=_Header(0.0), width=w, height=h,
        k=np.array([fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0],
                   dtype=np.float64),
    )


class _Logger:
    def info(self, *_a, **_k):
        pass

    def warning(self, *_a, **_k):
        pass


class _Handle:
    """Ручка подписки rclpy: очередь держит rmw, лишнее вытесняется."""

    def __init__(self, depth: int) -> None:
        self.queue = collections.deque(maxlen=depth)

    def __enter__(self) -> '_Handle':
        return self

    def __exit__(self, *_exc) -> None:
        return None

    def take_message(self, _msg_type, _raw):
        return (self.queue.popleft(), {}) if self.queue else None


class _FakeNode:
    def __init__(self) -> None:
        self.subs = {}
        self.destroyed = []
        self.context = types.SimpleNamespace(ok=lambda: True)

    def create_subscription(self, msg_type, topic, callback, depth, *, callback_group):
        # Кадры берёт источник, а не исполнитель: иначе тот отнимал бы их.
        assert callback is gaze.never_called
        assert callback_group is GATE
        self.subs[topic] = types.SimpleNamespace(
            topic=topic, msg_type=msg_type, raw=False, handle=_Handle(depth),
        )
        return self.subs[topic]

    def destroy_subscription(self, sub):
        self.destroyed.append(sub.topic)

    def get_logger(self):
        return _Logger()

    def receive(self, topic, *messages):
        """Пришло по сети: лежит в очереди подписки, узел ещё не спрашивал."""
        self.subs[topic].handle.queue.extend(messages)


@pytest.fixture
def ros_stub(monkeypatch):
    """``sensor_msgs`` и ворота подписки — без ROS."""
    pkg = types.ModuleType('sensor_msgs')
    msg = types.ModuleType('sensor_msgs.msg')
    msg.Image = type('Image', (), {})
    msg.CameraInfo = type('CameraInfo', (), {})
    msg.CompressedImage = type('CompressedImage', (), {})
    pkg.msg = msg
    monkeypatch.setitem(sys.modules, 'sensor_msgs', pkg)
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', msg)
    monkeypatch.setattr(gaze, 'pull_group', lambda: GATE)


@pytest.fixture
def node(ros_stub, monkeypatch):
    """Нода источника; распаковка кадра — без cv2 и со счётом (``decoded``)."""
    fake = _FakeNode()
    fake.decoded = []

    def decode(message):
        fake.decoded.append(message)
        return np.zeros((H, W, 3), dtype=np.uint8)

    monkeypatch.setattr(gaze, '_decode_image_msg_to_rgb', decode)
    return fake


def _color_msg(t: float):
    return types.SimpleNamespace(header=_Header(t))


# ============================================================================
# Frame / helpers
# ============================================================================

def test_frame_depth_fields_default_to_honest_absence():
    frame = gaze.Frame(
        rgb=None, scale=1.0, pad_left=0, pad_top=0, original_w=0,
        original_h=0, frame_id='', stamp=0.0, source_name='test',
    )
    assert frame.depth_mm is None
    assert frame.intrinsics is None
    assert frame.depth_status == geo.STATUS_NO_DEPTH_STREAM


def test_select_nearest_by_stamp():
    items = [(10.0, 'a'), (10.2, 'b'), (10.4, 'c')]
    item, dt = gaze.select_nearest_by_stamp(items, 10.25, 0.15)
    assert item == 'b'
    assert dt == pytest.approx(0.05)
    item, dt = gaze.select_nearest_by_stamp(items, 11.0, 0.15)
    assert item is None
    assert dt == pytest.approx(0.6)
    assert gaze.select_nearest_by_stamp([], 1.0, 0.15) == (None, None)


def test_decode_depth_handles_row_padding_and_endianness():
    depth, status = gaze._decode_depth_msg(_depth_msg(0.0, 1234, pad=3))
    assert status == geo.STATUS_OK
    assert depth.shape == (H, W)
    assert depth.dtype == np.uint16
    assert int(depth[5, 5]) == 1234
    depth_be, status_be = gaze._decode_depth_msg(
        _depth_msg(0.0, 1234, bigendian=True)
    )
    assert status_be == geo.STATUS_OK
    assert int(depth_be[0, 0]) == 1234


def test_decode_depth_rejects_foreign_encoding():
    depth, status = gaze._decode_depth_msg(_depth_msg(0.0, encoding='32FC1'))
    assert depth is None
    assert status == geo.STATUS_DEPTH_ENCODING_UNSUPPORTED


def test_intrinsics_from_camera_info():
    assert gaze._intrinsics_from_camera_info(_info_msg()) == (
        50.0, 50.0, W / 2.0, H / 2.0, W, H,
    )
    assert gaze._intrinsics_from_camera_info(_info_msg(fx=0.0)) is None


def test_intrinsics_from_camera_info_accepts_list_and_missing_k():
    """K списком (не rclpy) и без K вовсе — без исключений (#3126)."""
    msg = _info_msg()
    msg.k = list(msg.k)
    assert gaze._intrinsics_from_camera_info(msg) == (
        50.0, 50.0, W / 2.0, H / 2.0, W, H,
    )
    msg.k = None
    assert gaze._intrinsics_from_camera_info(msg) is None


# ============================================================================
# OakDSource
# ============================================================================

def test_oak_subscribes_depth_and_camera_info(node):
    src = gaze.OakDSource(node)
    assert set(node.subs) == {COLOR, DEPTH, INFO}
    src.stop()
    assert set(node.destroyed) == set(node.subs)


def test_oak_depth_disabled_subscribes_only_rgb(node):
    src = gaze.OakDSource(node, depth_enabled=False)
    assert set(node.subs) == {COLOR}
    node.receive(COLOR, _color_msg(1.0))
    frame = src.poll_latest()
    assert frame.depth_status == geo.STATUS_NO_DEPTH_STREAM
    assert frame.depth_mm is None
    src.stop()
    assert node.destroyed == [COLOR]


def test_oak_tells_the_lens_without_depth(node):
    """Позе человека нужны параметры камеры, а глубина — 1.8 МБ на кадр — нет (#7602)."""
    src = gaze.OakDSource(node, depth_enabled=False, info_enabled=True)
    assert set(node.subs) == {COLOR, INFO}
    node.receive(COLOR, _color_msg(1.0))
    assert src.poll_latest().intrinsics is None, 'камера ещё не представилась'
    node.receive(INFO, _info_msg())
    node.receive(COLOR, _color_msg(1.2))
    frame = src.poll_latest()
    assert frame.intrinsics == (50.0, 50.0, W / 2.0, H / 2.0)
    assert (frame.depth_mm, frame.depth_status) == (None, geo.STATUS_NO_DEPTH_STREAM)
    node.receive(INFO, _info_msg(w=2 * W))
    node.receive(COLOR, _color_msg(1.4))
    assert src.poll_latest().intrinsics is None, 'параметры от кадра другого размера'
    src.stop()
    assert set(node.destroyed) == {COLOR, INFO}


def test_oak_tells_the_lens_when_the_depth_is_late(node):
    """Поза идёт и без глубины, а углы ей нужны всегда: параметры камеры — у каждого кадра (#7602)."""
    src = gaze.OakDSource(node, info_enabled=True)
    node.receive(INFO, _info_msg())
    node.receive(COLOR, _color_msg(1.0))
    frame = src.poll_latest()
    assert (frame.depth_mm, frame.intrinsics) == (None, (50.0, 50.0, W / 2.0, H / 2.0))


def test_oak_attaches_nearest_depth_and_intrinsics(node):
    src = gaze.OakDSource(node)
    node.receive(INFO, _info_msg())
    node.receive(DEPTH, _depth_msg(9.8, 1000), _depth_msg(10.02, 2000))
    node.receive(COLOR, _color_msg(10.0))
    frame = src.poll_latest()
    assert frame.stamp == pytest.approx(10.0)
    assert frame.frame_id == 'camera_color_optical_frame'
    assert (frame.original_w, frame.original_h) == (W, H)
    assert frame.depth_status == geo.STATUS_OK
    assert int(frame.depth_mm[0, 0]) == 2000
    assert frame.intrinsics == (50.0, 50.0, W / 2.0, H / 2.0)


def test_oak_next_depth_does_not_replace_the_pair(node):
    """Глубина приходит раньше своего кадра: за парой уже лежит следующая."""
    src = gaze.OakDSource(node)
    node.receive(INFO, _info_msg())
    node.receive(DEPTH, _depth_msg(4.8, 800), _depth_msg(5.0, 1000), _depth_msg(5.2, 1200))
    node.receive(COLOR, _color_msg(5.0015))
    frame = src.poll_latest()
    assert frame.depth_status == geo.STATUS_OK
    assert int(frame.depth_mm[0, 0]) == 1000


def test_oak_decodes_only_the_newest_frame(node):
    """Кадры между вопросами не распаковываются, повторный вопрос — тоже даром."""
    src = gaze.OakDSource(node)
    assert src.poll_latest() is None
    node.receive(COLOR, *(_color_msg(t) for t in (1.0, 1.2, 1.4)))
    assert node.decoded == []
    frame = src.poll_latest()
    assert frame.stamp == pytest.approx(1.4)
    assert src.poll_latest() is frame
    assert len(node.decoded) == 1


def test_oak_late_depth_is_attached_by_the_next_question(node):
    """Depth пришёл ПОСЛЕ своего RGB — связывание повторяется."""
    src = gaze.OakDSource(node)
    node.receive(INFO, _info_msg())
    node.receive(COLOR, _color_msg(7.0))
    assert src.poll_latest().depth_status == geo.STATUS_NO_DEPTH_STREAM
    node.receive(DEPTH, _depth_msg(7.03, 900))
    frame = src.poll_latest()
    assert frame.stamp == pytest.approx(7.0)
    assert frame.depth_status == geo.STATUS_OK
    assert int(frame.depth_mm[0, 0]) == 900


def test_oak_stopped_source_keeps_the_last_frame(node):
    src = gaze.OakDSource(node)
    node.receive(COLOR, _color_msg(1.0))
    frame = src.poll_latest()
    src.stop()
    node.receive(COLOR, _color_msg(2.0))
    assert src.poll_latest() is frame


def test_oak_depth_out_of_sync(node):
    src = gaze.OakDSource(node, depth_sync_tolerance_sec=0.15)
    node.receive(INFO, _info_msg())
    node.receive(DEPTH, _depth_msg(10.0))
    node.receive(COLOR, _color_msg(10.2))
    frame = src.poll_latest()
    assert frame.depth_status == geo.STATUS_DEPTH_OUT_OF_SYNC
    assert frame.depth_mm is None


def test_oak_depth_size_mismatch(node):
    src = gaze.OakDSource(node)
    node.receive(INFO, _info_msg())
    node.receive(DEPTH, _depth_msg(1.0, w=W // 2, h=H // 2))
    node.receive(COLOR, _color_msg(1.0))
    frame = src.poll_latest()
    assert frame.depth_status == geo.STATUS_DEPTH_SIZE_MISMATCH
    assert frame.depth_mm is None


def test_oak_no_camera_info(node):
    src = gaze.OakDSource(node)
    node.receive(DEPTH, _depth_msg(1.0))
    node.receive(COLOR, _color_msg(1.0))
    frame = src.poll_latest()
    assert frame.depth_status == geo.STATUS_NO_CAMERA_INFO
    assert frame.intrinsics is None


def test_oak_camera_info_size_mismatch(node):
    src = gaze.OakDSource(node)
    node.receive(INFO, _info_msg(w=W * 2, h=H * 2))
    node.receive(DEPTH, _depth_msg(1.0))
    node.receive(COLOR, _color_msg(1.0))
    assert src.poll_latest().depth_status == geo.STATUS_CAMERA_INFO_SIZE_MISMATCH


def test_oak_frame_with_depth_feeds_geometry(node):
    """Сквозной путь шва: Frame с глубиной → estimate_position → 1.5 м."""
    src = gaze.OakDSource(node)
    node.receive(INFO, _info_msg())
    node.receive(DEPTH, _depth_msg(3.0, 1500))
    node.receive(COLOR, _color_msg(3.0))
    frame = src.poll_latest()
    est = geo.estimate_position(
        frame.depth_mm, frame.intrinsics, (W / 2.0, H / 2.0, 10.0, 10.0),
        upstream_status=frame.depth_status,
    )
    assert est.valid is True
    assert est.distance_m == pytest.approx(1.5)


# ============================================================================
# Остальные источники — глубины нет
# ============================================================================

def test_ceiling_camera_has_no_depth(ros_stub, monkeypatch):
    monkeypatch.setattr(
        gaze, '_decode_compressed_to_rgb',
        lambda _d: np.zeros((H, W, 3), dtype=np.uint8),
    )
    node = _FakeNode()
    src = gaze.CeilingCameraSource(node)
    assert set(node.subs) == {CEILING}
    assert src.poll_latest() is None
    node.receive(CEILING, *(types.SimpleNamespace(header=_Header(t), data=b'') for t in (1.0, 2.0)))
    frame = src.poll_latest()
    assert frame.stamp == pytest.approx(2.0)
    assert frame.depth_mm is None
    assert frame.depth_status == geo.STATUS_NO_DEPTH_STREAM
    src.stop()
    assert node.destroyed == [CEILING]


def test_stub_source_has_no_depth():
    frame = gaze.StubSource(period_sec=0.0).wait_for_first_frame(0.0)
    assert frame.depth_mm is None
    assert frame.depth_status == geo.STATUS_NO_DEPTH_STREAM

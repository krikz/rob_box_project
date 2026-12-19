"""Глубина в цвете по шкале в метрах (#5785): одна шкала на все кадры, «нет данных» — чёрный."""

from __future__ import annotations

import pytest

from rob_box_quest.streams.depth import DEPTH_FAR_MM, DEPTH_NEAR_MM, depth_compressed_to_jpeg

cv2 = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")


def _png(depth_mm) -> bytes:
    ok, buf = cv2.imencode(".png", depth_mm.astype(np.uint16))
    assert ok
    return bytes(buf)


def _color(depth_mm, row, col):
    jpeg = depth_compressed_to_jpeg(_png(depth_mm), max_width=None)
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)[row, col].astype(int)


def test_same_distance_gets_the_same_color_whatever_else_is_in_the_frame():
    """По перцентилям стена в 2 м меняла цвет, когда в кадр входил близкий предмет; по метрам — нет."""
    alone = np.full((16, 32), 2000, np.uint16)
    with_near = alone.copy()
    with_near[:, :8] = 400
    a = _color(alone, 8, 24)
    b = _color(with_near, 8, 24)
    assert np.abs(a - b).max() <= 6  # только артефакты JPEG


def test_scale_ends_and_no_data():
    frame = np.zeros((16, 48), np.uint16)
    frame[:, 16:32] = int(DEPTH_NEAR_MM) - 100  # ближе шкалы — синий край
    frame[:, 32:] = int(DEPTH_FAR_MM) + 2000  # дальше шкалы — красный край
    jpeg = depth_compressed_to_jpeg(_png(frame), max_width=None)
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)  # BGR
    no_data, near, far = image[8, 6].astype(int), image[8, 22].astype(int), image[8, 40].astype(int)
    assert no_data.max() <= 12, f"нет данных — чёрный, а не {tuple(no_data)}"
    assert near[0] > 100 and near[2] < 40, f"ближе 0,3 м — синий: {tuple(near)}"
    assert far[2] > 100 and far[0] < 40, f"дальше 5 м — красный: {tuple(far)}"

"""tape_check.py (#6302, «На полу» п. 4): сводка глубины OAK-D и меток против рулетки — чистая часть без ROS."""

from __future__ import annotations

import importlib.util
import math
import sys
from collections import Counter
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "docker" / "vision" / "scripts" / "vision-hailo" / "tape_check.py"

_spec = importlib.util.spec_from_file_location("tape_check", SCRIPT)
tc = importlib.util.module_from_spec(_spec)
assert _spec.loader is not None
sys.modules["tape_check"] = tc  # dataclass ищет свой модуль в sys.modules
_spec.loader.exec_module(tc)


def test_percentile_matches_linear_interpolation():
    values = [4.0, 1.0, 3.0, 2.0]
    assert tc.percentile(values, 50) == pytest.approx(2.5)
    assert tc.percentile(values, 10) == pytest.approx(1.3)
    assert tc.percentile(values, 90) == pytest.approx(3.7)
    assert tc.percentile([2.0], 90) == 2.0
    assert math.isnan(tc.percentile([], 50))


def test_only_apriltag_frames_count_as_tags():
    assert tc.tag_key("tag36h11:21") == "tag36h11:21"
    assert tc.tag_key("/tag36h11:007") == "tag36h11:7"
    assert tc.tag_key("camera_color_optical_frame") is None
    assert tc.tag_key("base_link") is None


def test_summary_against_the_tape_and_the_depth_failures():
    series = tc.Series()
    for value in (2.05, 2.10, 2.15):
        series.add(value, (0.1, -0.2, value))
    series.invalid.update({"depth_invalid": 2})
    line = tc.summary_line("person", series, truth=2.0)
    assert "n=3 медиана 2.100 м" in line
    assert "ошибка +0.100 м (+5.0 %)" in line
    assert "xyz +0.100/-0.200/+2.100" in line
    assert "без глубины 2 из 5 (depth_invalid 2)" in line


def test_report_lists_classes_then_tags_and_says_when_nothing_came():
    person, tag = tc.Series(), tc.Series()
    person.add(1.0)
    tag.add(1.5)
    lines = tc.report({"person": person}, {"tag36h11:21": tag}, truth=None)
    assert lines[0].startswith("person:") and lines[1].startswith("tag36h11:21:")
    assert "ошибка" not in "".join(lines)
    assert tc.report({}, {}, truth=2.0) == ["ни наблюдений, ни меток за время замера"]
    empty = tc.Series(invalid=Counter({"no_depth_stream": 4}))
    assert "замеров нет" in tc.summary_line("face", empty, truth=2.0)


# --- глубина стерео в точке метки против её позы (сверка без рулетки) ---

#: Матрица цветной камеры OAK-D-LITE на Lyrical, 1280×720 (fx с робота 20.12; центр — середина кадра).
K = (919.1, 0.0, 640.0, 0.0, 919.1, 360.0, 0.0, 0.0, 1.0)


class FakeImage:
    """Кадр глубины 16UC1: ``fill`` мм везде, ``patch`` — (левый, верхний, правый, нижний, мм)."""

    def __init__(self, width=1280, height=720, fill=0, patch=None, encoding="16UC1", big_endian=False):
        self.width, self.height, self.step = width, height, width * 2
        self.encoding, self.is_bigendian = encoding, big_endian
        order = "big" if big_endian else "little"
        row = bytearray(int(fill).to_bytes(2, order) * width)
        rows = [bytearray(row) for _ in range(height)]
        if patch is not None:
            left, top, right, bottom, value = patch
            for line in range(top, bottom + 1):
                rows[line][2 * left : 2 * (right + 1)] = int(value).to_bytes(2, order) * (right - left + 1)
        self.data = bytes(b"".join(rows))


def test_project_puts_the_optical_axis_at_the_principal_point():
    assert tc.project(K, (0.0, 0.0, 1.4)) == pytest.approx((640.0, 360.0))
    u, v = tc.project(K, (0.14, -0.07, 1.4))
    assert (u, v) == pytest.approx((640.0 + 91.91, 360.0 - 45.955))
    assert tc.project(K, (0.0, 0.0, 0.0)) is None
    assert tc.project(K, (0.1, 0.1, -1.0)) is None


def test_window_stays_inside_the_tag_and_never_collapses():
    # 0,119 м на 1,4 м при fx 919,1 — 78 точек; четверть стороны в каждую сторону от центра.
    assert tc.tag_window_half_px(919.1, 1.4) == 19
    assert tc.tag_window_half_px(919.1, 20.0) == 2


def test_window_reads_millimetres_skips_zeros_and_refuses_a_clipped_window():
    image = FakeImage(fill=0, patch=(630, 350, 650, 370, 1415))
    values, total = tc.window_depths_m(image.data, image.width, image.height, image.step, 640.0, 360.0, 10)
    assert total == 21 * 21 and len(values) == total and set(values) == {1.415}
    # Окно шире заплатки: вокруг нули — «нет глубины», в значения не попадают.
    values, total = tc.window_depths_m(image.data, image.width, image.height, image.step, 640.0, 360.0, 20)
    assert total == 41 * 41 and len(values) == 21 * 21
    assert tc.window_depths_m(image.data, image.width, image.height, image.step, 5.0, 360.0, 10) is None
    assert tc.window_depths_m(image.data, image.width, image.height, image.step, 640.0, 715.0, 10) is None


def test_big_endian_frame_reads_the_same_millimetres():
    image = FakeImage(fill=2000, big_endian=True)
    values, _ = tc.window_depths_m(image.data, image.width, image.height, image.step, 640.0, 360.0, 2, big_endian=True)
    assert set(values) == {2.0}


def test_sample_takes_depth_at_the_tag_and_compares_z_not_range():
    depth = tc.TagDepth()
    # Метка в стороне от оси: расстояние до неё 1,414 м, а z — 1,400 м; кадр глубины хранит z.
    xyz = (0.14, -0.07, 1.400)
    u, v = tc.project(K, xyz)
    image = FakeImage(fill=3000, patch=(int(u) - 25, int(v) - 25, int(u) + 25, int(v) + 25, 1415))
    tc.sample_tag(depth, xyz, 0.05, K, (1280, 720), image)
    assert depth.stereo_z == [pytest.approx(1.415)] and depth.tag_z == [1.4] and depth.window_px == [19]
    line = tc.tag_depth_line("tag36h11:21", depth)
    assert line.startswith("tag36h11:21 стерео: n=1 z метки 1.400 м, z глубины 1.415 м")
    assert "разница +0.015 м (+1.1 %), окно ±19 точек" in line
    assert line.endswith("сторона метки по глубине 0.120 м (в конфиге 0.119)")


@pytest.mark.parametrize(
    "kwargs, reason",
    [
        ({"age": 0.8}, "нет позы ближе 0.5 с"),
        ({"image": FakeImage(fill=1400, encoding="32FC1")}, "кодировка 32FC1"),
        ({"image": FakeImage(width=640, height=480, fill=1400)}, "глубина 640x480 не выровнена к 1280x720"),
        ({"xyz": (0.0, 0.0, -1.0)}, "метка за камерой"),
        ({"xyz": (0.95, 0.0, 1.4)}, "окно за кадром"),
        ({"image": FakeImage(fill=0, patch=(640, 360, 645, 365, 1400))}, "дыра в глубине"),
    ],
)
def test_sample_names_why_a_frame_was_skipped(kwargs, reason):
    depth = tc.TagDepth()
    tc.sample_tag(
        depth,
        kwargs.get("xyz", (0.0, 0.0, 1.4)),
        kwargs.get("age", 0.05),
        K,
        (1280, 720),
        kwargs.get("image", FakeImage(fill=1400)),
    )
    assert depth.stereo_z == [] and depth.skipped == Counter({reason: 1})


def test_depth_line_reports_the_median_difference_and_the_skips():
    depth = tc.TagDepth()
    for stereo in (2.80, 2.90, 3.00):
        depth.add(1.40, stereo, 19)
    depth.skipped.update({"дыра в глубине": 2})
    line = tc.tag_depth_line("tag36h11:21", depth)
    # Ступенчатая глубина ×2 видна сразу: разница в метр с лишним, а не в сантиметры.
    assert "n=3 z метки 1.400 м, z глубины 2.900 м, разница +1.500 м (+107.1 %)" in line
    assert line.endswith("пропущено: дыра в глубине 2")


def test_depth_line_names_the_tag_side_the_depth_implies():
    # Робот 21.12.2026, метка 21: поза 1,408 м, глубина и лидар 1,896 м — метка 16 см при 0,119 в конфиге.
    depth = tc.TagDepth()
    depth.add(1.408, 1.896, 19)
    assert "сторона метки по глубине 0.160 м (в конфиге 0.119)" in tc.tag_depth_line("tag36h11:21", depth)
    assert tc.tag_depth_line("tag36h11:7", tc.TagDepth()) == "tag36h11:7 стерео: замеров нет"


def test_report_puts_the_stereo_lines_after_the_tags():
    tag, depth = tc.Series(), tc.TagDepth()
    tag.add(1.5)
    depth.add(1.40, 1.41, 19)
    lines = tc.report({}, {"tag36h11:21": tag}, None, {"tag36h11:21": depth})
    assert [line.split(":")[0] + ":" + line.split(":")[1].split()[0] for line in lines] == ["tag36h11:21", "tag36h11:21"]
    assert lines[0].startswith("tag36h11:21: n=1") and lines[1].startswith("tag36h11:21 стерео: n=1")
    # Прежний вызов без глубины — прежняя сводка.
    assert tc.report({}, {"tag36h11:21": tag}, None) == lines[:1]


def test_depth_frame_takes_the_pose_nearest_in_time_not_the_latest():
    history = [(10.0, (0.0, 0.0, 1.40)), (10.2, (0.0, 0.0, 1.41)), (10.4, (0.0, 0.0, 1.42))]
    # Кадр глубины снимка 10,0 пришёл, когда /tf уже ушёл на два кадра вперёд.
    age, xyz = tc.nearest_pose(history, 10.01)
    assert age == pytest.approx(0.01) and xyz == (0.0, 0.0, 1.40)
    age, xyz = tc.nearest_pose(history, 11.5)
    assert age == pytest.approx(1.1) and xyz == (0.0, 0.0, 1.42)
    assert tc.nearest_pose([], 10.0) is None


# --- кадр глубины и поза одного снимка приходят в любом порядке ---


def _pairing(**kwargs):
    pairing = tc.TagDepthPairing(**kwargs)
    pairing.set_camera(K, (1280, 720))
    return pairing


def test_frame_waits_for_the_pose_of_its_own_shot():
    pairing = _pairing()
    pairing.add_pose("tag36h11:21", 10.0, (0.0, 0.0, 1.40))
    # Глубина снимка 10,2 пришла раньше его /tf: с позой 10,0 кадр не сводим — ждём.
    pairing.add_frame(10.2, FakeImage(fill=1500))
    assert pairing.depths["tag36h11:21"].stereo_z == []
    pairing.add_pose("tag36h11:21", 10.2, (0.0, 0.0, 1.50))
    assert pairing.depths["tag36h11:21"].tag_z == [1.5]
    # Следующие позы тот же кадр второй раз не считают.
    pairing.add_pose("tag36h11:21", 10.4, (0.0, 0.0, 1.50))
    assert pairing.flush()["tag36h11:21"].stereo_z == [pytest.approx(1.5)]


def test_pose_that_came_first_is_paired_at_once():
    pairing = _pairing()
    pairing.add_pose("tag36h11:21", 10.0, (0.0, 0.0, 1.40))
    pairing.add_frame(10.004, FakeImage(fill=1400))
    assert pairing.depths["tag36h11:21"].stereo_z == [pytest.approx(1.4)]


def test_shot_without_its_own_pose_takes_the_nearest_one_at_the_end():
    pairing = _pairing()
    pairing.add_pose("tag36h11:21", 10.0, (0.0, 0.0, 1.40))
    pairing.add_frame(10.2, FakeImage(fill=1400))  # в этом снимке метку детектор пропустил
    pairing.add_frame(12.0, FakeImage(fill=1400))  # а здесь метки уже не было
    depth = pairing.flush()["tag36h11:21"]
    assert depth.stereo_z == [pytest.approx(1.4)]
    assert depth.skipped == Counter({"нет позы ближе 0.5 с": 1})


def test_queue_overflow_settles_the_oldest_frame():
    pairing = _pairing(waiting=2)
    pairing.add_pose("tag36h11:21", 10.0, (0.0, 0.0, 1.40))
    for stamp in (10.2, 10.4):
        pairing.add_frame(stamp, FakeImage(fill=1400))
    assert pairing.depths["tag36h11:21"].stereo_z == []
    pairing.add_frame(10.6, FakeImage(fill=1400))  # вытесняет кадр 10,2 — он берёт ближайшую позу
    assert len(pairing.depths["tag36h11:21"].stereo_z) == 1
    assert pairing.frames == 3


def test_frames_before_camera_info_are_named_not_lost():
    pairing = tc.TagDepthPairing()
    pairing.add_pose("tag36h11:21", 10.0, (0.0, 0.0, 1.40))
    pairing.add_frame(10.0, FakeImage(fill=1400))
    assert pairing.flush()["tag36h11:21"].skipped == Counter({"нет camera_info": 1})

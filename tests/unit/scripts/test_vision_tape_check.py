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

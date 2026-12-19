"""#5888: «вижу сейчас» — какие метки потолка видит камера, строкой /ceiling_tags/seen для консоли и шлема.

Проверяется решение «когда публиковать» (смена набора, повтор, не чаще 5 Гц, устаревание) и формат строки, плюс что
launch детектора потолка поднимает узел рядом с детектором. ROS не нужен.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "docker" / "vision" / "scripts" / "ceiling-camera" / "ceiling_tags_seen.py"
LAUNCH = REPO_ROOT / "docker" / "vision" / "config" / "ceiling-camera" / "launch" / "ceiling_apriltag.launch.py"


def _load():
    spec = importlib.util.spec_from_file_location("ceiling_tags_seen", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    sys.modules["ceiling_tags_seen"] = module
    spec.loader.exec_module(module)
    return module


seen = _load()


def test_first_set_goes_out_at_once_and_a_change_too():
    gate = seen.SeenGate()
    gate.on_detections(10.0, [107, 100, 100])
    assert gate.due(10.0) == (100, 107)
    gate.on_detections(10.3, [107])
    assert gate.due(10.3) == (107,)


def test_same_set_is_repeated_every_two_seconds_not_every_frame():
    gate = seen.SeenGate()
    sent = []
    for step in range(26):  # 5 Гц детектора, 5 с
        now = 10.0 + step * 0.2
        gate.on_detections(now, [108])
        if gate.due(now) is not None:
            sent.append(round(now, 1))
    assert sent == [10.0, 12.0, 14.0]


def test_not_more_often_than_five_hz_even_when_the_set_flickers():
    gate = seen.SeenGate()
    sent = []
    for step in range(20):  # набор меняется каждые 0,05 с
        now = 10.0 + step * 0.05
        gate.on_detections(now, [100 + step % 2])
        if gate.due(now) is not None:
            sent.append(now)
    gaps = [b - a for a, b in zip(sent, sent[1:])]
    assert sent and min(gaps) >= 0.2 - 1e-9


def test_silent_detector_empties_the_set():
    gate = seen.SeenGate()
    gate.on_detections(10.0, [108])
    assert gate.due(10.0) == (108,)
    assert gate.due(12.0) == (108,)  # повтор: детектор молчит 2 с — ещё не устарело
    assert gate.due(13.5) == ()  # молчит дольше 3 с — метки уже не видно, смена набора


def test_payload_is_compact_json_with_time_and_ids():
    text = seen.payload(1797360000.12345, (100, 107))
    assert json.loads(text) == {"t": 1797360000.123, "ids": [100, 107]}
    assert " " not in text


def test_launch_runs_the_relay_next_to_the_detector():
    text = LAUNCH.read_text(encoding="utf-8")
    assert '"/scripts/ceiling_tags_seen.py"' in text and 'name="ceiling_tags_seen"' in text
    assert seen.DETECTIONS_TOPIC == "/ceiling_camera/apriltag/detections"
    assert seen.SEEN_TOPIC == "/ceiling_tags/seen"

"""Шаг узлов rtabmap задан в запуске явно и не берётся из базы карты (#5307).

Узел rtabmap на старте восстанавливает из открытой базы каждый параметр, которого нет среди явных
параметров запуска. Стенд HIL 10.12.2026, боевой запуск на карте, снятой с ``RGBD/LinearUpdate`` 0.3:
``ros2 param get /rtabmap/rtabmap RGBD/LinearUpdate`` → 0.3; с явным значением в запуске → 0.1.

Что держат тесты: оба параметра шага есть в ``RTABMAP_PARAMS`` с боевыми значениями и доезжают до словаря
параметров узла rtabmap в launch-файле. Что узел с ними стартует, проверено на стенде (PR), не здесь.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
PATCH_SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "patch_rtabmap_launch.py"

_spec = importlib.util.spec_from_file_location("patch_rtabmap_launch", PATCH_SCRIPT)
patch_rtabmap_launch = importlib.util.module_from_spec(_spec)
assert _spec is not None and _spec.loader is not None
_spec.loader.exec_module(patch_rtabmap_launch)

# Срез rtabmap.launch.py (rtabmap_launch humble): словари параметров узлов rtabmap и icp_odometry.
LAUNCH_SLICE = """
        Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap',
            parameters=[{
                "subscribe_scan": LaunchConfiguration('subscribe_scan'),
                "Mem/IncrementalMemory": LaunchConfiguration('localization'),
            }],
            remappings=[
                ("tag_detections", LaunchConfiguration('tag_topic')),
            ]),
        Node(
            package='rtabmap_odom', executable='icp_odometry', name='icp_odometry',
            parameters=[{
                "frame_id": LaunchConfiguration('frame_id'),
            }]),
"""


@pytest.mark.parametrize("name", ["RGBD/LinearUpdate", "RGBD/AngularUpdate"])
def test_node_step_is_explicit_with_production_value(name: str) -> None:
    assert patch_rtabmap_launch.RTABMAP_PARAMS[name] == "0.1"


def test_node_step_reaches_rtabmap_node_dict(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(LAUNCH_SLICE, encoding="utf-8")
    monkeypatch.setattr(patch_rtabmap_launch, "LAUNCH_FILE", str(launch_file))

    assert patch_rtabmap_launch.patch() is True

    patched = launch_file.read_text(encoding="utf-8")
    rtabmap_dict = patched[patched.index("executable='rtabmap'") : patched.index("executable='icp_odometry'")]
    assert '"RGBD/LinearUpdate": "0.1",' in rtabmap_dict
    assert '"RGBD/AngularUpdate": "0.1",' in rtabmap_dict
    # явные параметры стоят в словаре до режима, который launch задаёт сам
    assert rtabmap_dict.index('"RGBD/LinearUpdate"') < rtabmap_dict.index('"Mem/IncrementalMemory"')


def test_patch_is_idempotent_for_node_step(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(LAUNCH_SLICE, encoding="utf-8")
    monkeypatch.setattr(patch_rtabmap_launch, "LAUNCH_FILE", str(launch_file))

    assert patch_rtabmap_launch.patch() is True
    once = launch_file.read_text(encoding="utf-8")
    assert patch_rtabmap_launch.patch() is True

    assert launch_file.read_text(encoding="utf-8") == once
    assert once.count('"RGBD/LinearUpdate"') == 1

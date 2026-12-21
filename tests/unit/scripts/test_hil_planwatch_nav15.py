"""planwatch.py читает оценки DWB и журнал дерева обеих версий Nav2 (#6302).

В Nav2 1.1.20 (Humble) ``dwb_msgs/Trajectory2D.poses`` — ``geometry_msgs/Pose2D`` (``x``, ``y``, ``theta``), в Nav2 1.5
(Lyrical) — ``geometry_msgs/Pose`` (``position``, ``orientation``). Разбор события ``--eval`` читал позу по-старому и на
Lyrical бросал ``AttributeError: 'Pose' object has no attribute 'x'`` (воспроизведено 20.12.2026 в образе Lyrical с
``dwb_msgs`` 1.5.4): первая строка EVALTICK печаталась, файл ``eval_event_<k>.jsonl`` не писался — пропадал разбор
того самого прогона, ради которого запись включали. Узел проверки пути в дереве Nav2 1.5 зовётся ``ValidatePath``, а
слушатель считал повторы «путь годен» только по имени ``IsPathValid``.

ROS в тесте нет. Сообщения — простые объекты с теми же полями, что у настоящих: у позы Lyrical нет ``x`` и ``theta``,
у позы Humble нет ``position`` (сверено с ``Trajectory2D.msg`` тегов Nav2 1.1.20 и 1.5.4).
"""

from __future__ import annotations

import importlib
import json
import math
import sys
import types
from pathlib import Path

import pytest

pytest.importorskip("numpy")

TURNS_DIR = Path(__file__).resolve().parents[3] / "scripts" / "hil" / "turns"
ROS_MODULES = (
    "rclpy",
    "rclpy.executors",
    "rclpy.node",
    "rclpy.parameter",
    "rclpy.serialization",
    "rclpy.signals",
    "rclpy.time",
)
END_POSE = (0.16, 0.012, 0.12)


def _humble_pose(x, y, yaw):
    """geometry_msgs/Pose2D — поза траектории DWB в Nav2 1.1.20."""
    return types.SimpleNamespace(x=x, y=y, theta=yaw)


def _lyrical_pose(x, y, yaw):
    """geometry_msgs/Pose — поза траектории DWB в Nav2 1.5."""
    return types.SimpleNamespace(
        position=types.SimpleNamespace(x=x, y=y, z=0.0),
        orientation=types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
    )


POSE_KINDS = {"humble": _humble_pose, "lyrical": _lyrical_pose}


def _score(name, raw_score, scale):
    return types.SimpleNamespace(name=name, raw_score=raw_score, scale=scale)


def _sample(vx, wz, poses, scores, total):
    velocity = types.SimpleNamespace(x=vx, y=0.0, theta=wz)
    return types.SimpleNamespace(traj=types.SimpleNamespace(velocity=velocity, poses=poses), scores=scores, total=total)


def _evaluation(make_pose):
    """Такт оценок DWB: образец «вперёд», образец «назад» и образец, отвергнутый критиком."""
    forward = _sample(
        0.16,
        0.1,
        [make_pose(0.0, 0.0, 0.0), make_pose(*END_POSE)],
        [_score("PathAlign", 2.0, 32.0), _score("GoalDist", 1.5, 24.0)],
        100.0,
    )
    backward = _sample(
        -0.03,
        0.0,
        [make_pose(0.0, 0.0, 0.0), make_pose(-0.03, 0.0, 0.0)],
        [_score("PathAlign", 2.0, 32.0), _score("GoalDist", 1.4, 24.0)],
        97.6,
    )
    rejected = _sample(0.2, 0.4, [make_pose(0.0, 0.0, 0.0)], [_score("Oscillation", -1.0, 1.0)], -1.0)
    header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=66, nanosec=130_000_000), frame_id="odom")
    return types.SimpleNamespace(header=header, twists=[forward, backward, rejected], best_index=1)


@pytest.fixture
def planwatch(monkeypatch):
    for name in ROS_MODULES:
        monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    sys.modules["rclpy"].executors = sys.modules["rclpy.executors"]
    sys.modules["rclpy.node"].Node = object
    sys.modules["rclpy.parameter"].Parameter = object
    # Слушатель хранит такты сырыми байтами и разбирает их позже; здесь «сырой такт» — само сообщение.
    sys.modules["rclpy.serialization"].deserialize_message = lambda raw, _message_type: raw
    sys.modules["rclpy.signals"].SignalHandlerOptions = object
    sys.modules["rclpy.time"].Time = object
    monkeypatch.syspath_prepend(str(TURNS_DIR))
    monkeypatch.delitem(sys.modules, "planwatch", raising=False)
    module = importlib.import_module("planwatch")
    yield module
    sys.modules.pop("planwatch", None)


def _watch(planwatch, out_dir=""):
    """Слушатель без ROS: только поля, которые читают разбор события и журнал дерева."""
    watch = planwatch.Watch.__new__(planwatch.Watch)
    watch.sim = lambda: 12.5
    watch.eval_type = object
    watch.eval_events = []
    watch.out_dir = out_dir
    watch.valid_ticks = 0
    return watch


@pytest.mark.parametrize("kind", sorted(POSE_KINDS))
def test_pose_reader_takes_the_pose_of_either_nav2(planwatch, kind):
    x, y, yaw = planwatch.pose_xy_yaw(POSE_KINDS[kind](-1.25, 0.4, math.radians(135)))
    assert (x, y) == (-1.25, 0.4)
    assert yaw == pytest.approx(math.radians(135))


def test_tick_record_is_the_same_on_humble_and_lyrical_poses(planwatch):
    watch = _watch(planwatch)
    records = {
        kind: watch._tick_record(0, 7, 66.2, 66.13, _evaluation(make_pose)) for kind, make_pose in POSE_KINDS.items()
    }
    assert records["lyrical"] == records["humble"]
    record = records["lyrical"]
    assert record["pose"] == [0.0, 0.0, 0.0]
    assert record["critics"] == ["PathAlign", "GoalDist"]
    forward, backward, rejected = record["samples"]
    assert forward[:5] == [0.16, 0.1, 100.0, 2, [0.16, 0.012, 0.12]]
    assert backward[4] == [-0.03, 0.0, 0.0]
    assert rejected[5] == "Oscillation", "отвергнутый образец назван критиком, а не оценками"


@pytest.mark.parametrize("kind", sorted(POSE_KINDS))
def test_event_file_is_written_for_either_nav2(planwatch, kind, tmp_path, capsys):
    """Событие EVALDUMP доходит до файла: на позах Lyrical разбор обрывался после первой строки EVALTICK."""
    watch = _watch(planwatch, out_dir=str(tmp_path))
    watch.eval_events.append(
        {
            "index": 0,
            "t": 66.15,
            "cmd": (-0.03, 0.0),
            "previous": (0.16, 0.1),
            "ticks": [(7, 66.2, _evaluation(POSE_KINDS[kind])), (8, 66.25, _evaluation(POSE_KINDS[kind]))],
            "plans": [],
            "costmaps": [],
        }
    )

    watch.finish()

    out = capsys.readouterr().out
    assert out.count("EVALTICK ev=0") == 2
    assert "EVALDUMP ev=0 записан" in out
    lines = (tmp_path / "eval_event_0.jsonl").read_text(encoding="utf-8").splitlines()
    head, first, second = (json.loads(line) for line in lines)
    assert head["event"] == {"index": 0, "t": 66.15, "cmd": [-0.03, 0.0], "previous": [0.16, 0.1]}
    assert [first["tick"], second["tick"]] == [7, 8]
    assert first["samples"][0][4] == [0.16, 0.012, 0.12]
    assert first["best_index"] == 1


def test_path_valid_repeats_are_counted_under_both_node_names(planwatch, capsys):
    """«Путь годен» идёт каждый герц: его считают, а не печатают — и в Humble (IsPathValid), и в 1.5 (ValidatePath)."""
    watch = _watch(planwatch)
    events = [
        ("IsPathValid", "IDLE", "SUCCESS"),
        ("ValidatePath", "IDLE", "SUCCESS"),
        ("ValidatePath", "SUCCESS", "FAILURE"),
        ("ComputePathToPose", "IDLE", "RUNNING"),
        ("FollowPath", "IDLE", "RUNNING"),
    ]
    log = types.SimpleNamespace(
        event_log=[
            types.SimpleNamespace(node_name=name, previous_status=previous, current_status=current)
            for name, previous, current in events
        ]
    )

    watch.on_bt(log)

    assert watch.valid_ticks == 2
    printed = capsys.readouterr().out.splitlines()
    assert printed == [
        "BT sim=12.50 node=ValidatePath SUCCESS→FAILURE",
        "BT sim=12.50 node=FollowPath IDLE→RUNNING",
    ]

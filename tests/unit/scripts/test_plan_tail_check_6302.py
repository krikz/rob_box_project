"""Хвост пути NavFn за увиденной стеной по bag (#4771, #6302): правило scripts/hil/diagnostics/plan_tail_check.py.

Правило — то же, что NavfnPlanner::pathTailBlocked в docker/main/nav2/navfn_refuse_unknown_tail.patch.
Чтение bag (rosbag2_py) здесь не проверяется: ROS в юнит-тестах нет.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location(
    "plan_tail_check", ROOT / "scripts" / "hil" / "diagnostics" / "plan_tail_check.py"
)
plan_tail = importlib.util.module_from_spec(_spec)
sys.modules["plan_tail_check"] = plan_tail
_spec.loader.exec_module(plan_tail)

FREE = 0
INSCRIBED = 253
LETHAL = 254
UNKNOWN = 255


def test_tail_in_unknown_beyond_a_seen_wall_is_blocked_at_the_first_unknown_cell():
    # Depot M1 (bag depot4694_20261117T1235Z): хвост в 255 за клеткой 253.
    costs = [FREE, 40, 120, INSCRIBED, UNKNOWN, UNKNOWN, UNKNOWN]
    assert plan_tail.tail_blocked(costs) == ("unknown_after_seen_wall", 4)


def test_lethal_cell_on_the_path_is_blocked():
    assert plan_tail.tail_blocked([FREE, 100, LETHAL, FREE]) == ("lethal_on_path", 2)


def test_unknown_before_any_seen_wall_is_allowed():
    # Цель в ещё не обследованном, путь до границы известного свободен.
    assert plan_tail.tail_blocked([FREE, FREE, UNKNOWN, UNKNOWN]) == (None, None)


def test_inscribed_without_unknown_tail_is_allowed():
    assert plan_tail.tail_blocked([FREE, 180, INSCRIBED, 180, FREE]) == (None, None)


def test_unknown_then_wall_then_unknown_is_blocked():
    assert plan_tail.tail_blocked([UNKNOWN, FREE, INSCRIBED, UNKNOWN]) == ("unknown_after_seen_wall", 3)


def test_lethal_later_on_the_path_wins_over_an_earlier_unknown_tail():
    # C++ запоминает первую неизвестную клетку за стеной и идёт дальше; летальная клетка возвращает сразу.
    costs = [FREE, INSCRIBED, UNKNOWN, UNKNOWN, LETHAL]
    assert plan_tail.tail_blocked(costs) == ("lethal_on_path", 4)


def test_world_to_map_matches_costmap2d_bounds():
    args = (0.0, 0.0, 0.05, 10, 10)
    assert plan_tail.world_to_map(0.0, 0.0, *args) == (0, 0)
    assert plan_tail.world_to_map(0.499, 0.026, *args) == (9, 0)
    assert plan_tail.world_to_map(0.5, 0.0, *args) is None
    assert plan_tail.world_to_map(-0.001, 0.0, *args) is None


def test_points_off_the_map_are_skipped_like_the_patch():
    size_x, size_y = 4, 1
    data = bytes([FREE, INSCRIBED, UNKNOWN, FREE])
    grid = (0.0, 0.0, 1.0, size_x, size_y, data)
    points = [(-5.0, 0.0), (0.5, 0.5), (1.5, 0.5), (9.0, 0.5), (2.5, 0.5)]
    assert plan_tail.path_costs(points, grid) == [FREE, INSCRIBED, UNKNOWN]
    assert plan_tail.check_plan(points, grid) == ("unknown_after_seen_wall", 2, 3)


def test_path_on_known_floor_is_not_exposed_to_the_rule():
    # Depot 21.12, точки на полу: путь по известному, у цели одна неизвестная клетка, стены на пути нет.
    assert plan_tail.path_exposure([FREE, 40, 29, 29]) == {
        "unknown": 0,
        "seen_wall": 0,
        "goal_unknown": 0,
        "exposed": 0,
    }
    assert plan_tail.path_exposure([FREE, 40, UNKNOWN, 29])["exposed"] == 0
    assert plan_tail.path_exposure([])["exposed"] == 0


def test_path_into_the_unexplored_or_past_a_wall_is_exposed():
    # Цель в необследованном: правило путь смотрело и пропустило — это испытание, не пустой проход.
    assert plan_tail.path_exposure([FREE, FREE, UNKNOWN, UNKNOWN]) == {
        "unknown": 2,
        "seen_wall": 0,
        "goal_unknown": 1,
        "exposed": 1,
    }
    # Неизвестное и клетка стены на одном пути — тоже испытание, даже если цель известна.
    assert plan_tail.path_exposure([UNKNOWN, FREE, INSCRIBED, 60])["exposed"] == 1
    assert plan_tail.path_exposure([FREE, INSCRIBED, UNKNOWN, UNKNOWN])["seen_wall"] == 1


def _costmap(cells, stamp=0.0):
    metadata = NS(origin=NS(position=NS(x=0.0, y=0.0)), resolution=1.0, size_x=len(cells), size_y=1)
    return stamp, plan_tail.COSTMAP_TOPIC, NS(metadata=metadata, data=bytes(cells))


def _plan(cell_indexes, stamp=1.0):
    poses = [NS(pose=NS(position=NS(x=index + 0.5, y=0.5))) for index in cell_indexes]
    return stamp, plan_tail.PLAN_TOPIC, NS(poses=poses)


def test_stream_on_known_floor_counts_no_exposed_plans_and_says_so(capsys):
    stream = [_costmap([FREE, 40, 29, UNKNOWN]), _plan([0, 1, 2]), _plan([1, 2], stamp=2.0)]
    counts = plan_tail.scan_stream(stream, events=True)
    assert counts["plans"] == 2
    assert counts["blocked"] == 0
    assert counts["exposed"] == 0
    assert counts["touched_unknown"] == 0
    assert "unknown=0 seen_wall=0 goal_cost=29" in capsys.readouterr().out
    note = plan_tail.exposure_note(counts)
    assert note is not None
    assert "exposed=0 из 2" in note
    assert "беду не опровергает" in note


def test_stream_with_a_goal_behind_a_seen_wall_is_blocked_and_exposed():
    # Сцена 17.11: цель за стеной — хвост в 255 за клеткой 253.
    stream = [_costmap([FREE, 40, INSCRIBED, UNKNOWN, UNKNOWN]), _plan([0, 1, 2, 3, 4])]
    counts = plan_tail.scan_stream(stream, events=False)
    assert counts["blocked"] == 1
    assert counts["unknown_after_seen_wall"] == 1
    assert counts["exposed"] == 1
    assert counts["goal_unknown"] == 1
    assert counts["touched_wall"] == 1
    assert plan_tail.exposure_note(counts) is None


def test_plan_before_any_costmap_is_not_called_unexposed():
    counts = plan_tail.scan_stream([_plan([0, 1])], events=False)
    assert counts["no_costmap"] == 1
    # Проверенных путей нет вовсе — предупреждать о «неиспытанном правиле» не о чем.
    assert plan_tail.exposure_note(counts) is None


def test_summary_keeps_the_old_fields_first():
    counts = plan_tail.scan_stream([], events=False)
    assert list(counts)[:5] == ["plans", "blocked", "lethal_on_path", "unknown_after_seen_wall", "no_costmap"]

"""Хвост пути NavFn за увиденной стеной по bag (#4771, #6302): правило scripts/hil/diagnostics/plan_tail_check.py.

Правило — то же, что NavfnPlanner::pathTailBlocked в docker/main/nav2/navfn_refuse_unknown_tail.patch.
Чтение bag (rosbag2_py) здесь не проверяется: ROS в юнит-тестах нет.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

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

"""Подписи бед шести доработок Nav2 в журнале nav2 (#6302, раздел 5 первого испытания Lyrical).

Живой стенд не нужен: строки журнала — в форматах, которые пишут Nav2 1.5.4 (тег c98a7dba) и Humble 1.1.20.
Проверяется scripts/hil/nav2_patch_signatures.py.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location(
    "nav2_patch_signatures", ROOT / "scripts" / "hil" / "nav2_patch_signatures.py"
)
signatures = importlib.util.module_from_spec(_spec)
sys.modules["nav2_patch_signatures"] = signatures
_spec.loader.exec_module(signatures)

T0 = 1797732000.0


def line(offset: float, level: str, node: str, message: str) -> str:
    """Строка docker logs nav2: штамп docker, уровень, штамп rcutils, узел, текст."""
    return f"2026-12-20T02:00:00.000000000Z [{level}] [{T0 + offset:.9f}] [{node}]: {message}"


ABORT_154 = "[follow_path] [ActionServer] Aborting handle. error_code:105, error_msg:'Failed to make progress'."
GOAL = "Received a goal, begin computing control effort."
CLEAR_LOCAL_154 = "Received request to clear entirely for all layers in local_costmap"


def test_swallowed_abort_is_a_goal_restart_without_recovery():
    # work() берёт ожидающую цель: снова «Received a goal» через миллисекунды, очистки карты нет.
    log = [
        line(0.0, "INFO", "controller_server", GOAL),
        line(30.0, "ERROR", "controller_server", "Failed to make progress"),
        line(30.001, "WARN", "controller_server", ABORT_154),
        line(30.004, "INFO", "controller_server", GOAL),
    ]
    counts, details = signatures.scan(log)
    assert counts["aborts"] == 1
    assert counts["swallowed"] == 1
    assert any(item.startswith("SIG abort_swallowed") for item in details)


def test_abort_followed_by_tree_recovery_is_not_swallowed():
    # Дерево увидело срыв: очистка local costmap, новый путь, FollowPath снова.
    log = [
        line(0.0, "INFO", "controller_server", GOAL),
        line(30.0, "ERROR", "controller_server", "Failed to make progress"),
        line(30.001, "WARN", "controller_server", ABORT_154),
        line(30.03, "INFO", "local_costmap.local_costmap", CLEAR_LOCAL_154),
        line(30.2, "INFO", "controller_server", GOAL),
    ]
    counts, _ = signatures.scan(log)
    assert counts["aborts"] == 1
    assert counts["swallowed"] == 0


def test_terminate_all_shows_as_double_abort_and_no_restart():
    # Правка controller_progress_abort: снимаются текущая и ожидающая цели — две строки срыва подряд.
    log = [
        line(0.0, "INFO", "controller_server", GOAL),
        line(30.0, "ERROR", "controller_server", "Failed to make progress"),
        line(30.0001, "WARN", "controller_server", ABORT_154),
        line(30.0002, "WARN", "controller_server", ABORT_154),
        line(30.05, "INFO", "local_costmap.local_costmap", CLEAR_LOCAL_154),
    ]
    counts, _ = signatures.scan(log)
    assert counts["double_abort"] == 1
    assert counts["swallowed"] == 0


def test_late_goal_after_window_is_not_counted_as_swallowed():
    log = [
        line(0.0, "WARN", "controller_server", ABORT_154),
        line(signatures.SWALLOW_WINDOW_S + 0.5, "INFO", "controller_server", GOAL),
    ]
    counts, _ = signatures.scan(log)
    assert counts["swallowed"] == 0


def test_stock_progress_after_full_allowance_counts_as_standing_30_s():
    log = [
        line(0.0, "INFO", "controller_server", GOAL),
        line(30.02, "ERROR", "controller_server", "Failed to make progress"),
        line(40.0, "INFO", "controller_server", GOAL),
        line(45.06, "ERROR", "controller_server", "Failed to make progress"),
    ]
    counts, details = signatures.scan(log)
    assert counts["stock_progress"] == 2
    assert counts["stock_progress_30s"] == 1
    assert "follow_path_ran=30.02s" in " ".join(details)


def test_patched_and_patience_failures_are_not_stock_progress():
    log = [
        line(0.0, "INFO", "controller_server", GOAL),
        line(5.08, "ERROR", "controller_server", "Failed to make progress: stuck against obstacle, turn in place"),
        line(6.0, "INFO", "controller_server", GOAL),
        line(8.0, "ERROR", "controller_server", "Failed to make progress: stuck against obstacle"),
        line(9.0, "INFO", "controller_server", GOAL),
        line(9.4, "ERROR", "controller_server", "Controller patience exceeded"),
    ]
    counts, _ = signatures.scan(log)
    assert counts["stock_progress"] == 0
    assert counts["stuck_fast"] == 2
    assert counts["patience"] == 1


def test_navfn_extraction_exhausted_and_plan_from_potential_are_counted():
    log = [
        line(1.0, "WARN", "rclcpp", "[PathCalc] Path extraction exhausted: npath = 4000, max_cycles = 4000"),
        line(
            1.0001,
            "ERROR",
            "planner_server",
            "Failed to create a plan from potential when a legal potential was found. This shouldn't happen.",
        ),
    ]
    counts, _ = signatures.scan(log)
    assert counts["extraction_exhausted"] == 1
    assert counts["plan_from_potential"] == 1


def test_backup_that_fails_on_its_first_tick_is_an_instant_collision():
    # Humble 22.11 (#5101): «Running backup» и через 1–20 мс «Collision Ahead» — колёса не крутились.
    log = [
        line(0.0, "INFO", "local_costmap.local_costmap", "Received request to clear entirely the local_costmap"),
        line(0.02, "INFO", "behavior_server", "Running backup"),
        line(0.021, "WARN", "behavior_server", "Collision Ahead - Exiting DriveOnHeading"),
        line(0.0211, "WARN", "behavior_server", "backup failed:Collision Ahead - Exiting DriveOnHeading"),
    ]
    counts, details = signatures.scan(log)
    assert counts["backups"] == 1
    assert counts["backup_instant_collision"] == 1
    assert abs(counts["backup_since_clear_min"] - 0.02) < 1e-6
    assert "since_local_clear=0.020s" in " ".join(details)


def test_backup_after_costmap_refills_wait_reports_time_since_clear():
    # Дерево ветки ждёт 1 с между очисткой и отъездом (CostmapRefills); отъезд доехал.
    log = [
        line(0.0, "INFO", "local_costmap.local_costmap", CLEAR_LOCAL_154),
        line(
            0.01,
            "INFO",
            "global_costmap.global_costmap",
            "Received request to clear entirely for all layers in global_costmap",
        ),
        line(1.09, "INFO", "behavior_server", "Running backup"),
        line(7.2, "INFO", "behavior_server", "backup completed successfully"),
    ]
    counts, _ = signatures.scan(log)
    assert counts["backups"] == 1
    assert counts["backup_instant_collision"] == 0
    assert abs(counts["backup_since_clear_min"] - 1.09) < 1e-6


def test_lines_without_rcutils_stamp_are_ignored_and_summary_is_one_line():
    log = ["garbage", "", line(0.0, "INFO", "controller_server", GOAL)]
    counts, _ = signatures.scan(log)
    summary = signatures.format_summary(counts)
    assert summary.startswith("NAV2_SIGNATURES aborts=0 swallowed=0")
    assert "backup_since_clear_min=none" in summary
    assert "\n" not in summary


def test_cli_prints_events_and_summary(tmp_path, capsys):
    log_path = tmp_path / "nav2.log"
    log_path.write_text(
        "\n".join(
            [
                line(0.0, "INFO", "controller_server", GOAL),
                line(30.0, "ERROR", "controller_server", "Failed to make progress"),
                line(30.001, "WARN", "controller_server", ABORT_154),
                line(30.004, "INFO", "controller_server", GOAL),
            ]
        ),
        encoding="utf-8",
    )
    assert signatures.main([str(log_path), "--events"]) == 0
    out = capsys.readouterr().out.splitlines()
    assert out[-1].startswith("NAV2_SIGNATURES aborts=1 swallowed=1")
    assert any(item.startswith("SIG abort_swallowed") for item in out[:-1])

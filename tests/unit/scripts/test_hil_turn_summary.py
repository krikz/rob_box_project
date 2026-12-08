"""Сводка стенда разворотов HIL (scripts/hil/turns/turn_summary.py): таблицу строит код по файлам прогонов.

Фикстуры — в формате живых прогонов 07–08.12.2026 (#4377, #4475): ``result.json`` пишет ``turnbench.py``,
строки ``proximity-guard`` — из ``docker logs``. Ни ROS, ни стенд не нужны.
"""

import importlib.util
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
TURNS = ROOT / "scripts" / "hil" / "turns"
_spec = importlib.util.spec_from_file_location("hil_turn_summary", TURNS / "turn_summary.py")
ts = importlib.util.module_from_spec(_spec)
sys.modules["hil_turn_summary"] = ts
_spec.loader.exec_module(ts)

# Живой прогон: Spin 180° в тупике 1.1 м, отказ «Collision Ahead» через 1.1 с (07.12.2026 21:34Z).
SPIN_FAILED = {
    "world": "dead_end",
    "label": "spin_1",
    "spawn": [0.0, 0.0, 0.0],
    "task": 0,
    "kind": "spin",
    "spin": 3.1416,
    "guard_stops": 1,
    "status": "FAILED",
    "sim_s": 1.1,
    "recoveries": 0,
    "path_m": 0.07,
    "rot_truth_rad": 0.47,
    "min_clearance_m": 0.077,
    "costmap_run": {"frames": 4, "frames_with_ghost_near": 0, "lethal_closer_than_wall_frames": 0},
    "T_wo_drift": {"dx_m": 0.015, "dy_m": 0.054, "dyaw_deg": 3.83},
}
GUARD_LOG = """\
[INFO] [1796679212.980752881] [proximity_guard]: 🛡️ скан и одометрия идут — зона под контролем
[WARN] [1796679234.932734182] [proximity_guard]: 🛡️ зона clear → warn (до корпуса 0.23 м) в точке (-0.10, -0.53); v=+0.00 м/с w=+0.60 рад/с
[WARN] [1796679235.689982399] [proximity_guard]: 🛡️ зона warn → stop (до корпуса 0.10 м) в точке (+0.35, +0.39); v=+0.00 м/с w=+0.60 рад/с
[INFO] [1796679235.691404362] [proximity_guard]: 🛡️ HIL: зона stop, на настоящий робот не уходит (HIL_GUARD_SOUND=off)
[INFO] [1796679237.193456425] [proximity_guard]: 🛡️ зона stop → clear (до корпуса —); v=+0.00 м/с w=+0.00 рад/с
"""


def _goal(status, sim_s, **extra):
    task = {"kind": "goal", "status": status, "sim_s": sim_s, "recoveries": 0}
    task.update(extra)
    return json.dumps([task])


def test_split_label_takes_scene_and_repeat():
    assert ts.split_label("turn_out_2") == ("turn_out", 2)
    assert ts.split_label("spin_10") == ("spin", 10)
    # Каталог сбойного прогона и журнал таблицы — не прогоны.
    assert ts.split_label("spin_1.failed") is None
    assert ts.split_label("table") is None


def test_guard_stops_are_entries_into_stop_not_exits():
    """Вход в stop один (warn → stop); выход stop → clear и строка «зона stop» стопом не считаются."""
    assert ts.count_guard_stops(GUARD_LOG) == 1
    assert ts.count_guard_stops("") == 0


def test_run_from_files_reads_live_spin():
    run = ts.run_from_files("spin", 1, json.dumps([SPIN_FAILED]), guard_log=GUARD_LOG, nav2_skips_text="0\n")
    assert run is not None
    assert (run.scene, run.rep, run.status) == ("spin", 1, "FAILED")
    assert run.guard_stops == 1
    assert run.sim_s == pytest.approx(1.1)
    assert run.min_clearance_m == pytest.approx(0.077)
    # Дрейф — размах T_world_odom по позиции: гипотенуза dx и dy, как в первой таблице §10.1.
    assert run.drift_m == pytest.approx(0.056)
    assert run.drift_deg == pytest.approx(3.83)
    assert (run.frames, run.lethal_closer_frames, run.nav2_skips) == (4, 0, 0)


def test_run_without_outcome_is_not_a_run():
    """Нет исхода — прогона нет: молчание файла не превращается ни в успех, ни в провал."""
    assert ts.run_from_files("spin", 1, "") is None
    assert ts.run_from_files("spin", 1, "[]") is None
    assert ts.run_from_files("spin", 1, json.dumps([{"kind": "spin", "sim_s": 1.0}])) is None
    assert ts.run_from_files("spin", 1, "{не json") is None


def test_guard_log_absent_is_unknown_not_zero():
    run = ts.run_from_files("turn90", 1, _goal("SUCCEEDED", 52.6))
    assert run is not None and run.guard_stops is None
    assert "—" in ts.markdown(ts.summarize([run]))


def test_summarize_counts_only_succeeded_and_keeps_scene_order():
    runs = [
        ts.run_from_files("turn90", 2, _goal("SUCCEEDED", 53.6), guard_log=""),
        ts.run_from_files("turn90", 1, _goal("FAILED", 220.0), guard_log=GUARD_LOG),
        ts.run_from_files("spin", 1, json.dumps([SPIN_FAILED]), guard_log=GUARD_LOG),
        ts.run_from_files("turn_out", 1, _goal("TIMEOUT", 101.1), guard_log=GUARD_LOG * 2),
    ]
    rows = ts.summarize(runs)
    assert [row.scene for row in rows] == ["spin", "turn_out", "turn90"]
    turn90 = rows[-1]
    assert (turn90.succeeded, turn90.runs) == (1, 2)
    # Повторы — по номеру, не по порядку чтения каталога.
    assert turn90.statuses == ("FAILED", "SUCCEEDED")
    assert turn90.guard_stops == (1, 0)
    assert rows[1].guard_stops == (2,)


def test_markdown_table_and_missing_runs():
    runs = [
        ts.run_from_files("turn90", 1, _goal("FAILED", 220.0), guard_log=GUARD_LOG),
        ts.run_from_files("turn90", 2, _goal("SUCCEEDED", 53.6), guard_log=""),
    ]
    table = ts.markdown(ts.summarize(runs), missing=["door_turn_3"])
    assert "| `turn90` | **1/2** | FAILED, SUCCEEDED | 220.0, 53.6 | 1, 0 |" in table
    assert "Нет исхода (сбой стенда, в счёт не входит): `door_turn_3`." in table


def test_load_runs_from_directory(tmp_path):
    good = tmp_path / "spin_1"
    good.mkdir()
    (good / "result.json").write_text(json.dumps([SPIN_FAILED]), encoding="utf-8")
    (good / "guard.log").write_text(GUARD_LOG, encoding="utf-8")
    (good / "nav2_skips.txt").write_text("12\n", encoding="utf-8")
    (tmp_path / "spin_2").mkdir()  # оркестр завёл каталог, исхода нет
    failed = tmp_path / "spin_3.failed"
    failed.mkdir()  # сбой стенда, прогон повторён
    (failed / "result.json").write_text(json.dumps([SPIN_FAILED]), encoding="utf-8")
    (tmp_path / "table.out").write_text("журнал", encoding="utf-8")

    runs, missing = ts.load_runs(tmp_path)

    assert [(run.scene, run.rep, run.nav2_skips) for run in runs] == [("spin", 1, 12)]
    assert missing == ["spin_2"]
    assert ts.main([str(tmp_path)]) == 0
    assert ts.main([str(tmp_path / "нет такого")]) == 2


def test_scenes_of_orchestrator_and_summary_match():
    """Сцены run_turn.sh и порядок строк сводки — один список: новая сцена не потеряется в таблице."""
    script = (TURNS / "run_turn.sh").read_text(encoding="utf-8")
    scenes = re.findall(r"^    (\w+)\)\s+world=", script, flags=re.MULTILINE)
    assert scenes == list(ts.SCENE_ORDER)


@pytest.mark.skipif(shutil.which("bash") is None, reason="нет bash")
@pytest.mark.parametrize("name", ["run_turn.sh", "run_table.sh"])
def test_shell_syntax(name):
    subprocess.run(["bash", "-n", name], check=True, cwd=TURNS)

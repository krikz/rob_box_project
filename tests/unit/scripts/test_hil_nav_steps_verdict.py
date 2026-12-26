"""Ступени 4–7 раздела 4.5 — вердикт лестницы навигации (scripts/hil/ladder/nav_steps_verdict.py).

Живой HIL не нужен. Основа — запись набора №8 (22.12.2026, стенд 06:10Z); отказы — правки тех же строк.
"""

from __future__ import annotations

import importlib.util
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
VERDICT = ROOT / "scripts" / "hil" / "ladder" / "nav_steps_verdict.py"
SET8 = Path(__file__).resolve().parent / "fixtures" / "hil_nav_steps_n8"
_spec = importlib.util.spec_from_file_location("hil_nav_steps_verdict", VERDICT)
verdict = importlib.util.module_from_spec(_spec)
sys.modules["hil_nav_steps_verdict"] = verdict
_spec.loader.exec_module(verdict)

SKIP = "[controller_server]: Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 14.2857 Hz.\n"


def recorded(name: str) -> str:
    return (SET8 / name).read_text(encoding="utf-8")


def run(**changed: str) -> dict:
    """Проверки набора №8; ``goal_2="…"`` — другой текст этого файла записи."""

    def read(name: str) -> str:
        return changed.get(name.partition(".")[0], recorded(name))

    checks = verdict.evaluate(
        verdict.parse_goal(read("goal_1.txt")),
        verdict.parse_goal(read("goal_2.txt")),
        verdict.parse_processes(read("processes_before.txt")),
        verdict.parse_processes(read("processes_after.txt")),
        read("nav2.log"),
        read("watchdog.log"),
    )
    return {check.number: check for check in checks}


def test_set8_record_passes_every_step() -> None:
    checks = run()
    assert list(checks) == ["2", "4", "5", "6", "7", "10"]
    assert {check.status for check in checks.values()} == {"PASS"}
    assert "взята за 20.5 с" in checks["4"].details and "взята за 14.7 с" in checks["5"].details
    assert checks["6"].details == "11 из 703 тактов, 1.6%"
    assert checks["7"].details == "22.8% за 55 с"


@pytest.mark.parametrize("status", ["ABORTED", "CANCELED", "REJECTED"])
def test_goal_not_taken_fails_its_own_step(status: str) -> None:
    broken = recorded("goal_1.txt").replace("status=SUCCEEDED", f"status={status}")
    checks = run(goal_1=broken)
    assert checks["4"].status == "FAIL" and status in checks["4"].details
    assert checks["5"].status == "PASS"


def test_probe_without_a_result_is_a_failure_not_a_crash() -> None:
    checks = run(goal_1="", goal_2="1797919813.6 ERROR sim=0.000 what=нет_/navigate_to_pose\n")
    assert checks["4"].details == "не взята: итога нет"
    assert checks["5"].details == "не взята: нет_/navigate_to_pose"
    assert checks["6"].status == "FAIL"


@pytest.mark.parametrize("now", ["absent", "1754999"])
def test_navigator_that_did_not_survive_the_goals_fails_step_5(now: str) -> None:
    after = recorded("processes_after.txt").replace("bt_navigator 1754331", f"bt_navigator {now}")
    checks = run(processes_after=after)
    assert checks["5"].status == "FAIL" and now in checks["5"].details


def test_skips_above_the_usual_are_reported_and_every_other_tick_fails() -> None:
    log = recorded("nav2.log")
    assert run(nav2=log + SKIP * 40)["6"].status == "INFO"
    assert run(nav2=log + SKIP * 400)["6"].status == "FAIL"


def test_restarted_controller_fails_and_a_heavier_one_is_only_reported() -> None:
    after = recorded("processes_after.txt")
    restarted = run(processes_after=after.replace("controller_server 1754364 2001", "controller_server 1760000 90"))
    assert restarted["7"].status == "FAIL" and "1760000" in restarted["7"].details
    gone = run(processes_after=after.replace("controller_server 1754364 2001", "controller_server absent"))
    assert gone["7"].status == "FAIL" and "absent" in gone["7"].details
    heavy = run(processes_after=after.replace(" 2001", " 3000"))
    assert heavy["7"].status == "INFO" and "решает владелец" in heavy["7"].details


def test_tf_trouble_and_orphans_are_quoted() -> None:
    nav2 = recorded("nav2.log") + "[controller_server]: Extrapolation Error looking up target frame\n"
    checks = run(nav2=nav2, watchdog="[followpath_watchdog]: #4458 сирота FollowPath 5c8d — гашу\n")
    assert checks["2"].status == "FAIL" and "Extrapolation Error" in checks["2"].details
    assert checks["10"].status == "FAIL" and "5c8d" in checks["10"].details


def test_cli_exit_code_and_summary(tmp_path: Path) -> None:
    record = shutil.copytree(SET8, tmp_path / "record")

    def cli() -> subprocess.CompletedProcess:
        command = [sys.executable, str(VERDICT), str(record)]
        return subprocess.run(command, capture_output=True, text=True, encoding="utf-8", check=False)

    good = cli()
    assert good.returncode == 0, good.stdout + good.stderr
    assert good.stdout.rstrip().endswith("Итог: FAIL — 0")
    (record / "goal_2.txt").write_text("", encoding="utf-8")
    bad = cli()
    assert bad.returncode == 1
    assert "[5] вторая цель подряд: FAIL — не взята: итога нет" in bad.stdout

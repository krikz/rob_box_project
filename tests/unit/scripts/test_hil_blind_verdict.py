"""Ступень 12 раздела 4.5 — вердикт сторожа «вслепую» (scripts/hil/blind/blind_verdict.py).

Живой HIL не нужен. Основа — записи набора №9 (22.12.2026, стенд 11:10Z): пробник и журнал proximity-guard;
отказы — правки тех же строк.
"""

from __future__ import annotations

import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
VERDICT = ROOT / "scripts" / "hil" / "blind" / "blind_verdict.py"
FIXTURES = Path(__file__).resolve().parent / "fixtures"
_spec = importlib.util.spec_from_file_location("hil_blind_verdict", VERDICT)
verdict = importlib.util.module_from_spec(_spec)
sys.modules["hil_blind_verdict"] = verdict
_spec.loader.exec_module(verdict)

PROBE = (FIXTURES / "hil_blind_n9_probe.log").read_text(encoding="utf-8").splitlines()
GUARD = (FIXTURES / "hil_blind_n9_guard.log").read_text(encoding="utf-8").splitlines()
#: Набор №9: строка «зона НЕ контролируется» и последний кадр до неё (время стены Main Pi).
T_BLIND_TEXT = "1797937868.478885996"
T_BLIND = float(T_BLIND_TEXT)
T_LAST_SCAN = 1797937867.933


def run(probe=PROBE, guard=GUARD):
    checks = verdict.evaluate(verdict.parse_probe(probe), guard)
    return {check.number: check for check in checks}


def kind(line: str) -> str:
    return line.split()[1]


def stamp(line: str) -> float:
    return float(line.split()[0])


def test_set9_record_passes_every_check():
    checks = run()
    assert [n for n, c in checks.items() if c.status != "PASS"] == []
    assert set(checks) == {"1", "2", "2a", "3", "4", "5", "6", "7", "8", "9"}
    assert "0.546 с" in checks["2"].details
    assert "0.558 с" in checks["4"].details
    assert "20.0 Гц" in checks["7"].details and "ненулевых 0" in checks["7"].details


def test_cli_exit_code_and_summary(tmp_path):
    result = subprocess.run(
        [sys.executable, str(VERDICT), "--probe", str(FIXTURES / "hil_blind_n9_probe.log"),
         "--guard", str(FIXTURES / "hil_blind_n9_guard.log")],
        capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.rstrip().endswith("Итог: FAIL — 0")

    guard = tmp_path / "guard.log"
    guard.write_text("", encoding="utf-8")
    failed = subprocess.run(
        [sys.executable, str(VERDICT), "--probe", str(FIXTURES / "hil_blind_n9_probe.log"), "--guard", str(guard)],
        capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert failed.returncode == 1
    assert "сторож слепоты не заметил" in failed.stdout


def test_late_guard_line_fails():
    late = [line.replace(f"[{T_BLIND_TEXT}]", "[1797937868.878885996]") for line in GUARD]
    assert late != GUARD
    checks = run(guard=late)
    assert checks["2"].status == "FAIL"
    assert "0.946 с" in checks["2"].details


def test_no_blind_line_fails_without_timings():
    checks = run(guard=[line for line in GUARD if "НЕ контролируется" not in line])
    assert checks["2"].status == "FAIL"
    assert "4" not in checks


def test_scan_kept_coming_means_false_blind():
    extra = [f"{T_LAST_SCAN + 0.1 * k:.3f} scan 75.{k:09d}" for k in range(1, 30)]
    checks = run(probe=PROBE + extra)
    assert checks["2a"].status == "FAIL"
    assert "стоп ложный" in checks["2a"].details


def test_not_moving_forward_before_blind_fails():
    still = []
    for line in PROBE:
        if kind(line) == "odom" and T_LAST_SCAN - 1.0 <= stamp(line) <= T_LAST_SCAN:
            parts = line.split()
            line = f"{parts[0]} odom +0.000 +0.000 {parts[4]}"
        still.append(line)
    assert run(probe=still)["3"].status == "FAIL"


def test_forward_command_while_blind_fails():
    leak = [f"{T_BLIND + 2.0:.3f} mux +0.100 +0.000"]
    checks = run(probe=PROBE + leak)
    assert checks["6"].status == "FAIL"
    assert "вперёд/разворот на выходе twist_mux 1" in checks["6"].details


def test_turn_command_while_blind_fails():
    assert run(probe=PROBE + [f"{T_BLIND + 2.0:.3f} mux +0.000 +0.300"])["6"].status == "FAIL"


def test_nonzero_emergency_fails():
    nonzero = [f"{T_BLIND + 1.0:.3f} emerg +0.050 +0.000"]
    checks = run(probe=PROBE + nonzero)
    assert checks["7"].status == "FAIL"
    assert "ненулевых 1" in checks["7"].details


def test_sparse_emergency_fails():
    sparse = [line for i, line in enumerate(PROBE) if kind(line) != "emerg" or i % 4 == 0]
    checks = run(probe=sparse)
    assert checks["7"].status == "FAIL"


def test_backward_not_moving_fails():
    frozen = []
    for line in PROBE:
        if kind(line) == "odom" and stamp(line) > T_BLIND:
            parts = line.split()
            line = f"{parts[0]} odom +0.000 +0.000 +0.628"
        frozen.append(line)
    checks = run(probe=frozen)
    assert checks["8"].status == "FAIL"
    assert "колёса назад не поехали" in checks["8"].details


def test_no_backward_command_fails():
    checks = run(probe=[line for line in PROBE if not (kind(line) == "mux" and line.split()[2].startswith("-"))])
    assert checks["8"].status == "FAIL"


def test_no_restore_line_fails():
    checks = run(guard=[line for line in GUARD if "под контролем" not in line])
    assert checks["9"].status == "FAIL"


def test_empty_probe_fails_first_check():
    checks = run(probe=[])
    assert checks["1"].status == "FAIL"
    assert len(checks) == 1


@pytest.mark.parametrize("line", ["", "битая строка", "1797937867.0 odom x y z"])
def test_broken_probe_lines_are_skipped(line):
    assert run(probe=PROBE + [line])["2"].status == "PASS"

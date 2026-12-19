"""Выкатка №79: WARN rtabmap «Rejecting localization … wrong loop closure» — предупреждение, не critical.

Строка — настоящая, из выкатки №79 (run 50351263623, Main Pi, 18.12.2026), с цветом, как её отдаёт `docker logs`.
Пара «отказ замыкания не critical» идёт вместе с парой «другая ошибка rtabmap остаётся critical».
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

SCRIPT_PATH = Path(__file__).resolve().parents[1] / "deployment_issue_dedup.py"
SPEC = importlib.util.spec_from_file_location("deployment_issue_dedup", SCRIPT_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC is not None and SPEC.loader is not None
SPEC.loader.exec_module(MODULE)

REJECTED_LOOP = (
    "[rtabmap-2] \x1b[33m[ WARN] (2026-12-18 17:36:49.297) Rtabmap.cpp:3541::process() Rejecting localization "
    "(5430 <-> -21) in this iteration because a wrong loop closure has been detected after graph optimization, "
    "resulting in a maximum graph error ratio of 13.327158 (edge -21->5430, type=8, abs error=0.133272 m, "
    'stddev=0.010000). The maximum error ratio parameter "RGBD/OptimizeMaxError" is 5.000000 of std deviation.\x1b[0m'
)
STATS = (
    "[rtabmap-2] \x1b[0m[INFO] [1797615409.297891530] [rtabmap.rtabmap]: rtabmap (5430): Rate=1.00s, Limit=0.000s, "
    "Conversion=0.1020s, RTAB-Map=0.0047s, Maps update=0.0004s pub=0.0002s delay=0.2475s (local map=5, WM=4)\x1b[0m"
)
DATABASE_ERROR = (
    "[rtabmap-2] \x1b[31m[ERROR] (2026-12-18 17:40:00.000) DBDriverSqlite3.cpp:512::connectDatabaseQuery() "
    "Failed to open database /root/.ros/rtabmap.db\x1b[0m"
)


def critical(log_text: str, scope: str = "main") -> str | None:
    return MODULE.extract_relevant_log_line(
        log_text, scope=scope, severity="critical", container="rtabmap"
    )


def warning(log_text: str, scope: str = "main") -> str | None:
    return MODULE.extract_relevant_log_line(
        log_text, scope=scope, severity="warning", container="rtabmap"
    )


def test_rejected_loop_closure_is_not_critical() -> None:
    assert critical(REJECTED_LOOP) is None
    assert critical("\n".join([REJECTED_LOOP, STATS, REJECTED_LOOP])) is None


def test_rejected_loop_closure_stays_visible_as_warning() -> None:
    assert warning("\n".join([STATS, REJECTED_LOOP])) == REJECTED_LOOP


def test_other_rtabmap_errors_stay_critical() -> None:
    assert critical(DATABASE_ERROR) == DATABASE_ERROR
    assert critical("\n".join([REJECTED_LOOP, STATS, DATABASE_ERROR])) == DATABASE_ERROR

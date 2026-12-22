"""#6926: стартовая гонка TF у icp_odometry не красит выкатку, TF посреди работы — красит.

Выкатка №10 (run 51055930153, 22.12.2026) покраснела на одной строке: эхо health_monitor в `perception`
«[ERROR] rtabmap.icp_odometry (0s ago): TF of received laser scan topic at time …s i». rtabmap и
robot-state-publisher пересоздавались в одну секунду, первый скан пришёл раньше дерева TF, один скан пропущен.
Строки ниже — из дампов той выкатки (perception, rtabmap); поздние — синтетические сдвиги тех же строк.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

DEDUP_PATH = Path(__file__).resolve().parents[1] / "deployment_issue_dedup.py"
DEDUP_SPEC = importlib.util.spec_from_file_location("deployment_issue_dedup_6926", DEDUP_PATH)
DEDUP = importlib.util.module_from_spec(DEDUP_SPEC)
assert DEDUP_SPEC is not None and DEDUP_SPEC.loader is not None
DEDUP_SPEC.loader.exec_module(DEDUP)

# Разделитель начала и хвоста дампа (check_container_logs.SEPARATOR).
DEDUP_SEPARATOR = "---[...SKIPPED MIDDLE LOGS...]---"

# perception: старт health_monitor и его первая сводка через 4 с.
HM_START = "[health_monitor-4] [INFO] [1797942128.947424254] [health_monitor]: 🏥 Health Monitor запущен"
HM_ECHO = (
    "[health_monitor-4]   [ERROR] rtabmap.icp_odometry (0s ago): "
    "TF of received laser scan topic at time 1797942132.978784s i"
)
# Та же сводка через 2 минуты: TF пропал посреди работы, метка скана свежая.
HM_ECHO_LATE = (
    "[health_monitor-4]   [ERROR] rtabmap.icp_odometry (1s ago): "
    "TF of received laser scan topic at time 1797942252.978784s i"
)

# rtabmap: первая строка узла и сама ошибка (ANSI как в docker logs).
ICP_FIRST = (
    "[icp_odometry-1] \x1b[33m[WARN] [1797942132.894664912] [rtabmap.icp_odometry]: IcpOdometry: Transferring "
    'value 0.05 of "Icp/VoxelSize" to ros parameter "scan_voxel_size" for convenience.\x1b[0m'
)
ICP_ABORT = (
    "[icp_odometry-1] \x1b[31m[ERROR] [1797942133.480405032] [rtabmap.icp_odometry]: TF of received laser scan "
    "topic at time 1797942132.978784s is not set, aborting odometry update.\x1b[0m"
)
ICP_ABORT_LATE = (
    "[icp_odometry-1] \x1b[31m[ERROR] [1797942253.480405032] [rtabmap.icp_odometry]: TF of received laser scan "
    "topic at time 1797942252.978784s is not set, aborting odometry update.\x1b[0m"
)


def classify(log_text: str, severity: str, container: str) -> str | None:
    return DEDUP.extract_relevant_log_line(log_text, scope="main", severity=severity, container=container)


def test_health_monitor_echo_at_startup_is_warning() -> None:
    logs = "\n".join([HM_START, HM_ECHO])

    assert classify(logs, "critical", "perception") is None
    assert classify(logs, "warning", "perception") == HM_ECHO


def test_own_icp_line_at_startup_is_warning() -> None:
    logs = "\n".join([ICP_FIRST, ICP_ABORT])

    assert classify(logs, "critical", "rtabmap") is None
    assert classify(logs, "warning", "rtabmap") == ICP_ABORT.strip()


def test_echo_two_minutes_after_start_stays_critical() -> None:
    logs = "\n".join([HM_START, HM_ECHO, DEDUP_SEPARATOR, HM_ECHO_LATE])

    assert classify(logs, "critical", "perception") == HM_ECHO_LATE


def test_own_line_mid_run_stays_critical_even_after_a_startup_one() -> None:
    logs = "\n".join([ICP_FIRST, ICP_ABORT, DEDUP_SEPARATOR, ICP_ABORT_LATE])

    assert classify(logs, "critical", "rtabmap") == ICP_ABORT_LATE.strip()


def test_single_line_does_not_open_its_own_window() -> None:
    # Обход RECOVERED в check_container_logs классифицирует строку саму по себе: своя метка окна не открывает.
    assert classify(ICP_ABORT, "critical", "rtabmap") == ICP_ABORT.strip()
    assert classify(HM_ECHO, "critical", "perception") == HM_ECHO


def test_dump_without_ros_stamps_stays_critical() -> None:
    logs = "\n".join(["🚀 Запуск: /scripts/start_perception.sh", HM_ECHO])

    assert classify(logs, "critical", "perception") == HM_ECHO


def test_other_icp_errors_are_not_touched() -> None:
    other = (
        "[icp_odometry-1] [ERROR] [1797942133.480405032] [rtabmap.icp_odometry]: "
        "Failed to compute odometry: not enough correspondences"
    )
    logs = "\n".join([ICP_FIRST, other])

    assert classify(logs, "critical", "rtabmap") == other

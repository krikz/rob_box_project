"""#6150: строка rmw_zenoh_cpp «SubscriberCallback triggered over …» — предупреждение, не critical.

Строки — настоящие, из выкатки №50 (run 50115600843, Main Pi, 17.12.2026). Пара «шум не critical» идёт вместе с парой
«другая ошибка того же слоя остаётся critical».
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

SCRIPT_PATH = Path(__file__).resolve().parents[1] / "deployment_issue_dedup.py"
SPEC = importlib.util.spec_from_file_location("deployment_issue_dedup", SCRIPT_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC is not None and SPEC.loader is not None
SPEC.loader.exec_module(MODULE)

RTABMAP_LINE = (
    "[ERROR] [1797528969.781333573] [rmw_zenoh_cpp]: SubscriberCallback triggered over "
    "0/tf/tf2_msgs::msg::dds_::TFMessage_/TypeHashNotSupported."
)
GUARD_LINES = [
    "[INFO] [1797529017.667659793] [proximity_guard]: лидар lslidar_n10 в base_footprint: x=-0.171 y=-0.000 yaw=0.0°",
    "[ERROR] [1797529017.678807087] [rmw_zenoh_cpp]: SubscriberCallback triggered over "
    "0/tf/tf2_msgs::msg::dds_::TFMessage_/TypeHashNotSupported.",
    "[INFO] [1797529017.713041486] [proximity_guard]: слушатель TF снят (подписок: 2): поза лидара получена",
]


def critical(log_text: str, scope: str = "main") -> str | None:
    return MODULE.extract_relevant_log_line(log_text, scope=scope, severity="critical")


def warning(log_text: str, scope: str = "main") -> str | None:
    return MODULE.extract_relevant_log_line(log_text, scope=scope, severity="warning")


def test_subscriber_callback_line_is_not_critical() -> None:
    assert critical(RTABMAP_LINE) is None
    assert critical("\n".join(GUARD_LINES)) is None


def test_subscriber_callback_line_stays_visible_as_warning() -> None:
    assert warning(RTABMAP_LINE) == RTABMAP_LINE
    assert warning("\n".join(GUARD_LINES)) == GUARD_LINES[1]


def test_other_rmw_zenoh_errors_stay_critical() -> None:
    other = "[ERROR] [1797529017.700000000] [rmw_zenoh_cpp]: Unable to create publisher for /cmd_vel."
    assert critical(other) == other
    assert critical("\n".join([RTABMAP_LINE, other])) == other

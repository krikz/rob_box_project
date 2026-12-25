"""Regression test for issue #775.

Issue: deployment_issue_dedup.extract_relevant_log_line() must exclude
[telegram_node] errors when scanning the perception container logs.

Reasoning: telegram_node lives in the `telegram-bot` container on Sound Pi
(docker/sound/docker-compose.yaml; до ADR-0159 PR-7 — Vision Pi). The `perception` container's
health_monitor subscribes to /rosout (shared ROS_DOMAIN_ID=0 bus) and
prints ERROR lines from any node. When telegram_node crashes and restarts
(e.g. due to a duplicate TELEGRAM_BOT_TOKEN held by multiple gateways),
its ERROR lines leak into the perception container's docker logs.

The deployment workflow then files a critical issue against perception,
even though the actual root cause is in the vision container. Adding
`telegram_node` to the main-scope critical exclusion list stops this
false-positive.

Upstream root cause is fixed by PR #1145 (watchdog detects duplicate
telegram token holders + reconnect loops).
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

SCRIPT_PATH = (
    Path(__file__).resolve().parents[1] / "deployment_issue_dedup.py"
)
SPEC = importlib.util.spec_from_file_location(
    "deployment_issue_dedup", SCRIPT_PATH
)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC is not None and SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


def test_extract_relevant_log_line_ignores_telegram_node_in_main_scope() -> None:
    """telegram_node errors must be ignored when scanning main container logs.

    telegram_node lives in the vision container; its ERROR lines leak into
    main container logs via the shared /rosout bus (health_monitor prints them).
    """

    log_text = (
        "[health_monitor-1]   [ERROR] telegram_node (8s ago): "
        "Telegram bot crashed (attempt 12): Timed out. Restarting in"
    )

    line = MODULE.extract_relevant_log_line(
        log_text, scope="main", severity="critical"
    )

    assert line is None


def test_extract_relevant_log_line_still_catches_telegram_node_in_sound_scope() -> (
    None
):
    """Negative test: same line in sound scope MUST still be reported.

    The sound container IS the real owner of telegram_node (ADR-0159 PR-7). We must
    only silence it for the main scope.
    """

    log_text = (
        "[telegram-bot] [ERROR] telegram_node: "
        "Telegram bot crashed (attempt 12): Timed out. Restarting in"
    )

    line = MODULE.extract_relevant_log_line(
        log_text, scope="sound", severity="critical"
    )

    assert line == log_text


def test_broken_connection_to_telegram_is_a_warning_not_a_critical() -> None:
    """Issue #7185, deploy run 51776632187: one broken connection a second after
    the start turned the deployment red, although the bot had reconnected on its
    own. The node decides the level by the exception type and writes a WARN; the
    word "failure" inside the text of the error must not turn it back into a
    critical. The line stays in the report as a warning.
    """

    log_text = (
        "[WARN] [1798197562.581925751] [telegram_node]: Telegram is unreachable "
        "(NetworkError: httpx.ConnectError: [Errno -3] Temporary failure in name "
        "resolution): bot start 1 failed, retry in 5s"
    )

    assert MODULE.extract_relevant_log_line(log_text, scope="sound", severity="critical") is None
    assert MODULE.extract_relevant_log_line(log_text, scope="sound", severity="warning") == log_text


def test_bot_crash_written_as_an_error_is_critical_whatever_the_text() -> None:
    """The level decides, not the words "Timed out": the node writes an ERROR
    only when the bot will not get well on its own.
    """

    log_text = "[ERROR] [1787077612.581925751] [telegram_node]: Bot crashed (1): Timed out. Retry in 5s"

    assert MODULE.extract_relevant_log_line(log_text, scope="sound", severity="critical") == log_text


def test_extract_relevant_log_line_still_catches_telegram_real_conflict_in_sound_scope() -> (
    None
):
    """A second holder of the bot token (``Conflict: terminated by other
    getUpdates request``) takes the incoming messages away from the robot: it
    MUST be reported in the sound scope.
    """

    log_text = (
        "[ERROR] [1787077612.581925751] [telegram_node]: "
        "Bot crashed (3): Conflict: terminated by other getUpdates "
        "request; make sure that only one bot instance is running. "
        "Retry in 15s"
    )

    line = MODULE.extract_relevant_log_line(
        log_text, scope="sound", severity="critical"
    )

    assert line == log_text


def test_extract_relevant_log_line_still_catches_telegram_unrelated_error_in_sound_scope() -> (
    None
):
    """An unrelated telegram_node ERROR MUST still be reported in the sound
    scope (e.g. a YAML parse failure on TELEGRAM_ALLOWED_USERS).
    """

    log_text = (
        "[ERROR] [1787077612.581925751] [telegram_node]: "
        "Invalid TELEGRAM_ALLOWED_USERS value: '495039871,6059238600,"
        "-5269346516' — must be a comma-separated list of integers"
    )

    line = MODULE.extract_relevant_log_line(
        log_text, scope="sound", severity="critical"
    )

    assert line == log_text

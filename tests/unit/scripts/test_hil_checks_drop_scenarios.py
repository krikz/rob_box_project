"""Сценарии ``client_kill`` и ``host_cancel`` стенда HIL дают вердикт по существу (#5483).

Стенд 11.12.2026: оба сценария из ``scripts/hil/checks/run_checks.sh`` не могли сработать. ``host_cancel`` звал
``ros2 action cancel``, которого в Humble нет; ``client_kill`` искал ``CLIENT_PID`` в журнале слушателя, а печатала
его проба, запущенная через ``docker exec -d`` без вывода; пауза ``$((ORPHAN_GRACE_S + 8))`` падала на умолчании
``2.0``; слушатель стартовал раньше, чем убирались маркеры прошлого запуска.
"""

import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts/hil/checks/run_checks.sh"
BASH = shutil.which("bash")


def _function(name: str) -> str:
    """Тело функции ``name`` из run_checks.sh, как оно стоит в файле."""
    source = SCRIPT.read_text(encoding="utf-8")
    match = re.search(r"^" + re.escape(name) + r"\(\) \{.*?^\}$", source, flags=re.MULTILINE | re.DOTALL)
    assert match, f"нет функции {name} в run_checks.sh"
    return match.group(0)


def _code(body: str) -> str:
    """Строки без комментариев: слова из пояснений не должны решать тест."""
    return "\n".join(line for line in body.splitlines() if not line.lstrip().startswith("#"))


def test_host_cancel_uses_the_action_cancel_service_not_a_missing_cli_command():
    body = _code(_function("sc_host_cancel"))
    assert "ros2 action cancel" not in body
    assert "ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal" in body
    # CLI на SIGTERM висит на закрытии сессии zenoh: таймаут только KILL.
    assert "timeout -s KILL" in body


def test_host_cancel_mark_is_laid_before_the_cancel_call():
    """Вердикт ищет конец родительской цели после маркера; вызов CLI идёт секунды, отмена приходит раньше его конца."""
    body = _code(_function("sc_host_cancel"))
    assert body.index("touch /tmp/hil_probe.host_cancel") < body.index("ros2 service call")


def test_client_kill_reads_the_pid_from_the_log_of_the_client_probe():
    body = _code(_function("sc_client_kill"))
    assert "docker exec -d" not in body
    assert 'probe "$d/leave.log" leave' in body
    assert 'wait_file "$d/leave.log" "CLIENT_PID"' in body
    assert 'wait_file "$d/watch.log" "CLIENT_PID"' not in body
    # Маркер kill — до самого kill, добивание KILL — после окна замера.
    assert body.index("/tmp/hil_probe.killed") < body.index("kill -TERM $pid") < body.index("grace_sleep")
    assert body.index("grace_sleep") < body.index("kill -KILL $pid")


@pytest.mark.parametrize("scenario", ["sc_client_kill", "sc_host_cancel"])
def test_marks_of_the_previous_run_are_dropped_before_the_listener_starts(scenario):
    body = _code(_function(scenario))
    assert body.index("drop_marks") < body.index('probe "$d/watch.log" watch')
    assert "rm -f /tmp/hil_probe.killed /tmp/hil_probe.host_cancel" in _function("drop_marks")


def test_no_integer_arithmetic_on_the_fractional_grace():
    source = _code(SCRIPT.read_text(encoding="utf-8"))
    assert "$((ORPHAN_GRACE_S" not in source
    assert ': "${ORPHAN_GRACE_S:=2.0}"' in source


@pytest.mark.skipif(BASH is None, reason="нет bash")
@pytest.mark.parametrize("grace", ["2.0", "2", "0.5"])
def test_grace_sleep_takes_the_default_fractional_grace(grace):
    """Та же функция, что в скрипте, под теми же ``set``: дробная пауза не роняет сценарий."""
    program = (
        "set -euo pipefail\n"
        'sleep() { echo "sleep $1"; }\n'
        f"ORPHAN_GRACE_S={grace}\n" + _function("grace_sleep") + "\ngrace_sleep 8\necho done\n"
    )
    result = subprocess.run([BASH, "-c", program], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    assert result.stdout.split("\n")[:3] == [f"sleep {grace}", "sleep 8", "done"]

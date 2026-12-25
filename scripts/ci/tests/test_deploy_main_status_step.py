"""Шаги «Check Container Status» целиком: плата здорова, только если работают все её обязательные контейнеры.

Main Pi: раньше после гейта nav2 шаг безусловно писал `main_healthy=true`. Перезапускающийся по кругу perception
при живом nav2 давал «✅ DEPLOYMENT SUCCESSFUL», если в журналах не находилось critical. Обратная сторона —
приёмка #5118: `false` из-за nav2, который ещё стартовал, после гейта оставаться не должен.

Все три платы: пустой `docker compose ps` — не «все контейнеры работают» (до 23.12.2026 список обязательных
контейнеров был только у Sound Pi), а молчащий ssh — ещё и не «все упали». В run 51742133981 (25.12.2026) связь с
роботом пропала на 80 с посреди проверок, и карточка #7176 назвала пропавшими 13 живых контейнеров Main Pi.

Исполняется настоящее тело шага с настоящими check_container_status.sh, wait_nav2_active.sh и board_ssh.sh.
Подменены sshpass (за плату отвечают файлы) и sleep (не ждёт).
"""

import json
import os
import re
import shutil
import subprocess
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"

pytestmark = pytest.mark.skipif(not (shutil.which("bash") and shutil.which("jq")), reason="нужны bash и jq")

SILENT = None  # вместо снимка: плата не ответила по ssh

# N-й вызов получает N-й снимок, дальше повторяется последний.
SSHPASS = r"""#!/usr/bin/env bash
answer() {
    local n=1
    [ -f "board/$1.calls" ] && n=$(($(cat "board/$1.calls") + 1))
    echo "$n" > "board/$1.calls"
    while [ ! -f "board/$1.$n" ]; do n=$((n - 1)); done
    [ "$(cat "board/$1.$n")" = "silent" ] && exit 255
    cat "board/$1.$n"
}
case "$*" in
    *"docker restart nav2"*) ;;
    *"ps -aq zenoh-router"*) echo healthy ;;
    *"ps -aq nav2"*) answer nav2 ;;
    *) answer all ;;
esac
"""


def _container(name, *, status="running", health="healthy", probe=0, restarts=0, age_s=600):
    """Ответ docker inspect. start_period — 90 с, как у nav2; probe — код последней пробы healthcheck."""
    started = (datetime.now(timezone.utc) - timedelta(seconds=age_s)).strftime("%Y-%m-%dT%H:%M:%SZ")
    return {
        "Name": f"/{name}",
        "RestartCount": restarts,
        "State": {
            "Status": status,
            "Restarting": status == "restarting",
            "ExitCode": 0,
            "StartedAt": started,
            "Health": {"Status": health, "Log": [{"ExitCode": probe, "Start": started}]},
        },
        "Config": {"Healthcheck": {"StartPeriod": 90 * 10**9}},
    }


def _step_body(pi):
    jobs = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"].values()
    (body,) = [s["run"] for job in jobs for s in job.get("steps", []) if s.get("id") == f"{pi}_status"]
    return body


def _required(pi):
    return re.search(r'EXPECTED_CONTAINERS="([^"]*)"', _step_body(pi)).group(1).split()


def _live_board(pi):
    """Снимок платы, на которой работают все обязательные контейнеры."""
    return [_container(name) for name in _required(pi)]


def _main_board(*changed, without=()):
    """Снимок Main Pi: обязательные контейнеры живы, кроме переданных в changed и without."""
    containers = {name: _container(name) for name in _required("main") if name not in without}
    containers.update({container["Name"].lstrip("/"): container for container in changed})
    return list(containers.values())


def _run_step(tmp_path, *, board, nav2=(), pi="main", restart_on_fail=False):
    """Выполнить шаг: (код, outputs, журнал).

    board — снимки всех контейнеров платы для check_container_status.sh, nav2 — снимки nav2 для гейта. Снимок —
    список контейнеров, SILENT — ssh до платы не прошёл.
    """
    answers = tmp_path / "board"
    answers.mkdir()
    for kind, snapshots in (("all", board), ("nav2", nav2)):
        for number, containers in enumerate(snapshots, start=1):
            lines = ["silent"] if containers is SILENT else [json.dumps(one) + "\n" for one in containers]
            (answers / f"{kind}.{number}").write_text("".join(lines), encoding="utf-8")

    scripts = tmp_path / "scripts" / "ci"
    scripts.mkdir(parents=True)
    for name in ("board_ssh.sh", "check_container_status.sh", "wait_nav2_active.sh"):
        shutil.copy(ROOT / "scripts" / "ci" / name, scripts / name)

    stubs = tmp_path / "bin"
    stubs.mkdir()
    for name, body in (("sshpass", SSHPASS), ("sleep", "#!/usr/bin/env bash\n")):
        (stubs / name).write_text(body, encoding="utf-8")
        (stubs / name).chmod(0o755)

    values = {
        f"env.{pi}_pi_ip": "10.1.1.10",
        "inputs.nav2_restart_on_fail == true && '1' || '0'": "1" if restart_on_fail else "0",
    }
    body = re.sub(r"\$\{\{(.*?)\}\}", lambda match: values[match.group(1).strip()], _step_body(pi))
    (tmp_path / "step.sh").write_text(body.replace("/tmp/", f"{tmp_path}/"), encoding="utf-8")

    output = tmp_path / "github_output"
    env = {
        **os.environ,
        "PATH": f"{stubs}{os.pathsep}{os.environ['PATH']}",
        "GITHUB_OUTPUT": str(output),
        "SSH_OPTS": "-o BatchMode=yes",
        "MAX_PENDING_WAIT_S": "1",  # sleep не ждёт: один перемер вместо 36
        "BOARD_SILENT_WAIT_S": "3",  # попытка без пауз считается за секунду: четыре вопроса вместо 181
    }
    proc = subprocess.run(
        ["bash", "-e", "step.sh"], cwd=tmp_path, env=env, capture_output=True, encoding="utf-8", timeout=60
    )
    # Ключ, записанный дважды, GitHub читает по последней строке — dict делает то же.
    outputs = dict(line.split("=", 1) for line in output.read_text(encoding="utf-8").splitlines())
    return proc.returncode, outputs, proc.stdout + proc.stderr


def test_everyone_alive(tmp_path):
    rc, outputs, log = _run_step(tmp_path, board=[_main_board()], nav2=[[_container("nav2")]])
    assert (rc, outputs) == (0, {"main_healthy": "true", "failed_count": "0"}), log


def test_live_nav2_does_not_excuse_a_restarting_neighbour(tmp_path):
    board = _main_board(_container("perception", status="restarting"))
    rc, outputs, log = _run_step(tmp_path, board=[board], nav2=[[_container("nav2")]])
    # Шаг остаётся зелёным, как у Vision и Sound: дальше собираются журналы, джобу валит «Deployment Summary».
    assert (rc, outputs) == (0, {"main_healthy": "false", "failed_count": "1"}), log
    assert "гейт nav2 пройден, но на Main Pi не в норме: perception" in log


@pytest.mark.parametrize(
    "found", [[], [_container("perception", status="created", health="none")]], ids=["пропал", "не запущен"]
)
def test_live_nav2_does_not_excuse_a_neighbour_that_never_started(tmp_path, found):
    board = _main_board(*found, without=["perception"])
    rc, outputs, log = _run_step(tmp_path, board=[board], nav2=[[_container("nav2")]])
    assert (rc, outputs) == (0, {"main_healthy": "false", "failed_count": "1"}), log
    assert "гейт nav2 пройден, но на Main Pi не в норме: perception" in log


def test_nav2_that_crashed_during_the_check_is_not_excused(tmp_path):
    # Docker при авторестарте не чистит Health.Log: код 0 может быть пробой прошлого запуска.
    crashed = _container("nav2", restarts=1)
    rc, outputs, log = _run_step(tmp_path, board=[_main_board(), _main_board(crashed)], nav2=[[crashed]])
    assert (rc, outputs) == (0, {"main_healthy": "false", "failed_count": "1"}), log


def test_dead_nav2_fails_the_step(tmp_path):
    dead = _container("nav2", health="unhealthy", probe=1)
    rc, outputs, log = _run_step(tmp_path, board=[_main_board(dead)], nav2=[[dead]])
    assert (rc, outputs) == (1, {"main_healthy": "false", "failed_count": "1"}), log
    assert "nav2 is not active: nav2 healthcheck ExitCode=1" in log
    # Карточку выкатки собирают из сводки: причина гейта дописана к ней, а не вместо неё.
    summary = (tmp_path / "main_status_summary.txt").read_text(encoding="utf-8")
    assert summary.index("=== nav2 ===") < summary.index("=== nav2 gate ===\nReason: nav2 healthcheck ExitCode=1")


def test_gate_lifts_the_flag_of_nav2_that_was_still_starting(tmp_path):
    # Приёмка #5118: статус не дождался конца start_period и записал false, гейт дождался.
    starting = _container("nav2", health="starting", probe=1, age_s=5)
    rc, outputs, log = _run_step(tmp_path, board=[_main_board(starting)], nav2=[[starting], [_container("nav2")]])
    assert "0 container(s) unhealthy on Main Pi" in log
    assert (rc, outputs) == (0, {"main_healthy": "true", "failed_count": "0"}), log


@pytest.mark.parametrize("neighbour, healthy", [("running", "true"), ("restarting", "false")])
def test_restart_by_the_gate_excuses_nav2_only(tmp_path, neighbour, healthy):
    dead = _container("nav2", health="unhealthy", probe=1)
    rc, outputs, log = _run_step(
        tmp_path,
        board=[_main_board(dead, _container("perception", status=neighbour))],
        nav2=[[dead], [dead], [_container("nav2")]],  # провал, подтверждение, замер после рестарта
        restart_on_fail=True,
    )
    assert (rc, outputs["main_healthy"]) == (0, healthy), log


# Шаг Main Pi валит гейт nav2, Vision и Sound — «Deployment Summary» по *_healthy.
EVERY_BOARD = pytest.mark.parametrize("pi, step_rc", [("vision", 0), ("sound", 0), ("main", 1)])


@EVERY_BOARD
def test_board_without_containers_is_not_healthy(tmp_path, pi, step_rc):
    rc, outputs, log = _run_step(tmp_path, pi=pi, board=[[]], nav2=[[]])
    assert (rc, outputs) == (step_rc, {f"{pi}_healthy": "false", "failed_count": str(len(_required(pi)))}), log
    assert "stack is down" in log
    assert "не ответила по ssh" not in log


@EVERY_BOARD
def test_silent_board_is_unknown_and_nobody_is_called_missing(tmp_path, pi, step_rc):
    rc, outputs, log = _run_step(tmp_path, pi=pi, board=[SILENT], nav2=[SILENT])
    assert (rc, outputs) == (step_rc, {f"{pi}_healthy": "unknown", "failed_count": "0"}), log
    assert f"{pi.capitalize()} Pi не ответила по ssh — состояние контейнеров неизвестно" in log
    assert "unhealthy on" not in log
    summary = (tmp_path / f"{pi}_status_summary.txt").read_text(encoding="utf-8")
    assert "Reason: плата не ответила по ssh" in summary
    assert not [name for name in _required(pi) if f"=== {name} ===" in summary], summary


@pytest.mark.parametrize("pi", ["vision", "sound", "main"])
def test_board_that_came_back_is_healthy(tmp_path, pi):
    board = [SILENT, _live_board(pi), SILENT, _live_board(pi)]
    rc, outputs, log = _run_step(tmp_path, pi=pi, board=board, nav2=[SILENT, [_container("nav2")]])
    assert (rc, outputs) == (0, {f"{pi}_healthy": "true", "failed_count": "0"}), log
    assert "плата не отвечает по ssh" in log


def test_live_nav2_does_not_answer_for_a_board_that_was_not_measured(tmp_path):
    rc, outputs, log = _run_step(tmp_path, board=[SILENT], nav2=[[_container("nav2")]])
    assert (rc, outputs) == (0, {"main_healthy": "unknown", "failed_count": "0"}), log
    assert "гейт nav2 пройден, но на Main Pi не в норме: замер статуса: плата не ответила" in log


def test_gate_without_an_answer_does_not_call_nav2_dead(tmp_path):
    rc, outputs, log = _run_step(tmp_path, board=[_main_board()], nav2=[SILENT])
    assert (rc, outputs) == (1, {"main_healthy": "unknown", "failed_count": "0"}), log
    assert "nav2 is not active" not in log
    summary = (tmp_path / "main_status_summary.txt").read_text(encoding="utf-8")
    assert "=== nav2 gate ===\nReason: плата не ответила по ssh" in summary

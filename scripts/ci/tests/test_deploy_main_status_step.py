"""Шаг «[Main Pi] Check Container Status» целиком: живой nav2 не оправдывает упавших соседей.

Раньше после гейта nav2 шаг безусловно писал `main_healthy=true`. Перезапускающийся по кругу perception при живом
nav2 давал «✅ DEPLOYMENT SUCCESSFUL», если в журналах не находилось critical. Обратная сторона — приёмка #5118:
`false` из-за nav2, который ещё стартовал, после гейта оставаться не должен.

Исполняется настоящее тело шага с настоящими check_container_status.sh и wait_nav2_active.sh. Подменены sshpass
(за плату отвечают файлы) и sleep (не ждёт).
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

# N-й вызов получает N-й снимок, дальше повторяется последний.
SSHPASS = r"""#!/usr/bin/env bash
answer() {
    local n=1
    [ -f "board/$1.calls" ] && n=$(($(cat "board/$1.calls") + 1))
    echo "$n" > "board/$1.calls"
    while [ ! -f "board/$1.$n" ]; do n=$((n - 1)); done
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


def _run_step(tmp_path, *, board, nav2, restart_on_fail=False):
    """Выполнить шаг: (код, outputs, журнал).

    board — снимки всех контейнеров платы для check_container_status.sh, nav2 — снимки nav2 для гейта.
    """
    answers = tmp_path / "board"
    answers.mkdir()
    for kind, snapshots in (("all", board), ("nav2", [[one] for one in nav2])):
        for number, containers in enumerate(snapshots, start=1):
            lines = [json.dumps(container) + "\n" for container in containers]
            (answers / f"{kind}.{number}").write_text("".join(lines), encoding="utf-8")

    scripts = tmp_path / "scripts" / "ci"
    scripts.mkdir(parents=True)
    for name in ("check_container_status.sh", "wait_nav2_active.sh"):
        shutil.copy(ROOT / "scripts" / "ci" / name, scripts / name)

    stubs = tmp_path / "bin"
    stubs.mkdir()
    for name, body in (("sshpass", SSHPASS), ("sleep", "#!/usr/bin/env bash\n")):
        (stubs / name).write_text(body, encoding="utf-8")
        (stubs / name).chmod(0o755)

    jobs = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"].values()
    (body,) = [s["run"] for job in jobs for s in job.get("steps", []) if s.get("id") == "main_status"]
    values = {
        "env.main_pi_ip": "10.1.1.10",
        "inputs.environment": "staging",
        "inputs.nav2_restart_on_fail == true && '1' || '0'": "1" if restart_on_fail else "0",
    }
    body = re.sub(r"\$\{\{(.*?)\}\}", lambda match: values[match.group(1).strip()], body)
    (tmp_path / "step.sh").write_text(body.replace("/tmp/", f"{tmp_path}/"), encoding="utf-8")

    output = tmp_path / "github_output"
    env = {
        **os.environ,
        "PATH": f"{stubs}{os.pathsep}{os.environ['PATH']}",
        "GITHUB_OUTPUT": str(output),
        "SSH_OPTS": "-o BatchMode=yes",
        "MAIN_FINDINGS_FILE": str(tmp_path / "findings.jsonl"),
        "MAX_PENDING_WAIT_S": "1",  # sleep не ждёт: один перемер вместо 36
    }
    proc = subprocess.run(
        ["bash", "-e", "step.sh"], cwd=tmp_path, env=env, capture_output=True, encoding="utf-8", timeout=60
    )
    # Ключ, записанный дважды, GitHub читает по последней строке — dict делает то же.
    outputs = dict(line.split("=", 1) for line in output.read_text(encoding="utf-8").splitlines())
    return proc.returncode, outputs, proc.stdout + proc.stderr


def test_everyone_alive(tmp_path):
    alive = [_container("nav2"), _container("perception")]
    rc, outputs, log = _run_step(tmp_path, board=[alive], nav2=[_container("nav2")])
    assert (rc, outputs) == (0, {"main_healthy": "true", "failed_count": "0"}), log


def test_live_nav2_does_not_excuse_a_restarting_neighbour(tmp_path):
    board = [_container("nav2"), _container("perception", status="restarting")]
    rc, outputs, log = _run_step(tmp_path, board=[board], nav2=[_container("nav2")])
    # Шаг остаётся зелёным, как у Vision и Sound: дальше собираются журналы, джобу валит «Deployment Summary».
    assert (rc, outputs) == (0, {"main_healthy": "false", "failed_count": "1"}), log
    assert "гейт nav2 пройден, но на Main Pi не в норме: perception" in log


def test_nav2_that_crashed_during_the_check_is_not_excused(tmp_path):
    # Docker при авторестарте не чистит Health.Log: код 0 может быть пробой прошлого запуска.
    crashed = _container("nav2", restarts=1)
    rc, outputs, log = _run_step(tmp_path, board=[[_container("nav2")], [crashed]], nav2=[crashed])
    assert (rc, outputs) == (0, {"main_healthy": "false", "failed_count": "1"}), log


def test_dead_nav2_fails_the_step(tmp_path):
    dead = _container("nav2", health="unhealthy", probe=1)
    rc, outputs, log = _run_step(tmp_path, board=[[dead]], nav2=[dead])
    assert (rc, outputs) == (1, {"main_healthy": "false", "failed_count": "1"}), log
    assert "nav2 is not active: nav2 healthcheck ExitCode=1" in log


def test_gate_lifts_the_flag_of_nav2_that_was_still_starting(tmp_path):
    # Приёмка #5118: статус не дождался конца start_period и записал false, гейт дождался.
    starting = _container("nav2", health="starting", probe=1, age_s=5)
    rc, outputs, log = _run_step(tmp_path, board=[[starting]], nav2=[starting, _container("nav2")])
    assert "0 container(s) unhealthy on Main Pi" in log
    assert (rc, outputs) == (0, {"main_healthy": "true", "failed_count": "0"}), log


@pytest.mark.parametrize("neighbour, healthy", [("running", "true"), ("restarting", "false")])
def test_restart_by_the_gate_excuses_nav2_only(tmp_path, neighbour, healthy):
    dead = _container("nav2", health="unhealthy", probe=1)
    rc, outputs, log = _run_step(
        tmp_path,
        board=[[dead, _container("perception", status=neighbour)]],
        nav2=[dead, dead, _container("nav2")],  # провал, подтверждение, замер после рестарта
        restart_on_fail=True,
    )
    assert (rc, outputs["main_healthy"]) == (0, healthy), log

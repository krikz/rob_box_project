"""Отставание чекаута сборочной машины видно в деплое (#5381).

10.12.2026 чекаут сборочной машины отставал от develop на 3330 коммитов: четыре влитые правки docker/build и
docker/monitoring не действовали от суток до 73 дней, и этого не было видно нигде.

docker/build/scripts/checkout_lag.sh (cron на машине) пишет файл состояния, scripts/ci/report_build_checkout_lag.sh
(шаг деплоя) читает его и показывает предупреждение. Оба идут через bash на настоящих репозиториях git во
временном каталоге. Без сети.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
LAG = ROOT / "docker" / "build" / "scripts" / "checkout_lag.sh"
REPORT = ROOT / "scripts" / "ci" / "report_build_checkout_lag.sh"
WORKFLOW = ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
pytestmark = pytest.mark.skipif(shutil.which("git") is None or shutil.which("bash") is None, reason="нужны git и bash")

GIT_ENV = {
    "GIT_AUTHOR_NAME": "test",
    "GIT_AUTHOR_EMAIL": "test@example.invalid",
    "GIT_COMMITTER_NAME": "test",
    "GIT_COMMITTER_EMAIL": "test@example.invalid",
    "GIT_CONFIG_GLOBAL": os.devnull,
    "GIT_CONFIG_SYSTEM": os.devnull,
}


def _git(cwd: Path, *arguments: str) -> str:
    done = subprocess.run(
        ["git", *arguments], cwd=cwd, env={**os.environ, **GIT_ENV}, capture_output=True, text=True, timeout=60
    )
    assert done.returncode == 0, f"git {' '.join(arguments)}: {done.stderr}"
    return done.stdout.strip()


def _commit(repo: Path, relative: str, text: str) -> None:
    path = repo / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    _git(repo, "add", relative)
    _git(repo, "commit", "-q", "-m", f"change {relative}")


@pytest.fixture()
def machine(tmp_path):
    """origin (голый), author (куда «вливают» правки) и checkout — чекаут сборочной машины."""
    origin = tmp_path / "origin.git"
    author = tmp_path / "author"
    checkout = tmp_path / "checkout"
    _git(tmp_path, "init", "-q", "--bare", "-b", "develop", str(origin))
    _git(tmp_path, "clone", "-q", str(origin), str(author))
    _git(author, "checkout", "-q", "-b", "develop")
    _commit(author, "docker/build/docker-compose.yaml", "services: {}\n")
    _commit(author, "docker/monitoring/config/loki.yaml", "retention: off\n")
    _commit(author, "src/node.py", "print('v1')\n")
    _git(author, "push", "-q", "origin", "develop")
    _git(tmp_path, "clone", "-q", "-b", "develop", str(origin), str(checkout))
    return {"origin": origin, "author": author, "checkout": checkout, "state": tmp_path / "lag.env"}


def _lag(machine, **env_extra):
    env = {
        **os.environ,
        **GIT_ENV,
        "ROBBOX_BUILD_CHECKOUT": str(machine["checkout"]),
        "ROBBOX_CHECKOUT_LAG_FILE": str(machine["state"]),
        **env_extra,
    }
    done = subprocess.run(["bash", str(LAG)], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60)
    state = {}
    if machine["state"].exists():
        state = dict(line.split("=", 1) for line in machine["state"].read_text(encoding="utf-8").splitlines())
    return done, state


def _report(state_file: Path, tmp_path: Path, **env_extra):
    summary = tmp_path / "summary.md"
    env = {**os.environ, "GITHUB_STEP_SUMMARY": str(summary), **env_extra}
    done = subprocess.run(
        ["bash", str(REPORT), str(state_file)], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
    )
    return done, (summary.read_text(encoding="utf-8") if summary.exists() else "")


# --- что пишет сборочная машина


def test_fresh_checkout_is_not_behind(machine):
    done, state = _lag(machine)

    assert done.returncode == 0, done.stderr
    assert (state["behind_total"], state["behind_build"], state["behind_monitoring"]) == ("0", "0", "0")
    assert state["fetch"] == "ok" and state["branch"] == "develop" and state["checkout_branch"] == "develop"
    assert state["head"] == state["upstream"] and state["changed_by_hand"] == "0"
    assert state["checked_epoch"].isdigit() and state["checked_at"].endswith("Z")


def test_merged_changes_are_counted_per_directory(machine):
    """Три влитых коммита: один меняет docker/build, один — docker/monitoring, один — код робота."""
    _commit(machine["author"], "docker/build/docker-compose.yaml", "services: {registry: {}}\n")
    _commit(machine["author"], "docker/monitoring/config/loki.yaml", "retention: on\n")
    _commit(machine["author"], "src/node.py", "print('v2')\n")
    _git(machine["author"], "push", "-q", "origin", "develop")

    done, state = _lag(machine)

    assert done.returncode == 0, done.stderr
    assert (state["behind_total"], state["behind_build"], state["behind_monitoring"]) == ("3", "1", "1")
    assert state["head"] != state["upstream"]
    assert _git(machine["checkout"], "rev-parse", "--short=9", "HEAD") == state["head"], "скрипт чекаут не обновляет"


def test_documentation_only_commits_are_not_counted(machine):
    """13.12.2026 деплой предупреждал: docker/monitoring отстал на три коммита. Все три правили README."""
    author = machine["author"]
    _commit(author, "docker/monitoring/README.md", "# мониторинг\n")
    _commit(author, "docker/monitoring/config/grafana/provisioning/dashboards/README.md", "панели\n")
    _commit(author, "docker/build/README.md", "# сборка\n")
    _git(author, "push", "-q", "origin", "develop")

    done, state = _lag(machine)

    assert done.returncode == 0, done.stderr
    assert (state["behind_total"], state["behind_build"], state["behind_monitoring"]) == ("3", "0", "0")

    # Коммит, который вместе с документом меняет настройку, в счёт идёт: его правка на машине не действует.
    (author / "docker" / "monitoring" / "README.md").write_text("# мониторинг, новая панель\n", encoding="utf-8")
    (author / "docker" / "monitoring" / "config" / "loki.yaml").write_text("retention: on\n", encoding="utf-8")
    _git(author, "add", "docker/monitoring")
    _git(author, "commit", "-q", "-m", "panel and its description")
    _git(author, "push", "-q", "origin", "develop")

    done, state = _lag(machine)

    assert (state["behind_total"], state["behind_build"], state["behind_monitoring"]) == ("4", "0", "1")


def test_after_the_pull_the_lag_is_gone(machine):
    _commit(machine["author"], "docker/build/docker-compose.yaml", "services: {registry: {}}\n")
    _git(machine["author"], "push", "-q", "origin", "develop")
    assert _lag(machine)[1]["behind_build"] == "1"

    _git(machine["checkout"], "merge", "-q", "--ff-only", "origin/develop")

    assert _lag(machine)[1]["behind_build"] == "0"


def test_file_changed_by_hand_is_counted(machine):
    """10.12.2026 в чекауте лежали 8 файлов, скопированных руками вместо git pull."""
    (machine["checkout"] / "docker" / "build" / "docker-compose.yaml").write_text("edited: true\n", encoding="utf-8")
    (machine["checkout"] / "src" / "node.py").write_text("print('local')\n", encoding="utf-8")

    assert _lag(machine)[1]["changed_by_hand"] == "1", "считаются только docker/build и docker/monitoring"


def test_unreachable_origin_is_reported_and_the_last_known_state_is_used(machine):
    _commit(machine["author"], "docker/monitoring/config/loki.yaml", "retention: on\n")
    _git(machine["author"], "push", "-q", "origin", "develop")
    _lag(machine)
    _git(machine["checkout"], "remote", "set-url", "origin", str(machine["origin"]) + ".missing")

    done, state = _lag(machine)

    assert done.returncode == 0, done.stderr
    assert state["fetch"] == "failed" and state["behind_monitoring"] == "1"


def test_directory_that_is_not_a_checkout_is_an_error(tmp_path):
    done = subprocess.run(
        ["bash", str(LAG)],
        env={
            **os.environ,
            "ROBBOX_BUILD_CHECKOUT": str(tmp_path),
            "ROBBOX_CHECKOUT_LAG_FILE": str(tmp_path / "lag.env"),
        },
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )
    assert done.returncode == 2 and "не чекаут git" in done.stderr
    assert not (tmp_path / "lag.env").exists()


# --- что показывает деплой

STATE = {
    "checked_at": "2026-12-10T12:30:00Z",
    "checked_epoch": "1796906000",
    "fetch": "ok",
    "branch": "develop",
    "checkout_branch": "develop",
    "head": "809496b8d",
    "upstream": "9fb114db1",
    "behind_total": "3330",
    "behind_build": "12",
    "behind_monitoring": "7",
    "changed_by_hand": "0",
}
NOW = {"ROBBOX_NOW_EPOCH": "1796906600"}


def _state_file(tmp_path: Path, **overrides: str) -> Path:
    path = tmp_path / "lag.env"
    path.write_text("".join(f"{key}={value}\n" for key, value in {**STATE, **overrides}.items()), encoding="utf-8")
    return path


def test_deploy_warns_when_the_machine_is_behind(tmp_path):
    done, summary = _report(_state_file(tmp_path), tmp_path, **NOW)

    assert done.returncode == 0, done.stderr
    assert (
        "::warning title=Build machine checkout (#5381)::Чекаут сборочной машины отстал (809496b8d → 9fb114db1)"
        in done.stdout
    )
    assert "Коммитов позади: docker/build — 12, docker/monitoring — 7." in done.stdout
    assert "Коммитов позади: docker/build — 12, docker/monitoring — 7" in summary


def test_deploy_is_quiet_when_only_robot_code_is_behind(tmp_path):
    """Коммиты, которые не трогают docker/build и docker/monitoring, сборочной машине не нужны."""
    done, summary = _report(_state_file(tmp_path, behind_build="0", behind_monitoring="0"), tmp_path, **NOW)

    assert done.returncode == 0, done.stderr
    assert "::warning" not in done.stdout and summary == ""
    assert "✅ Чекаут сборочной машины не отстаёт" in done.stdout and "всего позади 3330" in done.stdout


def test_missing_state_file_says_the_watch_is_not_installed(tmp_path):
    done, summary = _report(tmp_path / "missing.env", tmp_path, **NOW)

    assert done.returncode == 0, done.stderr
    assert "::notice title=Build machine checkout (#5381)::" in done.stdout and "не установлен" in done.stdout
    assert summary == ""


def test_silent_watch_is_a_warning(tmp_path):
    """Файл есть, но cron не писал три часа: «не отстаёт» по такому файлу — неправда."""
    later = {"ROBBOX_NOW_EPOCH": str(1796906000 + 3 * 3600 + 120)}
    done, summary = _report(_state_file(tmp_path, behind_build="0", behind_monitoring="0"), tmp_path, **later)

    assert done.returncode == 0, done.stderr
    assert "молчит 3 ч 2 мин" in done.stdout and "молчит с 2026-12-10T12:30:00Z" in summary


def test_files_changed_by_hand_are_a_warning(tmp_path):
    done, summary = _report(
        _state_file(tmp_path, behind_build="0", behind_monitoring="0", changed_by_hand="8"), tmp_path, **NOW
    )

    assert done.returncode == 0, done.stderr
    assert "руками изменено файлов в docker/build и docker/monitoring: 8" in done.stdout and "8 файлов" in summary


def test_unreachable_origin_is_a_notice(tmp_path):
    done, _ = _report(_state_file(tmp_path, fetch="failed", behind_build="0", behind_monitoring="0"), tmp_path, **NOW)

    assert done.returncode == 0, done.stderr
    assert "::notice title=Build machine checkout (#5381)::Сборочная машина не смогла спросить origin" in done.stdout


@pytest.mark.parametrize(
    "content",
    [
        "behind_build=$(touch PWNED)\nbehind_monitoring=0\nchecked_epoch=1796906000\n",
        "checked_epoch=1796906000; touch PWNED\nbehind_build=0\nbehind_monitoring=0\n",
        "мусор\n",
        "",
    ],
)
def test_state_file_is_read_as_data_and_never_executed(tmp_path, content):
    """Файл лежит в /tmp сборочной машины: его содержимое не должно исполняться в задании деплоя."""
    path = tmp_path / "lag.env"
    path.write_text(content, encoding="utf-8")

    done = subprocess.run(
        ["bash", str(REPORT), str(path)],
        env={**os.environ, **NOW},
        cwd=tmp_path,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )

    assert done.returncode == 0, done.stderr
    assert not (tmp_path / "PWNED").exists()
    assert "не читается как состояние чекаута" in done.stdout


# --- шаг деплоя


def test_deploy_reports_the_lag_before_it_touches_the_boards():
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    steps = data["jobs"]["deploy-and-verify"]["steps"]
    names = [step.get("name", "") for step in steps]
    index = names.index("[Build machine] Checkout lag (#5381)")
    step = steps[index]
    assert "if" not in step, "шаг идёт и в dry_run: проверить признак можно без деплоя на робота"
    assert "scripts/ci/report_build_checkout_lag.sh" in step["run"]
    assert names.index("Checkout repository") < index < names.index("Verify SSH Tools and Connectivity")

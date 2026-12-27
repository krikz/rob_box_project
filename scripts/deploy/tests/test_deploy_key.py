"""Ключ, которым выкатка входит на платы: scripts/deploy/deploy_key.sh и шаги «L: Deploy and Verify» (#5400).

Закрытая часть ключа приходит из секрета репозитория, а журналы прогонов открыты всем. Поэтому проверяется не
только отказ на негодном ключе, но и то, что сам ключ не печатается и не остаётся на сборочной машине.

Шаги выкатки исполняются как написаны в workflow. Чекаут подменён каталогом, в списке которого стоит свежий ключ:
закрытой части настоящего здесь нет.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "deploy" / "deploy_key.sh"
WORKFLOW = REPO / ".github" / "workflows" / "L-Deploy and Verify.yml"
SECRET = "ROBBOX_DEPLOY_SSH_KEY"

# В CI ssh-keygen обязан быть: пропуск там означал бы, что ключ выкатки никто не проверил.
IN_CI = "GITHUB_ACTIONS" in os.environ
pytestmark = pytest.mark.skipif(
    os.name != "posix" or (shutil.which("ssh-keygen") is None and not IN_CI), reason="нужны POSIX и ssh-keygen"
)


def new_key(directory: Path, name: str, password: str = "") -> tuple[str, str]:
    """Свежая пара ``directory/name``: закрытая часть и строка открытой с подписью ``name``."""
    directory.mkdir(exist_ok=True)
    subprocess.run(
        ["ssh-keygen", "-q", "-t", "ed25519", "-N", password, "-C", name, "-f", str(directory / name)],
        stdin=subprocess.DEVNULL,
        timeout=30,
        check=True,
    )
    return (directory / name).read_text(encoding="utf-8"), (directory / f"{name}.pub").read_text(encoding="utf-8")


def fingerprint(public: str) -> str:
    listed = subprocess.run(["ssh-keygen", "-l", "-f", "-"], input=public, capture_output=True, text=True, timeout=30)
    return listed.stdout.split()[1]


# -- скрипт --------------------------------------------------------------------------------------------------------


class Runner:
    """Сборочная машина одним каталогом: файл ключа, список из чекаута и секрет в окружении."""

    def __init__(self, tmp_path: Path):
        self.keys = tmp_path / "keys"
        self.file = tmp_path / "robbox_deploy_key"
        self.list = tmp_path / "authorized_keys"

    def key(self, name: str = "deploy-runner", password: str = "") -> tuple[str, str]:
        return new_key(self.keys, name, password)

    def write_key(self, secret: str | None, *args: str) -> subprocess.CompletedProcess:
        env = {name: value for name, value in os.environ.items() if name != SECRET}
        if secret is not None:
            env[SECRET] = secret
        return subprocess.run(
            ["bash", str(SCRIPT), *(args or (str(self.file), str(self.list)))],
            stdin=subprocess.DEVNULL,
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def written_public_key(self) -> str:
        """Открытая часть записанного ключа. Файл, открытый другим, ssh-keygen не читает, как и ssh."""
        shown = subprocess.run(
            ["ssh-keygen", "-y", "-P", "", "-f", str(self.file)], capture_output=True, text=True, timeout=30
        )
        assert shown.returncode == 0, shown.stderr
        return shown.stdout


@pytest.fixture
def runner(tmp_path) -> Runner:
    return Runner(tmp_path)


def test_key_is_written_for_its_owner_only_and_is_not_printed(runner):
    private, public = runner.key()
    runner.list.write_text(public, encoding="utf-8")

    result = runner.write_key(private)

    assert result.returncode == 0, result.stdout + result.stderr
    assert runner.written_public_key().split()[1] == public.split()[1]
    assert runner.file.stat().st_mode & 0o777 == 0o600
    assert fingerprint(public) in result.stdout
    printed = result.stdout + result.stderr
    assert [line for line in private.splitlines() if line in printed] == []


def test_key_pasted_from_windows_works(runner):
    """Секрет вставили через буфер Windows: в строках остался \\r, перевода строки в конце нет."""
    private, public = runner.key()
    runner.list.write_text(public, encoding="utf-8")

    result = runner.write_key(private.strip().replace("\n", "\r\n"))

    assert result.returncode == 0, result.stdout + result.stderr
    assert runner.written_public_key().split()[1] == public.split()[1]


def test_file_left_open_to_others_is_replaced(runner):
    """Прежний прогон оборвали, файл остался с широкими правами: новый ключ их не наследует."""
    private, public = runner.key()
    runner.list.write_text(public, encoding="utf-8")
    runner.file.write_text("прежний", encoding="utf-8")
    runner.file.chmod(0o644)

    result = runner.write_key(private)

    assert result.returncode == 0, result.stdout + result.stderr
    assert runner.file.stat().st_mode & 0o777 == 0o600


@pytest.mark.parametrize(
    "line",
    [
        lambda public, other: other + public.replace("deploy-runner", "deploy-runner-next"),
        lambda public, other: f'{other}from="192.168.2.122",restrict {public}',
        lambda public, other: f"{other}\t{public}",
    ],
    ids=["second-of-two", "conditions-first", "indented"],
)
def test_key_is_found_wherever_the_list_keeps_it(runner, line):
    """При замене в списке два ключа выкатки, а перед ключом бывают условия входа."""
    private, public = runner.key()
    runner.list.write_text(line(public, runner.key("deploy-runner-old")[1]), encoding="utf-8")

    result = runner.write_key(private)

    assert result.returncode == 0, result.stdout + result.stderr


def assert_refused(runner: Runner, result: subprocess.CompletedProcess, reason: str) -> None:
    assert result.returncode == 1, result.stdout + result.stderr
    assert result.stdout.startswith("::error title=Deploy key (#5400)::")
    assert reason in result.stdout
    assert "docs/runbooks/ssh-keys.md, раздел 4" in result.stdout
    assert not runner.file.exists(), "после отказа ключ на сборочной машине не остаётся"


@pytest.mark.parametrize(
    ("secret", "reason"),
    [
        (lambda runner: None, "Секрет ROBBOX_DEPLOY_SSH_KEY пуст"),
        (lambda runner: "", "Секрет ROBBOX_DEPLOY_SSH_KEY пуст"),
        (lambda runner: "не ключ", "не закрытый ключ ssh или ключ под паролем"),
        (lambda runner: runner.key("open")[1], "не закрытый ключ ssh или ключ под паролем"),
        (lambda runner: runner.key("cut")[0][:200], "не закрытый ключ ssh или ключ под паролем"),
        (lambda runner: runner.key("locked", "password")[0], "не закрытый ключ ssh или ключ под паролем"),
    ],
    ids=["no-secret", "empty", "not-a-key", "public-part", "cut", "with-a-password"],
)
def test_useless_secret_stops_the_deploy(runner, secret, reason):
    runner.list.write_text(runner.key()[1], encoding="utf-8")

    assert_refused(runner, runner.write_key(secret(runner)), reason)


@pytest.mark.parametrize(
    "listed",
    [
        lambda public, other: other,
        lambda public, other: f"{other}# {public}",
        lambda public, other: other + public.replace(public.split()[1], public.split()[1][:-4]),
    ],
    ids=["another-key", "commented-out", "cut-line"],
)
def test_key_missing_from_the_list_stops_the_deploy(runner, listed):
    """Этот же список выкатка поставит на платы: без своего ключа в нём следующая туда не войдёт."""
    private, public = runner.key()
    other = new_key(runner.keys / "other", "deploy-runner")[1]
    runner.list.write_text(listed(public, other), encoding="utf-8")

    result = runner.write_key(private)

    assert_refused(runner, result, f"Ключа выкатки {fingerprint(public)} нет в {runner.list}")


def test_missing_list_stops_the_deploy(runner):
    private, _ = runner.key()

    assert_refused(runner, runner.write_key(private), f"нет в {runner.list}")


def test_key_that_could_not_be_written_stops_the_deploy(runner, tmp_path):
    private, public = runner.key()
    runner.list.write_text(public, encoding="utf-8")
    nowhere = tmp_path / "нет такого каталога" / "key"

    result = runner.write_key(private, str(nowhere), str(runner.list))

    assert_refused(runner, result, f"Ключ не записался в {nowhere}")


@pytest.mark.parametrize("args", [("one",), ("one", "two", "three")], ids=["one", "three"])
def test_wrong_number_of_parameters(runner, args):
    result = runner.write_key("ключ", *args)

    assert result.returncode == 2
    assert result.stderr.startswith("usage:")


# -- шаги выкатки --------------------------------------------------------------------------------------------------


def deploy_steps() -> list[dict]:
    jobs = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"]
    assert list(jobs) == ["deploy-and-verify"], "новая работа получает свой ключ и свою уборку"
    return jobs["deploy-and-verify"]["steps"]


def setup_step() -> dict:
    return next(step for step in deploy_steps() if step.get("id") == "setup")


class Deploy:
    """Каталог раннера и чекаут, в списке ключей которого стоит ``listed``."""

    def __init__(self, tmp_path: Path, listed: str):
        self.temp = tmp_path / "runner_temp"
        self.temp.mkdir()
        self.env_file = tmp_path / "github_env"
        self.checkout = tmp_path / "checkout"
        keys = self.checkout / "host" / "common" / "ssh"
        keys.mkdir(parents=True)
        (keys / "authorized_keys").write_text(listed, encoding="utf-8")
        shutil.copy(REPO / "host/common/ssh/board_host_keys", keys)
        (self.checkout / "scripts").symlink_to(REPO / "scripts")
        self.output = tmp_path / "github_output"

    def do(self, step: dict, private: str = "") -> subprocess.CompletedProcess:
        given = {"inputs.environment": "staging", "inputs.registry_source": "local", "github.ref_name": "develop"}
        text = re.sub(r"\$\{\{ (\S+) \}\}", lambda found: given[found.group(1)], step["run"])
        return subprocess.run(
            ["bash", "-e", "-c", text],
            cwd=self.checkout,
            stdin=subprocess.DEVNULL,
            env={
                "PATH": os.environ["PATH"],
                "HOME": str(self.checkout),
                "RUNNER_TEMP": str(self.temp),
                "GITHUB_ENV": str(self.env_file),
                "GITHUB_OUTPUT": str(self.output),
                SECRET: private,
            },
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def ssh_opts(self) -> list[str]:
        lines = self.env_file.read_text(encoding="utf-8").splitlines()
        return [line.partition("=")[2] for line in lines if line.startswith("SSH_OPTS=")]


def test_deploy_logs_in_by_the_key_it_wrote_and_removes_it_in_the_last_step(tmp_path):
    private, public = new_key(tmp_path / "keys", "deploy-runner")
    deploy = Deploy(tmp_path, public)

    result = deploy.do(setup_step(), private)

    assert result.returncode == 0, result.stdout + result.stderr
    key, known_hosts = sorted(deploy.temp.iterdir())
    (ssh_opts,) = deploy.ssh_opts()
    assert ssh_opts.startswith(f"-i {key} -o IdentitiesOnly=yes ")
    assert f" -o StrictHostKeyChecking=yes -o UserKnownHostsFile={known_hosts} " in ssh_opts

    last = deploy_steps()[-1]
    assert last["if"] == "always()", "ключ стирается и после оборванной выкатки"
    assert deploy.do(last).returncode == 0
    assert list(deploy.temp.iterdir()) == []


def test_deploy_stops_in_the_setup_step_when_a_board_has_no_key_of_its_own(tmp_path):
    """Без ключа платы ssh отказал бы только на ней, посреди выкатки."""
    private, public = new_key(tmp_path / "keys", "deploy-runner")
    deploy = Deploy(tmp_path, public)
    (deploy.checkout / "host/common/ssh/board_host_keys").write_text("# пусто\n", encoding="utf-8")

    result = deploy.do(setup_step(), private)

    assert result.returncode == 1 and "robbox-main" in result.stdout
    assert deploy.ssh_opts() == []


def test_deploy_stops_in_the_setup_step_when_the_key_is_not_in_the_list(tmp_path):
    private, _ = new_key(tmp_path / "keys", "deploy-runner")
    deploy = Deploy(tmp_path, new_key(tmp_path / "keys", "other")[1])

    result = deploy.do(setup_step(), private)

    assert result.returncode == 1
    assert deploy.ssh_opts() == []


def test_key_is_ready_before_the_first_login_and_in_a_dry_run_too():
    steps = deploy_steps()
    names = [step.get("name", step.get("uses")) for step in steps]
    logins = [number for number, step in enumerate(steps) if re.search(r"ros2@|SSH_OPTS", str(step))]

    assert logins[0] == names.index(setup_step()["name"])
    assert len(logins) > 10, "шаги выкатки зовут ssh иначе: проверка их не видит"
    assert "if" not in setup_step(), "сухой прогон обязан сказать, что ключ не подходит"


def test_only_the_setup_step_gets_the_secret():
    holders = [step.get("name") for step in deploy_steps() if SECRET in str(step)]

    assert holders == [setup_step()["name"]]
    assert WORKFLOW.read_text(encoding="utf-8").count(f"secrets.{SECRET}") == 1


def test_deploy_knows_no_password():
    """Запасной вход по паролю или пароль для sudo вернули бы пароль в открытый репозиторий."""
    text = WORKFLOW.read_text(encoding="utf-8")

    passwords = r"sshpass|SSHPASS|PI_PASSWORD|SSH_PASSWORD|PasswordAuthentication|SUDO_PASSWORD|sudo -S"
    assert re.findall(passwords, text) == []


# -- sudo без пароля -----------------------------------------------------------------------------------------------

SUDO_STEP = "[All Pi] sudo without a password (#5400)"
# «Плата» — каталог по её адресу: файл asks_password в нём значит, что правила sudo на плате нет.
FAKE_SSH = r"""#!/usr/bin/env bash
echo "$*" >> "$FAKE_LOG"
address="${@: -2:1}"
if [ -e "$FAKE_BOARDS/${address#ros2@}/asks_password" ]; then
    echo "sudo: a password is required" >&2
    exit 1
fi
"""


def ask_boards(tmp_path: Path, *asking: str) -> tuple[subprocess.CompletedProcess, list[str]]:
    """Шаг проверки sudo на трёх платах; ``asking`` — платы, на которых sudo спрашивает пароль."""
    program = tmp_path / "bin" / "ssh"
    program.parent.mkdir()
    program.write_text(FAKE_SSH, encoding="utf-8")
    program.chmod(0o755)
    for board in asking:
        (tmp_path / "boards" / board).mkdir(parents=True)
        (tmp_path / "boards" / board / "asks_password").touch()
    step = next(step for step in deploy_steps() if step.get("name") == SUDO_STEP)
    log = tmp_path / "ssh.log"
    result = subprocess.run(
        ["bash", "-e", "-c", re.sub(r"\$\{\{ env\.(\w+)_pi_ip \}\}", r"\1", step["run"])],
        stdin=subprocess.DEVNULL,
        env={
            "PATH": f"{program.parent}{os.pathsep}{os.environ['PATH']}",
            "SSH_OPTS": "-o BatchMode=yes",
            "FAKE_BOARDS": str(tmp_path / "boards"),
            "FAKE_LOG": str(log),
        },
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )
    return result, log.read_text(encoding="utf-8").splitlines()


def test_deploy_goes_on_when_no_board_asks_for_a_sudo_password(tmp_path):
    result, calls = ask_boards(tmp_path)

    assert result.returncode == 0, result.stdout + result.stderr
    assert calls == [f"-o BatchMode=yes ros2@{board} sudo -k -n true" for board in ("main", "vision", "sound")]


def test_deploy_stops_and_names_every_board_that_asks_for_a_sudo_password(tmp_path):
    """Без правила выкатка встала бы на полпути: чекаут платы новый, а хостовые файлы прежние."""
    result, calls = ask_boards(tmp_path, "vision", "sound")

    assert result.returncode == 1
    assert len(calls) == 3, "о всех платах сказано сразу, а не по одной за прогон"
    title = "::error title=sudo (#5400)::"
    errors = [line.removeprefix(title) for line in result.stdout.splitlines() if line.startswith(title)]
    assert [line.partition(":")[0] for line in errors] == ["Vision Pi", "Sound Pi"]
    assert all("docs/runbooks/ssh-keys.md, раздел 8" in line for line in errors)


def test_sudo_is_checked_before_the_boards_are_touched():
    names = [str(step.get("name")) for step in deploy_steps()]

    asked = names.index("[All Pi] Board role check (#4375)")
    changed = min(number for number, name in enumerate(names) if "Fetch the run commit" in name)
    assert asked < names.index(SUDO_STEP) < changed


def test_sudo_in_the_deploy_never_waits_for_a_password():
    """Пак ставится по `ssh -tt`: там sudo без `-n` спросил бы пароль и ждал бы его до отмены прогона."""
    commands = [line for step in deploy_steps() for line in step.get("run", "").splitlines()]
    calls = [line.strip() for line in commands if re.search(r"\bsudo -|\bsudo [a-z]", line) and "echo" not in line]

    assert len(calls) > 7, "шаги выкатки зовут sudo иначе: проверка их не видит"
    assert [line for line in calls if not re.search(r"\bsudo (-k )?-n ", line)] == []

"""Список ключей ssh для трёх плат и его установщик host/common/ssh/install_authorized_keys.sh (#5400).

Ошибка в списке закрывает вход на плату сразу всем, в том числе выкатке, которая могла бы её исправить. Поэтому
проверяются обе части:

* установщик — негодный список не ставит и прежний не трогает;
* сам файл host/common/ssh/authorized_keys — его разбирает ssh-keygen, а пускает по нему настоящий sshd на
  127.0.0.1. Закрытых частей ключей здесь нет, поэтому тела ключей для входа подменены свежими; подписи и
  условия входа остаются из файла. Опечатку в условиях ssh-keygen не замечает, sshd с ней ключ не принимает.

Без сети и без root. Шаг выкатки, который зовёт установщик, проверяет test_sync_host_files.py.
"""

from __future__ import annotations

import getpass
import os
import re
import shutil
import socket
import subprocess
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
KEYS_DIR = REPO / "host" / "common" / "ssh"
INSTALLER = KEYS_DIR / "install_authorized_keys.sh"
AUTHORIZED_KEYS = KEYS_DIR / "authorized_keys"
STUDIO_INSTALLER = REPO / "scripts" / "studio" / "install_ro_key.sh"
SSHD = "/usr/sbin/sshd"
KEY_LINE = re.compile(r"(?:(?P<conditions>.+) )?(?P<key>(?:ssh-ed25519|ssh-rsa) \S+) (?P<name>\S+)")

# В CI эти программы обязаны быть: пропуск там означал бы, что список никто не проверил.
IN_CI = "GITHUB_ACTIONS" in os.environ
pytestmark = pytest.mark.skipif(
    os.name != "posix" or (shutil.which("ssh-keygen") is None and not IN_CI), reason="нужны POSIX и ssh-keygen"
)
needs_sshd = pytest.mark.skipif(not os.access(SSHD, os.X_OK) and not IN_CI, reason=f"нужен {SSHD}")


def new_key(directory: Path, name: str) -> str:
    """Свежая пара ``directory/name``; возвращает строку открытого ключа с подписью ``name``."""
    directory.mkdir(exist_ok=True)
    subprocess.run(
        ["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", name, "-f", str(directory / name)],
        stdin=subprocess.DEVNULL,
        timeout=30,
        check=True,
    )
    return (directory / f"{name}.pub").read_text(encoding="utf-8")


def checkout_entries() -> list[re.Match]:
    """Строки с ключами из настоящего списка."""
    found = []
    for line in AUTHORIZED_KEYS.read_text(encoding="utf-8").splitlines():
        if line and not line.startswith("#"):
            entry = KEY_LINE.fullmatch(line)
            assert entry, f"строка без подписи или с неизвестным видом ключа: {line}"
            found.append(entry)
    return found


# -- установщик ----------------------------------------------------------------------------------------------------


class Board:
    """Плата одним каталогом: список из чекаута и домашний каталог, в который он ставится."""

    def __init__(self, tmp_path: Path):
        self.tmp = tmp_path
        self.source = tmp_path / "authorized_keys"
        self.home = tmp_path / "home"
        self.home.mkdir()
        self.installed = self.home / ".ssh" / "authorized_keys"
        self.bin = tmp_path / "bin"
        self.bin.mkdir()

    def key(self, name: str) -> str:
        return new_key(self.tmp / "keys", name)

    def on_board(self, *lines: str) -> str:
        """Список, который стоит на плате до установки."""
        self.installed.parent.mkdir()
        self.installed.write_text("".join(lines), encoding="utf-8")
        return self.installed.read_text(encoding="utf-8")

    def fake(self, program: str, body: str) -> None:
        (self.bin / program).write_text(f"#!/bin/sh\n{body}\n", encoding="utf-8")
        (self.bin / program).chmod(0o755)

    def run(self, *args: str, path: str | None = None) -> subprocess.CompletedProcess:
        return subprocess.run(
            ["bash", str(INSTALLER), "--src", str(self.source), "--dst", str(self.installed), *args],
            stdin=subprocess.DEVNULL,
            env={**os.environ, "PATH": path or f"{self.bin}:{os.environ['PATH']}"},
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def files(self) -> list[str]:
        return sorted(path.name for path in self.installed.parent.iterdir())


@pytest.fixture
def board(tmp_path) -> Board:
    return Board(tmp_path)


def test_list_is_replaced_whole_and_the_old_one_stays_next_to_it(board):
    """Ключ, дописанный на плате руками, уходит; вернуть прежний список можно из файла рядом."""
    deploy = board.key("deploy-runner")
    before = board.on_board(deploy, board.key("stray"))
    board.source.write_text(deploy + board.key("owner"), encoding="utf-8")

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert board.installed.read_bytes() == board.source.read_bytes()
    assert board.installed.with_name("authorized_keys.prev").read_text(encoding="utf-8") == before
    assert "ключей: 2; прежний список" in result.stdout
    assert "stray" not in result.stdout + result.stderr, "подпись снятого ключа в открытый журнал не печатается"


def test_show_prints_the_changes_and_writes_nothing(board):
    deploy = board.key("deploy-runner")
    before = board.on_board(deploy, board.key("stray"))
    board.source.write_text(deploy + board.key("owner"), encoding="utf-8")

    result = board.run("--show")

    assert result.returncode == 0, result.stderr
    signs = [line.split()[0] for line in result.stdout.splitlines()]
    assert signs == ["+", "-"], result.stdout
    assert board.installed.read_text(encoding="utf-8") == before
    assert board.files() == ["authorized_keys"]


def test_equal_list_is_left_alone(board):
    board.source.write_text(board.on_board(board.key("deploy-runner")), encoding="utf-8")
    inode = board.installed.stat().st_ino

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "на плате уже такой" in result.stdout
    assert board.installed.stat().st_ino == inode
    assert board.files() == ["authorized_keys"]


def test_changed_conditions_of_the_same_key_are_named_and_installed(board):
    """Сняли с ключа условия входа — по отпечаткам список прежний, а пускает иначе."""
    deploy, studio = board.key("deploy-runner"), board.key("studio-ro")
    board.on_board(deploy, studio)
    board.source.write_text(f"{deploy}restrict {studio}", encoding="utf-8")

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "ключи те же; отличаются подписи, повторы, порядок или условия входа" in result.stdout
    assert board.installed.read_bytes() == board.source.read_bytes()


@pytest.mark.parametrize("args", [(), ("--show",)], ids=["install", "show"])
@pytest.mark.parametrize(
    ("bad_list", "reason"),
    [
        (lambda deploy, owner: "", "нет ни одного ключа"),
        (lambda deploy, owner: "# одни пояснения\n\n", "нет ни одного ключа"),
        (lambda deploy, owner: f"{deploy}{owner[:40]}\n", "строк с ключами 2, а ключей ssh-keygen прочитал 1"),
        (
            lambda deploy, owner: f"{deploy}{owner}{owner.replace('owner', 'again')}",
            "один ключ записан дважды: SHA256:",
        ),
        (lambda deploy, owner: owner, "нет ключа с подписью deploy-runner"),
        (lambda deploy, owner: deploy.replace("deploy-runner", "deploy-runner-next"), "с подписью deploy-runner —"),
    ],
    ids=["empty", "only-comments", "cut-line", "repeated-key", "no-deploy-key", "similar-name"],
)
def test_bad_list_is_refused_and_the_board_keeps_the_old_one(board, bad_list, reason, args):
    before = board.on_board(board.key("stray"))
    board.source.write_text(bad_list(board.key("deploy-runner"), board.key("owner")), encoding="utf-8")

    result = board.run(*args)

    assert result.returncode == 1
    assert reason in result.stderr
    assert "список на плате прежний" in result.stderr
    assert board.installed.read_text(encoding="utf-8") == before
    assert board.files() == ["authorized_keys"]


def test_directory_of_another_user_is_refused(board):
    """Файл, записанный от root, sshd у ros2 не прочитает: вход по ключам закрылся бы всем."""
    before = board.on_board(board.key("stray"))
    board.source.write_text(board.key("deploy-runner"), encoding="utf-8")
    board.fake("id", "echo 4242")

    result = board.run()

    assert result.returncode == 1
    assert "каталог другого пользователя; запускать от ros2, без sudo" in result.stderr
    assert board.installed.read_text(encoding="utf-8") == before


@pytest.mark.parametrize(
    ("program", "reason"),
    [
        ("mktemp", "не создаётся файл"),
        ("cat", "новый список не записался"),
        ("cp", "не сохранилась копия прежнего списка"),
        ("mv", "не заменился"),
    ],
    ids=["mktemp", "cat", "cp", "mv"],
)
def test_interrupted_install_leaves_the_old_list(board, program, reason):
    """Кончилось место или сломалась карта памяти: на плате прежний список, недописанных файлов рядом нет."""
    before = board.on_board(board.key("stray"))
    board.source.write_text(board.key("deploy-runner"), encoding="utf-8")
    board.fake(program, "exit 1")

    result = board.run()

    assert result.returncode == 1
    assert reason in result.stderr
    assert board.installed.read_text(encoding="utf-8") == before
    assert not list(board.installed.parent.glob(".authorized_keys.*"))


def test_without_ssh_keygen_nothing_is_installed(board):
    before = board.on_board(board.key("stray"))
    board.source.write_text(board.key("deploy-runner"), encoding="utf-8")
    for program in ("bash", "dirname"):
        (board.bin / program).symlink_to(shutil.which(program))

    result = board.run(path=str(board.bin))

    assert result.returncode == 1
    assert "нет программы ssh-keygen" in result.stderr
    assert board.installed.read_text(encoding="utf-8") == before


@pytest.mark.parametrize("args", [("--aply",), ("--src",)], ids=["unknown", "no-value"])
def test_wrong_parameters_are_refused_with_the_help_text(board, args):
    board.source.write_text(board.key("deploy-runner"), encoding="utf-8")

    result = board.run(*args)

    assert result.returncode == 2
    assert "Коды возврата" in result.stderr
    assert not board.installed.exists()


# -- сам список ----------------------------------------------------------------------------------------------------


def test_checkout_list_is_accepted_by_the_installer(tmp_path):
    installed = tmp_path / "authorized_keys"

    result = subprocess.run(
        ["bash", str(INSTALLER), "--dst", str(installed)],
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )

    assert result.returncode == 0, result.stderr
    assert installed.read_bytes() == AUTHORIZED_KEYS.read_bytes()


def test_names_are_unique_and_tell_nothing_about_people():
    """Репозиторий открытый: подпись вида user@host выдала бы почту или имя машины."""
    names = [entry["name"] for entry in checkout_entries()]

    assert [name for name in names if not re.fullmatch(r"[a-z0-9-]+", name)] == []
    assert len(names) == len(set(names))


def test_no_private_key_lies_next_to_the_list():
    for path in KEYS_DIR.iterdir():
        assert "PRIVATE KEY" not in path.read_text(encoding="utf-8"), path.name


def test_only_the_studio_key_is_limited_and_exactly_as_its_installer_writes_it(tmp_path):
    """Одна строка в двух местах: install_ro_key.sh с другими условиями счёл бы ключ чужим и остановился."""
    limited = [entry for entry in checkout_entries() if entry["conditions"]]
    assert [entry["name"] for entry in limited] == ["studio-ro"]
    public = tmp_path / "studio_ro.pub"
    public.write_text(f"{limited[0]['key']} studio-ro\n", encoding="utf-8")

    dry_run = subprocess.run(
        ["bash", str(STUDIO_INSTALLER), "10.1.1.10", str(public)],
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )

    assert dry_run.returncode == 0, dry_run.stderr
    assert limited[0].string in dry_run.stdout.splitlines()


# -- вход через настоящий sshd -------------------------------------------------------------------------------------


class Door:
    """sshd на 127.0.0.1 со списком из чекаута, в котором тела ключей заменены свежими."""

    def __init__(self, tmp: Path):
        self.tmp = tmp
        self.keys = tmp / "keys"
        lines = []
        for entry in checkout_entries():
            conditions = f"{entry['conditions']} " if entry["conditions"] else ""
            lines.append(conditions + new_key(self.keys, entry["name"]))
        (tmp / "authorized_keys").write_text("".join(lines), encoding="utf-8")
        new_key(tmp, "host_key")
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            self.port = probe.getsockname()[1]
        (tmp / "sshd_config").write_text(
            f"Port {self.port}\n"
            "ListenAddress 127.0.0.1\n"
            f"HostKey {tmp / 'host_key'}\n"
            f"AuthorizedKeysFile {tmp / 'authorized_keys'}\n"
            "PasswordAuthentication no\n"
            "KbdInteractiveAuthentication no\n"
            "UsePAM no\n"
            "StrictModes no\n"  # каталог pytest лежит в /tmp, куда пишут все
            "PidFile none\n",
            encoding="utf-8",
        )
        self.log = tmp / "sshd.log"
        with self.log.open("wb") as log:
            self.server = subprocess.Popen(
                [SSHD, "-D", "-e", "-f", str(tmp / "sshd_config")],
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        self._wait_until_open()

    def _wait_until_open(self) -> None:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and self.server.poll() is None:
            try:
                socket.create_connection(("127.0.0.1", self.port), timeout=1).close()
                return
            except OSError:
                time.sleep(0.05)
        self.close()
        pytest.fail(f"sshd не поднялся: {self.log.read_text(encoding='utf-8')}")

    def enter(self, name: str) -> subprocess.CompletedProcess:
        """Вход ключом ``name`` с просьбой выполнить команду."""
        options = {
            "BatchMode": "yes",
            "IdentitiesOnly": "yes",
            "IdentityAgent": "none",
            "StrictHostKeyChecking": "no",
            "UserKnownHostsFile": "/dev/null",
            "LogLevel": "ERROR",
        }
        return subprocess.run(
            ["ssh", "-F", "none", "-p", str(self.port), "-i", str(self.keys / name)]
            + [part for option, value in options.items() for part in ("-o", f"{option}={value}")]
            + [f"{getpass.getuser()}@127.0.0.1", "echo command-ran"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def close(self) -> None:
        self.server.terminate()
        self.server.wait(timeout=20)


@pytest.fixture(scope="module")
def door(tmp_path_factory):
    opened = Door(tmp_path_factory.mktemp("door"))
    yield opened
    opened.close()


@needs_sshd
def test_every_unlimited_key_runs_commands(door):
    for entry in checkout_entries():
        if entry["conditions"]:
            continue
        result = door.enter(entry["name"])
        assert (result.returncode, result.stdout) == (0, "command-ran\n"), f"{entry['name']}: {result.stderr}"


@needs_sshd
def test_studio_key_gets_its_gate_instead_of_the_command(door):
    """Гейта на этой машине нет — bash так и отвечает; просьба студии при этом не выполнена."""
    result = door.enter("studio-ro")

    assert result.returncode == 127, result.stderr
    assert "/home/ros2/.local/bin/studio_ro_gate.sh" in result.stderr
    assert result.stdout == ""


@needs_sshd
def test_key_outside_the_list_is_refused(door):
    new_key(door.keys, "stray")

    result = door.enter("stray")

    assert result.returncode == 255
    assert "Permission denied" in result.stderr


@needs_sshd
@pytest.mark.parametrize("ours, takes", [(False, "yes"), (True, "no")], ids=["образ", "с нашим файлом"])
def test_real_sshd_takes_no_password_once_the_file_is_there(tmp_path, ours, takes):
    """Файл образа ``50-cloud-init.conf`` пускает по паролю; наш стоит раньше по имени, а sshd слушает первое значение."""
    extra = tmp_path / "sshd_config.d"
    extra.mkdir()
    (extra / "50-cloud-init.conf").write_text("PasswordAuthentication yes\n", encoding="utf-8")
    if ours:
        shutil.copy(KEYS_DIR / "05-keys-only.conf", extra)
    new_key(tmp_path, "host_key")
    config = tmp_path / "sshd_config"
    config.write_text(f"Include {extra}/*.conf\nHostKey {tmp_path / 'host_key'}\nUsePAM yes\n", encoding="utf-8")

    told = subprocess.run(
        [SSHD, "-T", "-f", str(config)],
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )

    assert told.returncode == 0, told.stderr
    assert f"passwordauthentication {takes}" in told.stdout.splitlines()
    assert "pubkeyauthentication yes" in told.stdout.splitlines()

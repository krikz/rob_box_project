"""Выкатка узнаёт плату по её ключу ssh: scripts/ci/board_known_hosts.sh (#5400).

До 26.12.2026 выкатка верила любой машине, которая ответила по адресу платы, и слала ей пароль sudo. Теперь ключи плат
лежат в репозитории, и ssh сверяет плату с ними до входа. Здесь — сам скрипт, список из чекаута и настоящий sshd,
который представляется своим или чужим ключом.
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
SCRIPT = REPO / "scripts" / "ci" / "board_known_hosts.sh"
CHECK_ROLE = REPO / "scripts" / "deploy" / "check_board_role.sh"
CHECKOUT_LIST = REPO / "host" / "common" / "ssh" / "board_host_keys"
BOARDS = ("main", "vision", "sound")

# В CI ssh-keygen и sshd обязаны быть: пропуск там означал бы, что плату никто не сверяет.
IN_CI = "GITHUB_ACTIONS" in os.environ
SSHD = shutil.which("sshd", path=f"{os.environ.get('PATH', '')}:/usr/sbin:/usr/local/sbin")
pytestmark = pytest.mark.skipif(
    os.name != "posix" or (shutil.which("ssh-keygen") is None and not IN_CI), reason="нужны POSIX и ssh-keygen"
)
needs_sshd = pytest.mark.skipif(SSHD is None and not IN_CI, reason="нужен sshd")


def new_key(directory: Path, name: str) -> str:
    """Свежий ключ машины ``directory/name``; открытая часть — тип и тело, без подписи."""
    command = ["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "", "-f", str(directory / name)]
    subprocess.run(command, stdin=subprocess.DEVNULL, timeout=30, check=True)
    return " ".join((directory / f"{name}.pub").read_text(encoding="utf-8").split()[:2])


def targets(addresses=("10.1.1.10", "10.1.1.11", "10.1.1.12"), ports=("22", "22", "22")) -> str:
    """Строки board_ssh_targets.sh: адреса и порты трёх плат."""
    lines = [f"{board}_pi_addr={address}" for board, address in zip(BOARDS, addresses)]
    lines += [f"{board}_pi_ssh_port={port}" for board, port in zip(BOARDS, ports)]
    return "\n".join([*lines, "ssh_target_opts=", ""])


def write_known_hosts(listed: Path, file: Path, said: str, *roles: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["bash", str(SCRIPT), str(listed), str(file), *roles],
        input=said, capture_output=True, text=True, encoding="utf-8", timeout=60,
    )


@pytest.fixture
def boards(tmp_path):
    """Список ключей трёх плат и куда писать known_hosts."""
    keys = {board: new_key(tmp_path, board) for board in BOARDS}
    listed = tmp_path / "board_host_keys"
    listed.write_text("# платы\n" + "".join(f"robbox-{board} {key}\n" for board, key in keys.items()), encoding="utf-8")
    return keys, listed, tmp_path / "known_hosts"


def test_each_board_has_its_own_key_under_its_address(boards):
    keys, listed, file = boards

    result = write_known_hosts(listed, file, targets())

    assert result.returncode == 0, result.stdout + result.stderr
    assert file.read_text(encoding="utf-8").splitlines() == [
        f"10.1.1.10 {keys['main']}", f"10.1.1.11 {keys['vision']}", f"10.1.1.12 {keys['sound']}"]
    assert result.stdout.count("SHA256:") == 3


def test_boards_behind_one_address_differ_by_port(boards):
    """За пробросом портов ssh ищет ключ записью «[адрес]:порт» — и ssh-keygen её находит."""
    keys, listed, file = boards

    assert write_known_hosts(listed, file, targets(("192.168.2.121",) * 3, ("2220", "2221", "2222"))).returncode == 0

    found = subprocess.run(["ssh-keygen", "-F", "[192.168.2.121]:2221", "-f", str(file)],
                           stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30)
    assert found.stdout.splitlines()[-1].endswith(keys["vision"])


def test_named_roles_are_the_only_ones_written(boards):
    """Голосовая проверка ходит только на Sound и на katana: адреса Main и Vision ей не нужны."""
    keys, listed, file = boards

    result = write_known_hosts(listed, file, "sound_pi_addr=192.168.2.121\nsound_pi_ssh_port=2222\n", "sound")

    assert result.returncode == 0, result.stdout + result.stderr
    assert file.read_text(encoding="utf-8") == f"[192.168.2.121]:2222 {keys['sound']}\n"


def without(board):
    return lambda text: "".join(line for line in text.splitlines(True) if not line.startswith(f"robbox-{board} "))


@pytest.mark.parametrize(("change", "said", "reason"), [
    (without("sound"), targets(), "должна быть одна строка robbox-sound"),
    (lambda text: text + text.splitlines(True)[1], targets(), "должна быть одна строка robbox-main"),
    (lambda text: re.sub(r"(robbox-vision \S+ \S{20})\S+", r"\1", text), targets(), "robbox-vision"),
    (lambda text: text, targets().replace("vision_pi_addr=10.1.1.11", "vision_pi_addr="), "платы vision не названы"),
    (lambda text: text, "", "платы main не названы"),
], ids=["no-board", "twice", "cut-key", "no-address", "nothing-said"])
def test_a_list_that_does_not_name_every_board_stops_the_deploy(boards, change, said, reason):
    _keys, listed, file = boards
    listed.write_text(change(listed.read_text(encoding="utf-8")), encoding="utf-8")

    result = write_known_hosts(listed, file, said)

    assert result.returncode == 1
    assert "::error title=Board host keys (#5400)::" in result.stdout and reason in result.stdout
    assert not file.exists(), "с половиной списка выкатка не идёт"


def test_no_list_and_a_wrong_call_are_refused(tmp_path):
    assert write_known_hosts(tmp_path / "нет", tmp_path / "known_hosts", targets()).returncode == 1
    call = subprocess.run(["bash", str(SCRIPT)], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30)
    assert call.returncode == 2 and call.stderr.startswith("usage:")


def test_the_checkout_names_the_three_boards(tmp_path):
    """Список из репозитория скрипт принимает; закрытых ключей в нём нет."""
    result = write_known_hosts(CHECKOUT_LIST, tmp_path / "known_hosts", targets())

    assert result.returncode == 0, result.stdout + result.stderr
    assert "PRIVATE KEY" not in CHECKOUT_LIST.read_text(encoding="utf-8")


# -- настоящий sshd ------------------------------------------------------------------------------------------------


class Board:
    """sshd на 127.0.0.1, который представляется ключом ``host_key``; внутрь пускает ключ ``login``."""

    def __init__(self, tmp: Path, host_key: str):
        self.tmp = tmp
        (tmp / "authorized_keys").write_text(new_key(tmp, "login") + "\n", encoding="utf-8")
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            self.port = probe.getsockname()[1]
        config = (f"Port {self.port}\nListenAddress 127.0.0.1\nHostKey {tmp / host_key}\n"
                  f"AuthorizedKeysFile {tmp / 'authorized_keys'}\nPasswordAuthentication no\n"
                  "KbdInteractiveAuthentication no\nUsePAM no\nStrictModes no\nPidFile none\n")
        (tmp / "sshd_config").write_text(config, encoding="utf-8")
        self.server = subprocess.Popen(
            [SSHD, "-D", "-e", "-f", str(tmp / "sshd_config")],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            try:
                socket.create_connection(("127.0.0.1", self.port), timeout=1).close()
                return
            except OSError:
                time.sleep(0.05)
        self.close()
        pytest.fail("sshd не поднялся")

    def close(self) -> None:
        self.server.terminate()
        self.server.wait(timeout=20)

    def asked_by_the_deploy(self, known_hosts: Path) -> subprocess.CompletedProcess:
        """Первый вход выкатки: проверка роли платы с теми же опциями ssh."""
        options = ["-i", str(self.tmp / "login"), "-o", "IdentitiesOnly=yes", "-o", "BatchMode=yes",
                   "-o", "StrictHostKeyChecking=yes", "-o", f"UserKnownHostsFile={known_hosts}",
                   "-o", "GlobalKnownHostsFile=/dev/null", "-p", str(self.port)]
        return subprocess.run(
            ["bash", str(CHECK_ROLE), "main", "ssh", "-F", "none", "-o", "LogLevel=ERROR", *options,
             f"{getpass.getuser()}@127.0.0.1"],
            env={**os.environ, "BOARD_ROLE_FILE": str(self.tmp / "role")},
            stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding="utf-8", timeout=60,
        )


@needs_sshd
@pytest.mark.parametrize(("presents", "code"), [("main", 0), ("stranger", 2)])
def test_only_the_board_with_its_own_key_is_let_in(boards, tmp_path, presents, code):
    """Чужая машина за адресом платы: ssh отказывает до входа, и выкатка говорит, что делать."""
    _keys, listed, file = boards
    new_key(tmp_path, "stranger")
    (tmp_path / "role").write_text("CHUANGONG_NODE=main\n", encoding="utf-8")
    board = Board(tmp_path, presents)
    try:
        port = str(board.port)
        assert write_known_hosts(listed, file, targets(("127.0.0.1",) * 3, (port, "2221", "2222"))).returncode == 0
        result = board.asked_by_the_deploy(file)
    finally:
        board.close()

    assert result.returncode == code, result.stdout + result.stderr
    said = "✅ Main Pi: плата называет роль main" if code == 0 else (
        "::error title=Board host keys (#5400)::Main Pi: плата представилась не своим ключом ssh")
    assert said in result.stdout
    assert code == 0 or "docs/runbooks/ssh-keys.md, раздел 7" in result.stdout

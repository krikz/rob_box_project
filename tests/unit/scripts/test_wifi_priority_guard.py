"""scripts/diagnostics/wifi_priority_guard.sh: точка не отдаёт машине один приоритет — Wi-Fi переподключается (#5554).

Скрипт идёт по-настоящему, через bash. ``nmcli``, ``ip``, ``ping``, ``docker`` и ``sleep`` подменены в PATH и пишут свои
аргументы в журнал. Сколько ping из пяти вернётся, тест задаёт для каждой метки списком: по числу на проверку, последнее
повторяется.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "diagnostics" / "wifi_priority_guard.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

WIFI_CONNECTED = "docker0:bridge:connected\nwlp2s0:wifi:disconnected\nwlp59s0:wifi:connected\n"
RECONNECT = (
    "docker run --rm --pull=never --net=host --cap-add=NET_ADMIN alpine:3.20 "
    "sh -c ip link set wlp59s0 down; sleep 3; ip link set wlp59s0 up"
)
FAKES = {
    "nmcli": '#!/bin/bash\ncat "$FAKE_DIR/devices"\n',
    "ip": (
        '#!/bin/bash\n[ "$6" = wlp59s0 ] && [ -f "$FAKE_DIR/gateway" ] || exit 0\n'
        'echo "default via $(cat "$FAKE_DIR/gateway") proto dhcp metric 600"\n'
    ),
    # Метка — после -Q, адрес — последним. Первая строка файла answers.<метка> — ответ на эту проверку.
    "ping": (
        '#!/bin/bash\necho "ping $*" >> "$FAKE_DIR/calls"\n'
        'while [ "$1" != "-Q" ]; do shift; done\n'
        'answers="$FAKE_DIR/answers.$2"\n'
        'count="$(head -n 1 "$answers")"\n'
        '[ "$(wc -l < "$answers")" -gt 1 ] && sed -i 1d "$answers"\n'
        'echo "5 packets transmitted, $count received, 0% packet loss, time 804ms"\n'
    ),
    "docker": (
        '#!/bin/bash\necho "docker $*" >> "$FAKE_DIR/calls"\n'
        'case "$1" in\n'
        '    image) [ -f "$FAKE_DIR/image" ] ;;\n'
        '    pull) [ -f "$FAKE_DIR/registry" ] && touch "$FAKE_DIR/image" ;;\n'
        "    run)\n"
        '        [ -f "$FAKE_DIR/image" ] || exit 125\n'
        '        if [ -f "$FAKE_DIR/cured_by_reconnect" ]; then\n'
        '            echo 5 > "$FAKE_DIR/answers.0"\n'
        '            echo 5 > "$FAKE_DIR/answers.32"\n'
        "        fi ;;\n"
        "esac\n"
    ),
    "sleep": '#!/bin/bash\necho "sleep $*" >> "$FAKE_DIR/calls"\n',
}


class Machine:
    """Машина с Wi-Fi: ``plain`` и ``marked`` — сколько ping из пяти вернётся без метки и с меткой 32, по проверкам."""

    def __init__(self, tmp_path: Path, plain: list[int], marked: list[int], devices: str = WIFI_CONNECTED) -> None:
        self.dir = tmp_path
        (tmp_path / "calls").write_text("", encoding="utf-8")
        (tmp_path / "devices").write_text(devices, encoding="utf-8")
        (tmp_path / "gateway").write_text("192.168.2.1", encoding="utf-8")
        (tmp_path / "image").touch()
        (tmp_path / "cured_by_reconnect").touch()
        for mark, answers in (("0", plain), ("32", marked)):
            (tmp_path / f"answers.{mark}").write_text("".join(f"{count}\n" for count in answers), encoding="utf-8")
        bin_dir = tmp_path / "bin"
        bin_dir.mkdir()
        for name, text in FAKES.items():
            (bin_dir / name).write_text(text, encoding="utf-8")
            (bin_dir / name).chmod(0o755)
        self.path = f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}"

    def start(self, *args: str, **env: str) -> subprocess.CompletedProcess[str]:
        full_env = {**os.environ, "PATH": self.path, "FAKE_DIR": str(self.dir), **env}
        return subprocess.run(["bash", str(SCRIPT), *args], env=full_env, capture_output=True, text=True, timeout=30)

    def guard(self, rounds: int, **env: str) -> str:
        """Сторож делает ``rounds`` проверок; возвращает его журнал."""
        done = self.start(WIFI_GUARD_ROUNDS=str(rounds), **env)
        assert done.returncode == 0, done.stderr
        assert done.stderr == ""
        return done.stdout

    def calls(self, prefix: str) -> list[str]:
        lines = (self.dir / "calls").read_text(encoding="utf-8").splitlines()
        return [line for line in lines if line.startswith(prefix)]


def test_healthy_link_is_only_pinged(tmp_path):
    machine = Machine(tmp_path, plain=[5], marked=[5])

    journal = machine.guard(rounds=4)

    assert journal == "", "пока всё в порядке, журнал не растёт"
    assert machine.calls("docker run") == []
    assert machine.calls("ping")[:2] == [
        "ping -n -q -c 5 -i 0.2 -W 1 -Q 0 192.168.2.1",
        "ping -n -q -c 5 -i 0.2 -W 1 -Q 32 192.168.2.1",
    ]


@pytest.mark.parametrize(
    "plain, marked, lost",
    [([0], [5], "без метки"), ([5], [0], "с меткой 32")],
    ids=["priority-0-as-on-26-december", "priority-1-as-on-12-december"],
)
def test_one_silent_priority_three_times_in_a_row_reconnects_wifi(tmp_path, plain, marked, lost):
    machine = Machine(tmp_path, plain, marked)

    journal = machine.guard(rounds=4)

    assert machine.calls("docker run") == [RECONNECT]
    assert f"точка не отдаёт кадры {lost}, проверок подряд: 3. Переподключаю wlp59s0" in journal
    assert "связь вернулась" in journal


@pytest.mark.parametrize(
    "plain, marked",
    [
        ([0, 0, 5], [5]),
        ([0, 0, 5, 0, 0, 5], [5]),
        ([0], [0]),
        ([0], [2]),
        ([1], [5]),
        ([0, 5, 0, 5, 0, 5], [5, 0, 5, 0, 5, 0]),
    ],
    ids=["two-checks", "two-and-two", "no-link-at-all", "weak-link", "lossy-priority", "priorities-take-turns"],
)
def test_other_troubles_are_left_alone(tmp_path, plain, marked):
    """Короткая потеря, пропажа всей связи и слабый сигнал — не этот отказ: переподключение тут не лечит."""
    machine = Machine(tmp_path, plain, marked)

    machine.guard(rounds=6)

    assert machine.calls("docker run") == []


def test_reconnects_are_not_more_frequent_than_the_cooldown(tmp_path):
    """Не помогло — следующая попытка через десять минут: иначе сторож сам держал бы машину без сети."""
    machine = Machine(tmp_path, plain=[0], marked=[5])
    (tmp_path / "cured_by_reconnect").unlink()

    journal = machine.guard(rounds=12)

    assert machine.calls("docker run") == [RECONNECT]
    assert "за минуту связь не вернулась" in journal


def test_after_the_cooldown_it_tries_again(tmp_path):
    machine = Machine(tmp_path, plain=[0], marked=[5])
    (tmp_path / "cured_by_reconnect").unlink()

    machine.guard(rounds=6, WIFI_GUARD_COOLDOWN="0")

    assert machine.calls("docker run") == [RECONNECT, RECONNECT]


@pytest.mark.parametrize(
    "devices, gateway",
    [("eth0:ethernet:connected\nwlp59s0:wifi:disconnected\n", "192.168.2.1"), ("", ""), (WIFI_CONNECTED, "")],
    ids=["wired-only", "no-network-manager", "no-default-route"],
)
def test_machine_without_wifi_gateway_sends_nothing(tmp_path, devices, gateway):
    machine = Machine(tmp_path, plain=[0], marked=[5], devices=devices)
    if not gateway:
        (tmp_path / "gateway").unlink()

    assert machine.guard(rounds=4) == ""

    assert machine.calls("ping") == []
    assert machine.calls("docker") == []


def test_missing_image_is_pulled_while_the_link_is_alive(tmp_path):
    """Образ нужен, когда сети уже нет, а чужая уборка docker могла его удалить."""
    machine = Machine(tmp_path, plain=[5], marked=[5])
    (tmp_path / "image").unlink()
    (tmp_path / "registry").touch()

    assert machine.guard(rounds=3) == ""

    assert machine.calls("docker pull") == ["docker pull -q alpine:3.20"]


def test_failed_container_is_reported_and_the_guard_goes_on(tmp_path):
    machine = Machine(tmp_path, plain=[0], marked=[5])
    (tmp_path / "image").unlink()

    journal = machine.guard(rounds=5)

    assert "переподключить не вышло" in journal
    assert len(machine.calls("ping")) == 10, "после неудачи проверки идут дальше"


@pytest.mark.parametrize(
    "plain, marked, code, words",
    [
        ([5], [5], 0, "отказа приоритета нет"),
        ([0], [5], 1, "не отдаёт кадры без метки"),
        ([4], [0], 1, "не отдаёт кадры с меткой 32"),
        ([0], [0], 2, "не отвечает совсем"),
    ],
)
def test_check_names_the_trouble_and_changes_nothing(tmp_path, plain, marked, code, words):
    """Проверка руками, в том числе с другой машины: адрес станции — в аргументе."""
    machine = Machine(tmp_path, plain, marked)

    done = machine.start("--check", "192.168.2.122")

    assert done.returncode == code, done.stdout + done.stderr
    assert words in done.stdout
    assert all(line.endswith(" 192.168.2.122") for line in machine.calls("ping"))
    assert machine.calls("docker") == []


def test_check_without_an_address_takes_the_gateway(tmp_path):
    machine = Machine(tmp_path, plain=[5], marked=[5])

    assert machine.start("--check").returncode == 0
    assert machine.calls("ping")[0].endswith(" 192.168.2.1")

    (tmp_path / "gateway").unlink()
    assert machine.start("--check").returncode == 2


def test_script_asks_for_no_password():
    code = "\n".join(
        line for line in SCRIPT.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")
    )
    for forbidden in ("sudo", "--privileged", "connection modify"):
        assert forbidden not in code, forbidden


def test_bash_syntax_and_shellcheck_are_clean():
    assert subprocess.run(["bash", "-n", str(SCRIPT)], capture_output=True, text=True, timeout=10).returncode == 0
    shellcheck = shutil.which("shellcheck")
    if shellcheck is None:
        pytest.skip("shellcheck не установлен")
    done = subprocess.run([shellcheck, str(SCRIPT)], capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stdout + done.stderr

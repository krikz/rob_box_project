"""scripts/diagnostics/wifi_keepawake.sh: радио Wi-Fi не засыпает, пока скрипт шлёт ping шлюзу (#5554).

Скрипт идёт по-настоящему, через bash. ``nmcli``, ``ip``, ``ping`` и ``sleep`` подменены в PATH и пишут свои
аргументы в журнал: сеть и NetworkManager тесту не нужны, ждать настоящие паузы — тоже.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "diagnostics" / "wifi_keepawake.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

WIFI_CONNECTED = (
    "lo:loopback:connected (externally)\nwlp2s0:wifi:disconnected\nwlp59s0:wifi:connected\neth0:ethernet:connected\n"
)
# ``ip`` отвечает по устройству из своих аргументов; шлюз берёт из файла, чтобы тест мог сменить его между кругами.
FAKES = {
    "nmcli": '#!/bin/bash\necho "nmcli $*" >> "$FAKE_LOG"\ncat "$FAKE_DIR/nmcli.out"\n',
    "ip": (
        '#!/bin/bash\necho "ip $*" >> "$FAKE_LOG"\n'
        'gateway="$(cat "$FAKE_DIR/gateway.$6" 2>/dev/null)"\n'
        '[ -n "$gateway" ] && echo "default via $gateway proto dhcp metric 600"\n'
        "exit 0\n"
    ),
    "ping": (
        '#!/bin/bash\necho "ping $*" >> "$FAKE_LOG"\n'
        '[ -f "$FAKE_DIR/gateway.next" ] && mv "$FAKE_DIR/gateway.next" "$FAKE_DIR/gateway.wlp59s0"\n'
        "exit 0\n"
    ),
    "sleep": '#!/bin/bash\necho "sleep $*" >> "$FAKE_LOG"\n',
}


class Machine:
    def __init__(self, tmp_path: Path, devices: str = WIFI_CONNECTED, gateway: str | None = "192.168.2.1") -> None:
        self.dir = tmp_path
        self.log = tmp_path / "calls.log"
        self.log.write_text("", encoding="utf-8")
        (tmp_path / "nmcli.out").write_text(devices, encoding="utf-8")
        if gateway:
            (tmp_path / "gateway.wlp59s0").write_text(gateway, encoding="utf-8")
        bin_dir = tmp_path / "bin"
        bin_dir.mkdir()
        for name, text in FAKES.items():
            (bin_dir / name).write_text(text, encoding="utf-8")
            (bin_dir / name).chmod(0o755)
        self.path = f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}"

    def run(self, rounds: int = 1, **env: str) -> list[str]:
        full_env = {
            **os.environ,
            "PATH": self.path,
            "FAKE_LOG": str(self.log),
            "FAKE_DIR": str(self.dir),
            "KEEPAWAKE_ROUNDS": str(rounds),
            **env,
        }
        done = subprocess.run(["bash", str(SCRIPT)], env=full_env, capture_output=True, text=True, timeout=30)
        assert done.returncode == 0, done.stderr
        assert done.stdout == "" and done.stderr == "", "служба молчит: её журнал не растёт"
        return self.log.read_text(encoding="utf-8").splitlines()

    def calls(self, lines: list[str], prefix: str) -> list[str]:
        return [line for line in lines if line.startswith(prefix)]


def test_connected_wifi_gets_twenty_pings_a_second_to_its_gateway(tmp_path):
    """Замер 12.12.2026: с ping 20 раз в секунду ответ машины — 4 мс в среднем, без него — 27,6 мс."""
    machine = Machine(tmp_path)

    lines = machine.run()

    assert machine.calls(lines, "ping") == ["ping -i 0.05 -q -w 3600 192.168.2.1"]
    assert "ip -4 route show default dev wlp59s0" in lines, "шлюз — у подключённого устройства, не у первого в списке"


@pytest.mark.parametrize(
    "devices, gateway",
    [
        ("lo:loopback:connected (externally)\neth0:ethernet:connected\n", "192.168.2.1"),
        ("wlp59s0:wifi:disconnected\neth0:ethernet:connected\n", "192.168.2.1"),
        (WIFI_CONNECTED, None),
        ("", None),
    ],
    ids=["wired-only", "wifi-disconnected", "wifi-without-default-route", "no-network-manager"],
)
def test_machine_without_wifi_gateway_sends_nothing_and_waits(tmp_path, devices, gateway):
    """Машину перевели на провод или Wi-Fi выключен: скрипт ждёт и не шлёт ничего."""
    machine = Machine(tmp_path, devices, gateway)

    lines = machine.run(rounds=2)

    assert machine.calls(lines, "ping") == []
    assert machine.calls(lines, "sleep") == ["sleep 30", "sleep 30"]


def test_gateway_is_looked_up_again_on_every_round(tmp_path):
    """Машину могли перевести в другую сеть: шлюз ищется заново после каждого часа работы ping."""
    machine = Machine(tmp_path, gateway="192.168.2.1")
    (tmp_path / "gateway.next").write_text("10.0.0.1", encoding="utf-8")

    lines = machine.run(rounds=2)

    assert machine.calls(lines, "ping") == [
        "ping -i 0.05 -q -w 3600 192.168.2.1",
        "ping -i 0.05 -q -w 3600 10.0.0.1",
    ]


def test_interval_and_span_are_settings(tmp_path):
    machine = Machine(tmp_path)

    lines = machine.run(KEEPAWAKE_INTERVAL="0.2", KEEPAWAKE_SPAN="60", KEEPAWAKE_IDLE="5")

    assert machine.calls(lines, "ping") == ["ping -i 0.2 -q -w 60 192.168.2.1"]


def test_script_changes_no_settings_and_needs_no_root():
    """Это обход без прав: энергосбережение выключает владелец машины, а не скрипт."""
    code = [
        line
        for line in SCRIPT.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    joined = "\n".join(code)
    for forbidden in ("sudo", "connection modify", "connection up", "iw dev", "rfkill"):
        assert forbidden not in joined, forbidden


def test_bash_syntax_and_shellcheck_are_clean():
    assert subprocess.run(["bash", "-n", str(SCRIPT)], capture_output=True, text=True, timeout=10).returncode == 0
    shellcheck = shutil.which("shellcheck")
    if shellcheck is None:
        pytest.skip("shellcheck не установлен")
    done = subprocess.run([shellcheck, str(SCRIPT)], capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stdout + done.stderr

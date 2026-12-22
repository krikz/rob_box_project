"""Слепок платы ``scripts/monitoring/board_snapshot.sh`` и runbook, по которому его читают.

На плату скрипт уходит по ssh через stdin, поэтому и здесь он запускается как ``bash -s``. В PATH — подставные
команды платы и несколько настоящих утилит; всё, чего нет в этом каталоге, для скрипта на «плате» отсутствует.
"""

from __future__ import annotations

import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts/monitoring/board_snapshot.sh"
RUNBOOK = ROOT / "docs/runbooks/board-not-responding.md"
NETWORK = ROOT / "docs/architecture/NETWORK_TOPOLOGY.md"
SCRAPE_TARGETS = ROOT / "docker/monitoring/config/targets/port-forward/robot.yml"

#: Настоящие утилиты, которыми пользуется сам скрипт.
REAL = ("bash", "cat", "date", "grep", "head", "sed", "sleep", "tail", "timeout", "tr", "uname")

#: Что отвечают команды здоровой Vision Pi. Ключ — команда, значение — тело подставного скрипта.
HEALTHY = {
    "hostname": "echo vision",
    "uptime": "echo 'up 3 days'",
    "ip": """case "$*" in
        *addr*) printf 'eth0 UP 10.1.1.11/24\\nwlan0 UP 10.1.1.21/24\\n' ;;
        *) echo 'default via 10.1.1.1 dev eth0 metric 100' ;;
    esac""",
    "ping": "exit 0",
    "networkctl": "printf '     State: routable (configured)\\n  Wi-Fi access point: ROBOT\\n    Driver: brcmfmac\\n'",
    "findmnt": "echo '/dev/mmcblk0p2 rw,noatime'",
    "df": "echo '/dev/mmcblk0p2 117G 40G 72G 36% /'",
    "free": "echo 'Mem: 7937 4900 3037'",
    "swapon": "echo '/dev/zram0 partition 4G 0B 100'",
    "docker": "printf 'zenoh-router-vision\\tUp 3 days (healthy)\\n'",
    "systemctl": "exit 0",
    "journalctl": """case "$*" in
        *--grep*) echo '-- No entries --'; exit 1 ;;
        *) echo '2026-12-22T20:00:00+0000 vision systemd[1]: строка журнала' ;;
    esac""",
}


class Board:
    """Подставная плата: каталог команд, ``/sys`` и журнал вызовов."""

    def __init__(self, tmp_path: Path) -> None:
        self.commands = tmp_path / "bin"
        self.sys = tmp_path / "sys"
        self.log = tmp_path / "calls.log"
        self.role = tmp_path / "chuangong.env"
        self.commands.mkdir()
        self.log.touch()
        self.role.write_text('CHUANGONG_NODE="vision"\n', encoding="utf-8")
        for name in REAL:
            (self.commands / name).symlink_to(shutil.which(name))
        for name, body in HEALTHY.items():
            self.command(name, body)

    def command(self, name: str, body: str) -> None:
        path = self.commands / name
        path.write_text(f'#!{shutil.which("bash")}\necho "{name} $*" >> "{self.log}"\n{body}\n', encoding="utf-8")
        path.chmod(0o755)

    def sensors(self, millidegrees: str, undervoltage: str) -> None:
        """Датчики платы; рядом — чужая термозона и чужой датчик, их скрипт брать не должен."""
        files = {
            "class/thermal/thermal_zone0/type": "gpu-thermal",
            "class/thermal/thermal_zone0/temp": "11000",
            "class/thermal/thermal_zone1/type": "cpu-thermal",
            "class/thermal/thermal_zone1/temp": millidegrees,
            "class/hwmon/hwmon0/name": "pwmfan",
            "class/hwmon/hwmon1/name": "rpi_volt",
            "class/hwmon/hwmon1/in0_lcrit_alarm": undervoltage,
        }
        for name, value in files.items():
            path = self.sys / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(value + "\n", encoding="utf-8")

    def snapshot(self, *args: str, limit: int = 20) -> subprocess.CompletedProcess:
        return subprocess.run(
            [str(self.commands / "bash"), "-s", *(["--", *args] if args else [])],
            input=SCRIPT.read_text(encoding="utf-8"),
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
            env={
                "PATH": str(self.commands),
                "LC_ALL": "C.UTF-8",
                "BOARD_SNAPSHOT_LIMIT": str(limit),
                "BOARD_SNAPSHOT_SYS": str(self.sys),
                "BOARD_ROLE_FILE": str(self.role),
            },
        )

    def calls(self, name: str) -> list[str]:
        lines = self.log.read_text(encoding="utf-8").splitlines()
        return [line for line in lines if line.split()[0] == name]


@pytest.fixture()
def board(tmp_path: Path) -> Board:
    return Board(tmp_path)


def _sections(output: str) -> list[str]:
    return re.findall(r"^== (.+) ==$", output, flags=re.MULTILINE)


def _runbook_sections() -> list[str]:
    """Первый столбец таблицы «Раздел слепка | Норма | Если не так»."""
    table = RUNBOOK.read_text(encoding="utf-8").split("| Раздел слепка |", 1)[1].split("\n\n", 1)[0]
    return [line.split("|")[1].strip() for line in table.splitlines()[2:]]


def test_healthy_board(board: Board) -> None:
    """Разделы слепка те же и в том же порядке, что в таблице runbook; у здоровой платы все команды ответили."""
    result = board.snapshot()
    assert (result.returncode, result.stderr) == (0, "")
    assert _sections(result.stdout) == _runbook_sections()
    assert "имя: vision, роль: vision" in result.stdout
    assert "записей нет" in result.stdout
    for trouble in ("нет команды", "нет ответа", "код выхода", "молчит"):
        assert trouble not in result.stdout


def test_stopped_container_is_shown(board: Board) -> None:
    """Упавший контейнер виден: без ``-a`` docker показывает только работающие."""
    board.command("docker", """[[ "$*" != *" -a "* ]] || printf 'oak-d\\tExited (137) 2 hours ago\\n'""")
    assert "oak-d\tExited (137) 2 hours ago" in board.snapshot().stdout


def test_hung_command_does_not_stop_the_snapshot(board: Board) -> None:
    """На больной карте памяти docker молчит минутами: слепок называет его и идёт до конца."""
    board.command("docker", "exec sleep 40")
    result = board.snapshot(limit=1)
    assert "нет ответа за 1 с: docker ps -a" in result.stdout
    assert _sections(result.stdout) == _runbook_sections()


def test_command_that_reads_stdin_does_not_eat_the_script(board: Board) -> None:
    board.command("docker", "cat > /dev/null; echo 'oak-d Up'")
    assert _sections(board.snapshot().stdout) == _runbook_sections()


def test_failures_are_named(board: Board) -> None:
    """Команды нет, команда отказала, датчиков нет: всё это сказано словами, а не пропуском."""
    (board.commands / "swapon").unlink()
    board.command("docker", "echo 'Cannot connect to the Docker daemon' >&2; exit 1")
    output = board.snapshot().stdout
    assert "нет команды swapon" in output
    assert "Cannot connect to the Docker daemon" in output
    assert "код выхода 1: docker ps -a" in output
    assert "температура: датчик не читается" in output
    assert "просадка питания сейчас: датчик не читается" in output


@pytest.mark.parametrize(
    ("millidegrees", "alarm", "temperature", "undervoltage"),
    [("65500", "0", "65 °C", "нет"), ("83450", "1", "83 °C", "ЕСТЬ")],
)
def test_sensors(board: Board, millidegrees: str, alarm: str, temperature: str, undervoltage: str) -> None:
    board.sensors(millidegrees, alarm)
    output = board.snapshot().stdout
    assert f"температура: {temperature}\n" in output
    assert f"просадка питания сейчас: {undervoltage}\n" in output


def test_neighbours(board: Board) -> None:
    """Соседей спрашивают по проводу, роутер — ещё и по Wi-Fi; себя плата не проверяет."""
    board.command("ping", """[[ "$*" != *10.1.1.12* ]]""")
    output = board.snapshot().stdout
    assert "Main Pi, 10.1.1.10: отвечает" in output
    assert "Sound Pi, 10.1.1.12: молчит" in output
    assert "Vision Pi, 10.1.1.11" not in output
    asked = [(call.split()[-2], call.split()[-1]) for call in board.calls("ping")]
    assert asked == [("eth0", "10.1.1.1"), ("eth0", "10.1.1.10"), ("eth0", "10.1.1.12"), ("wlan0", "10.1.1.1")]


def test_wifi(board: Board) -> None:
    """От ``networkctl`` берут состояние и точку доступа; отказ виден словами самой команды."""
    output = board.snapshot().stdout
    assert "State: routable (configured)" in output
    assert "Wi-Fi access point: ROBOT" in output
    assert "brcmfmac" not in output

    board.command("networkctl", "echo 'Interface \"wlan0\" not found.' >&2; exit 1")
    assert 'Interface "wlan0" not found.' in board.snapshot().stdout


def test_access_point_address_is_cut(board: Board) -> None:
    """По полному адресу точки доступа находят место робота, а слепки вставляют в публичные карточки."""
    board.command("networkctl", "echo '  Wi-Fi access point: ROBOT (02:00:5e:10:20:30)'")
    board.command("journalctl", "echo 'wlan0: Associated with 02:00:5E:10:20:30'")
    output = board.snapshot().stdout
    assert "    Wi-Fi access point: ROBOT (02:00:…)\n" in output
    assert "    wlan0: Associated with 02:00:…\n" in output
    assert not re.search("5e:10:20:30", output, flags=re.IGNORECASE)


def test_journal_is_asked_by_exact_unit_names(board: Board) -> None:
    """Маска в ``-u`` заставляет journalctl перебрать весь журнал: на Vision Pi он не укладывался в предел."""
    board.snapshot()
    units = [unit for call in board.calls("journalctl") for unit in re.findall(r"-u (\S+)", call)]
    assert "netplan-wpa-wlan0" in units
    assert not [unit for unit in units if set(unit) & set("*?[")]


def test_only_reads(board: Board) -> None:
    """Runbook обещает, что слепок ничего не меняет и не просит sudo."""
    board.command("sudo", "exit 0")
    board.snapshot()
    assert not board.calls("sudo")
    assert {tuple(call.split()[:2]) for call in board.calls("docker")} == {("docker", "ps")}
    assert {tuple(call.split()[:2]) for call in board.calls("systemctl")} == {("systemctl", "--failed")}
    assert {tuple(call.split()[:2]) for call in board.calls("networkctl")} == {("networkctl", "status")}
    assert {call.split()[-1] for call in board.calls("ip")} == {"show", "default"}


def test_arguments_are_refused(board: Board) -> None:
    result = board.snapshot("--remote")
    assert result.returncode == 2
    assert "без аргументов" in result.stderr
    assert not result.stdout


def test_runbook_asks_the_forwarded_ports() -> None:
    """Порты в проверке из раздела 1 — те, что пробрасывает роутер робота: ssh платы и её cAdvisor."""
    loop = re.search(r"^for board in (.+); do$", RUNBOOK.read_text(encoding="utf-8"), flags=re.MULTILINE)
    asked = [tuple(board.split()) for board in re.findall(r'"([^"]+)"', loop[1])]

    ssh = dict(re.findall(r"^\| (\w+) Pi \|.*порт (\d+) \|$", NETWORK.read_text(encoding="utf-8"), flags=re.MULTILINE))
    metrics = {
        target["labels"]["host"].removesuffix("-pi"): target["targets"][0].rsplit(":", 1)[1]
        for target in yaml.safe_load(SCRAPE_TARGETS.read_text(encoding="utf-8"))
        if target["labels"]["job"].startswith("cadvisor-")
    }
    assert asked == [(name, port, metrics[name.lower()]) for name, port in ssh.items()]

"""Порт лидара и приёмника пульта ищется по USB-номеру адаптера, а не по номеру ttyACM (#5677).

13.12.2026 в Main Pi рядом с лидаром (``ttyACM0``, адаптер ``1a86:55d4``) и приёмником пульта (``ttyACM1``,
``1a86:55d3``) воткнули плату датчиков (``2e8a:800a``). Номер ``ttyACM`` ядро выдаёт по порядку, в котором нашло
устройства: после перезагрузки драйвер лидара или узел пульта открыл бы чужой порт. А ``start_teleop.sh`` и без
третьего устройства брал «последний найденный ttyACM», если порта из конфига не было.

Здесь без робота и без Docker проверяется:

* помощник ``docker/common/scripts/usb_serial_port.py`` на подставном sysfs: три устройства в любом порядке,
  конвертер ``ttyUSB``, порт не на USB, нет устройства, два одинаковых, узла нет в ``/dev``;
* правило ``pick`` для узла, который стартует и без устройства: чужой порт не называется никогда;
* функция ``pick()`` для вызова из работающего узла (#5720): отвечает как команда ``pick``; записи sysfs без ссылки
  ``device`` (их сотни) отбрасываются до разбора пути;
* куски стартовых скриптов ``lslidar`` и ``teleop``, которые выбирают порт, — запуском в bash с тем же помощником;
* обвязка: compose задаёт USB-номера, лидар не привязан к ``/dev/ttyACM0``, порт драйверу даёт launch-файл.
"""

from __future__ import annotations

import importlib.util
import itertools
import os
import re
import shutil
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
HELPER = ROOT / "docker" / "common" / "scripts" / "usb_serial_port.py"
MAIN = ROOT / "docker" / "main"
LIDAR_SCRIPT = MAIN / "scripts" / "lslidar" / "start_lslidar.sh"
TELEOP_SCRIPT = MAIN / "scripts" / "teleop" / "start_teleop.sh"
LIDAR_LAUNCH = MAIN / "config" / "lslidar" / "lslidar_headless_launch.py"
LIDAR_PARAMS = MAIN / "config" / "lslidar" / "lsx10_custom.yaml"

_spec = importlib.util.spec_from_file_location("usb_serial_port", HELPER)
usb_serial_port = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(usb_serial_port)

BASH = shutil.which("bash")
linux_only = pytest.mark.skipif(sys.platform != "linux" or BASH is None, reason="нужны ссылки sysfs и bash")

#: Устройства Main Pi, чтение 13.12.2026 12:28Z: (VID, PID, серийный номер, разъём).
LIDAR = ("1a86", "55d4", "58EB004072", "usb2/2-1")
RECEIVER = ("1a86", "55d3", "5764045013", "usb4/4-2")
SENSOR_HUB = ("2e8a", "800a", "500315193895661C", "usb2/2-2")
LIDAR_ID = "1a86:55d4"
RECEIVER_ID = "1a86:55d3"
ABSENT = "/dev/rc_receiver_absent"


def add_tty(root: Path, name: str, device: tuple, kind: str = "acm", node: bool = True) -> None:
    """Порт ``name`` на USB-устройстве ``device`` в подставных sysfs и /dev под ``root``."""
    vendor, product, serial, port = device
    sysfs, dev = root / "sys", root / "dev"
    usb_dir = sysfs / "devices" / "platform" / port
    usb_dir.mkdir(parents=True, exist_ok=True)
    (usb_dir / "idVendor").write_text(vendor + "\n", encoding="ascii")
    (usb_dir / "idProduct").write_text(product + "\n", encoding="ascii")
    if serial:
        (usb_dir / "serial").write_text(serial + "\n", encoding="ascii")
    interface = usb_dir / f"{usb_dir.name}:1.0"
    if kind == "acm":  # CDC ACM: tty висит на интерфейсе
        tty_dir = interface / "tty" / name
        target = interface
    else:  # usb-serial (ttyUSB): между tty и интерфейсом есть устройство порта
        target = interface / name
        tty_dir = target / "tty" / name
    tty_dir.mkdir(parents=True)
    (tty_dir / "device").symlink_to(target, target_is_directory=True)
    class_dir = sysfs / "class" / "tty"
    class_dir.mkdir(parents=True, exist_ok=True)
    (class_dir / name).symlink_to(tty_dir, target_is_directory=True)
    dev.mkdir(exist_ok=True)
    if node:
        (dev / name).write_text("", encoding="ascii")


def scan(root: Path) -> list:
    return usb_serial_port.usb_ttys(root / "sys", root / "dev")


def run_helper(root: Path, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(HELPER), "--sysfs", str(root / "sys"), "--dev", str(root / "dev"), *args],
        capture_output=True,
        encoding="utf-8",
        timeout=30,
    )


# ---------------------------------------------------------------------------------------------- помощник: чтение


@linux_only
@pytest.mark.parametrize("order", list(itertools.permutations(("ttyACM0", "ttyACM1", "ttyACM2"))))
def test_port_is_found_by_adapter_in_any_order(tmp_path: Path, order: tuple) -> None:
    """Главное: какой бы номер ни получили три устройства, лидар и приёмник находятся по своим адаптерам."""
    names = dict(zip(("lidar", "receiver", "hub"), order))
    add_tty(tmp_path, names["lidar"], LIDAR)
    add_tty(tmp_path, names["receiver"], RECEIVER)
    add_tty(tmp_path, names["hub"], SENSOR_HUB)

    lidar = run_helper(tmp_path, "find", LIDAR_ID)
    receiver = run_helper(tmp_path, "find", RECEIVER_ID)

    assert (lidar.returncode, lidar.stdout.strip()) == (0, f"/dev/{names['lidar']}")
    assert (receiver.returncode, receiver.stdout.strip()) == (0, f"/dev/{names['receiver']}")


@linux_only
def test_listing_reads_ids_serials_and_sorts_naturally(tmp_path: Path) -> None:
    add_tty(tmp_path, "ttyACM10", SENSOR_HUB)
    add_tty(tmp_path, "ttyACM2", LIDAR)

    ttys = scan(tmp_path)

    assert [tty.name for tty in ttys] == ["ttyACM2", "ttyACM10"]
    assert ttys[0] == usb_serial_port.UsbTty("ttyACM2", LIDAR_ID, "58EB004072", "/dev/ttyACM2", True)
    listing = run_helper(tmp_path, "list").stdout.splitlines()
    assert listing == ["/dev/ttyACM2 1a86:55d4 58EB004072", "/dev/ttyACM10 2e8a:800a 500315193895661C"]


@linux_only
def test_usb_serial_converter_is_two_levels_below_the_device(tmp_path: Path) -> None:
    """У ttyUSB (CP210x, CH340, FTDI) между tty и USB-устройством на каталог больше, чем у ttyACM."""
    add_tty(tmp_path, "ttyUSB0", ("10C4", "EA60", "", "usb1/1-1"), kind="usb")

    ttys = scan(tmp_path)

    assert [(tty.name, tty.usb_id, tty.serial) for tty in ttys] == [("ttyUSB0", "10c4:ea60", "")]


@linux_only
def test_ports_that_are_not_on_usb_are_ignored(tmp_path: Path) -> None:
    add_tty(tmp_path, "ttyACM0", LIDAR)
    class_dir = tmp_path / "sys" / "class" / "tty"
    uart = tmp_path / "sys" / "devices" / "platform" / "serial8250"
    (uart / "tty" / "ttyS0").mkdir(parents=True)
    (uart / "tty" / "ttyS0" / "device").symlink_to(uart, target_is_directory=True)
    (class_dir / "ttyS0").symlink_to(uart / "tty" / "ttyS0", target_is_directory=True)
    (class_dir / "tty0").mkdir()  # виртуальная консоль: ссылки device нет вовсе
    (class_dir / "ttyBROKEN").mkdir()
    (class_dir / "ttyBROKEN" / "device").symlink_to(tmp_path / "нет такого", target_is_directory=True)

    assert [tty.name for tty in scan(tmp_path)] == ["ttyACM0"]


def test_no_sysfs_means_no_ports(tmp_path: Path) -> None:
    assert usb_serial_port.usb_ttys(tmp_path / "нет", tmp_path / "dev") == []


# ------------------------------------------------------------------------------------------ помощник: find и коды


@linux_only
def test_find_reports_a_missing_adapter_with_its_own_code(tmp_path: Path) -> None:
    add_tty(tmp_path, "ttyACM0", RECEIVER)
    add_tty(tmp_path, "ttyACM1", SENSOR_HUB)

    result = run_helper(tmp_path, "find", LIDAR_ID)

    assert result.returncode == usb_serial_port.EXIT_NOT_FOUND == 4  # не 1: единицей выходит упавший Python
    assert result.stdout == ""
    assert "1a86:55d4 не найден" in result.stderr and "/dev/ttyACM0 1a86:55d3" in result.stderr


@linux_only
def test_find_refuses_to_choose_between_two_equal_adapters(tmp_path: Path) -> None:
    add_tty(tmp_path, "ttyACM0", LIDAR)
    add_tty(tmp_path, "ttyACM1", ("1a86", "55d4", "AAAA000000", "usb4/4-1"))

    ambiguous = run_helper(tmp_path, "find", LIDAR_ID)
    by_serial = run_helper(tmp_path, "find", LIDAR_ID, "--serial", "AAAA000000")

    assert ambiguous.returncode == usb_serial_port.EXIT_AMBIGUOUS == 3 and ambiguous.stdout == ""
    assert "/dev/ttyACM0, /dev/ttyACM1" in ambiguous.stderr
    assert (by_serial.returncode, by_serial.stdout.strip()) == (0, "/dev/ttyACM1")


@linux_only
def test_port_without_a_node_in_dev_is_not_found(tmp_path: Path) -> None:
    """privileged-контейнер видит /dev снимком на старте: лидар, подключённый позже, есть в sysfs, а узла нет."""
    add_tty(tmp_path, "ttyACM3", LIDAR, node=False)

    result = run_helper(tmp_path, "find", LIDAR_ID)

    assert result.returncode == usb_serial_port.EXIT_NOT_FOUND
    assert "/dev/ttyACM3 1a86:55d4 s/n 58EB004072 (узла в /dev нет)" in result.stderr


@pytest.mark.parametrize("text", ["1a86", "1a86:55d", "1a86-55d4", "zzzz:55d4", ""])
def test_malformed_usb_id_is_a_usage_error(tmp_path: Path, text: str) -> None:
    with pytest.raises(ValueError):
        usb_serial_port.parse_usb_id(text)
    assert run_helper(tmp_path, "find", text).returncode == usb_serial_port.EXIT_USAGE == 2


def test_usb_id_is_case_insensitive() -> None:
    assert usb_serial_port.parse_usb_id(" 1A86:55D4 ") == LIDAR_ID


def test_wait_returns_as_soon_as_the_adapter_appears() -> None:
    lidar = usb_serial_port.UsbTty("ttyACM0", LIDAR_ID, "", "/dev/ttyACM0", True)
    snapshots = [[], [], [lidar], [lidar]]
    now = [0.0]
    scans = []

    def fake_scan() -> list:
        scans.append(now[0])
        return snapshots[min(len(scans) - 1, len(snapshots) - 1)]

    def fake_sleep(seconds: float) -> None:
        now[0] += seconds

    ttys = usb_serial_port.wait_for(fake_scan, LIDAR_ID, "", 30.0, sleep=fake_sleep, clock=lambda: now[0])

    assert ttys == [lidar] and scans == [0.0, 1.0, 2.0]


def test_wait_gives_up_at_the_deadline() -> None:
    now = [0.0]
    scans = []

    def fake_scan() -> list:
        scans.append(now[0])
        return []

    def fake_sleep(seconds: float) -> None:
        now[0] += seconds

    assert usb_serial_port.wait_for(fake_scan, LIDAR_ID, "", 3.0, sleep=fake_sleep, clock=lambda: now[0]) == []
    assert scans == [0.0, 1.0, 2.0, 3.0]


# --------------------------------------------------------------------------- помощник: pick (узел стартует всегда)


def tty(name: str, usb_id: str, serial: str = "", present: bool = True):
    return usb_serial_port.UsbTty(name, usb_id, serial, f"/dev/{name}", present)


def pick(ttys: list, fallback: str = "/dev/ttyACM1", serial: str = "") -> str:
    exists = any(item.node == fallback and item.present for item in ttys)
    return usb_serial_port.pick_port(ttys, RECEIVER_ID, serial, fallback, ABSENT, exists)[0]


def test_pick_takes_the_adapter_wherever_it_is() -> None:
    ttys = [tty("ttyACM0", LIDAR_ID), tty("ttyACM1", "2e8a:800a"), tty("ttyACM2", RECEIVER_ID)]
    assert pick(ttys) == "/dev/ttyACM2"  # порт из конфига (ttyACM1) занят платой датчиков - он не взят


def test_pick_never_hands_out_a_foreign_port_when_the_receiver_is_absent() -> None:
    """Случай из #5677: приёмника нет, а на месте порта из конфига - плата датчиков или лидар."""
    ttys = [tty("ttyACM0", LIDAR_ID), tty("ttyACM1", "2e8a:800a")]
    assert pick(ttys) == ABSENT


def test_pick_keeps_the_configured_port_when_nothing_sits_there() -> None:
    """Приёмника нет и порт из конфига свободен: узел ждёт его, как до правки (подключат - заработает)."""
    assert pick([tty("ttyACM0", LIDAR_ID)]) == "/dev/ttyACM1"


def test_pick_with_two_equal_adapters_prefers_the_configured_one() -> None:
    ttys = [tty("ttyACM1", RECEIVER_ID, "5764045013"), tty("ttyACM3", RECEIVER_ID, "BBBB000000")]
    assert pick(ttys) == "/dev/ttyACM1"
    assert pick(ttys, serial="BBBB000000") == "/dev/ttyACM3"


def test_pick_with_two_equal_adapters_and_no_configured_one_opens_neither() -> None:
    ttys = [tty("ttyACM2", RECEIVER_ID, "5764045013"), tty("ttyACM3", RECEIVER_ID, "BBBB000000")]
    assert pick(ttys) == ABSENT


@pytest.mark.parametrize("order", list(itertools.permutations(("ttyACM0", "ttyACM1", "ttyACM2"), 2)))
def test_pick_result_is_never_a_port_of_another_device(order: tuple) -> None:
    """Приёмника нет; лидар и плата датчиков - на любых двух номерах из трёх."""
    ttys = [tty(order[0], LIDAR_ID), tty(order[1], "2e8a:800a")]
    foreign = {item.node for item in ttys}
    assert pick(ttys) not in foreign


@linux_only
def test_pick_command_always_names_exactly_one_port(tmp_path: Path) -> None:
    add_tty(tmp_path, "ttyACM0", LIDAR)
    add_tty(tmp_path, "ttyACM1", SENSOR_HUB)
    arguments = ("pick", RECEIVER_ID, "--fallback", "/dev/ttyACM1", "--absent", ABSENT)

    without_receiver = run_helper(tmp_path, *arguments)
    add_tty(tmp_path, "ttyACM2", RECEIVER)
    with_receiver = run_helper(tmp_path, *arguments)

    assert (without_receiver.returncode, without_receiver.stdout.splitlines()) == (0, [ABSENT])
    assert "занят другим устройством" in without_receiver.stderr
    assert (with_receiver.returncode, with_receiver.stdout.splitlines()) == (0, ["/dev/ttyACM2"])


# ------------------------------------------------------------------- помощник: pick() из процесса узла (#5720)

RECEIVER_TWIN = ("1a86", "55d3", "BBBB000000", "usb2/2-3")
#: случай -> (устройства, порт из конфига, серийный номер)
PICK_CASES = {
    "receiver-present": ([("ttyACM0", LIDAR), ("ttyACM1", SENSOR_HUB), ("ttyACM2", RECEIVER)], "/dev/ttyACM1", ""),
    "receiver-absent-foreign-device-on-the-configured-port": (
        [("ttyACM0", LIDAR), ("ttyACM1", SENSOR_HUB)],
        "/dev/ttyACM1",
        "",
    ),
    "receiver-absent-configured-port-free": ([("ttyACM0", LIDAR)], "/dev/ttyACM1", ""),
    "two-equal-adapters-chosen-by-serial": (
        [("ttyACM1", RECEIVER), ("ttyACM3", RECEIVER_TWIN)],
        "/dev/ttyACM1",
        "BBBB000000",
    ),
    "two-equal-adapters-configured-port-among-them": (
        [("ttyACM1", RECEIVER), ("ttyACM3", RECEIVER_TWIN)],
        "/dev/ttyACM3",
        "",
    ),
    "two-equal-adapters-configured-port-elsewhere": (
        [("ttyACM1", RECEIVER), ("ttyACM3", RECEIVER_TWIN)],
        "/dev/ttyACM0",
        "",
    ),
    "no-usb-ports-at-all": ([], "/dev/ttyACM1", ""),
    "no-configured-port": ([("ttyACM0", LIDAR)], "", ""),
}


@linux_only
@pytest.mark.parametrize("case", sorted(PICK_CASES))
def test_pick_function_answers_like_the_pick_command(tmp_path: Path, case: str) -> None:
    """``pick()`` узел пульта зовёт из своего процесса: путь и пояснение обязаны совпадать с командой ``pick``."""
    devices, fallback, serial = PICK_CASES[case]
    for name, device in devices:
        add_tty(tmp_path, name, device)

    command = run_helper(tmp_path, "pick", RECEIVER_ID, "--serial", serial, "--fallback", fallback, "--absent", ABSENT)
    port, said = usb_serial_port.pick(
        RECEIVER_ID, serial=serial, fallback=fallback, absent=ABSENT, sysfs=tmp_path / "sys", dev=tmp_path / "dev"
    )

    assert command.returncode == 0, command.stderr
    assert port == command.stdout.strip()
    assert f"usb_serial_port: {said}" == command.stderr.strip()
    foreign = {f"/dev/{name}" for name, device in devices if device[:2] != RECEIVER[:2]}
    assert port not in foreign, "чужой порт не называется ни командой, ни функцией"


@linux_only
def test_pick_function_takes_the_roots_from_the_environment_like_the_command(tmp_path: Path, monkeypatch) -> None:
    add_tty(tmp_path, "ttyACM4", RECEIVER)
    monkeypatch.setenv("USB_SERIAL_SYSFS", str(tmp_path / "sys"))
    monkeypatch.setenv("USB_SERIAL_DEV", str(tmp_path / "dev"))

    port, said = usb_serial_port.pick("1A86:55D3", fallback="/dev/ttyACM1", absent=ABSENT)

    assert port == "/dev/ttyACM4"
    assert said.startswith("адаптер USB 1a86:55d3 - /dev/ttyACM4. Порты: /dev/ttyACM4 1a86:55d3")


def test_pick_function_refuses_a_malformed_usb_id(tmp_path: Path) -> None:
    with pytest.raises(ValueError):
        usb_serial_port.pick("1a86", absent=ABSENT, sysfs=tmp_path / "sys", dev=tmp_path / "dev")


@linux_only
def test_virtual_ttys_are_dropped_before_their_path_is_resolved(tmp_path: Path, monkeypatch) -> None:
    """На Main Pi в /sys/class/tty 583 записи, со ссылкой ``device`` - 3. Узел пульта читает sysfs каждые 5 с,
    пока приёмника нет: путь разбирается только у записей со ссылкой (41 мс -> 5 мс на чтение, замер 14.12.2026)."""
    add_tty(tmp_path, "ttyACM0", LIDAR)
    class_dir = tmp_path / "sys" / "class" / "tty"
    for index in range(300):
        (class_dir / f"ttyp{index}").mkdir()
    uart = tmp_path / "sys" / "devices" / "platform" / "serial8250"
    (uart / "tty" / "ttyS0").mkdir(parents=True)
    (uart / "tty" / "ttyS0" / "device").symlink_to(uart, target_is_directory=True)
    (class_dir / "ttyS0").symlink_to(uart / "tty" / "ttyS0", target_is_directory=True)
    resolved = []
    real = usb_serial_port.usb_device_dir

    def counting(tty_dir: Path, sysfs: Path = usb_serial_port.SYSFS):
        resolved.append(tty_dir.name)
        return real(tty_dir, sysfs)

    monkeypatch.setattr(usb_serial_port, "usb_device_dir", counting)

    assert [tty.name for tty in scan(tmp_path)] == ["ttyACM0"]
    assert sorted(resolved) == ["ttyACM0", "ttyS0"]


# ------------------------------------------------------------------------------------- стартовые скрипты: выбор порта


def port_block(script: Path, title: str) -> str:
    """Кусок стартового скрипта между метками ``# >>> <title>`` и ``# <<< <title>``."""
    text = script.read_text(encoding="utf-8")
    match = re.search(rf"^[ \t]*# >>> {title}[^\n]*\n(.*?)^[ \t]*# <<< {title}", text, re.S | re.M)
    assert match, f"{script.name}: нет куска «{title}» между метками"
    return textwrap.dedent(match.group(1))


def run_block(
    root: Path, block: str, result_variable: str, prelude: str = "", **env: str
) -> subprocess.CompletedProcess:
    script = f"set -e\n{prelude}\n{block}\necho \"RESULT=${{{result_variable}}}\"\n"
    ours = ("LSLIDAR_", "SBUS_", "USB_SERIAL_")
    clean = {key: value for key, value in os.environ.items() if not key.startswith(ours)}
    clean.update(
        {
            "USB_SERIAL_PORT_TOOL": str(HELPER),
            "USB_SERIAL_SYSFS": str(root / "sys"),
            "USB_SERIAL_DEV": str(root / "dev"),
            "LSLIDAR_USB_WAIT": "0",
            "SBUS_USB_WAIT": "0",
        }
    )
    clean.update(env)
    return subprocess.run([BASH, "-c", script], env=clean, capture_output=True, encoding="utf-8", timeout=60)


def result_of(run: subprocess.CompletedProcess) -> str:
    lines = [line for line in run.stdout.splitlines() if line.startswith("RESULT=")]
    assert len(lines) == 1, f"код {run.returncode}\nstdout:\n{run.stdout}\nstderr:\n{run.stderr}"
    return lines[0][len("RESULT="):]


def lidar_block(root: Path, **env: str) -> subprocess.CompletedProcess:
    return run_block(root, port_block(LIDAR_SCRIPT, "порт лидара"), "LSLIDAR_SERIAL_PORT", **env)


def teleop_block(root: Path, **env: str) -> subprocess.CompletedProcess:
    block = port_block(TELEOP_SCRIPT, "порт приёмника")
    return run_block(root, block, "SERIAL_PORT_OVERRIDE", prelude="SERIAL_PORT=/dev/ttyACM1", **env)


LIDAR_AND_HUB_NAMES = [("ttyACM0", "ttyACM2"), ("ttyACM2", "ttyACM0"), ("ttyACM1", "ttyACM0")]


@linux_only
@pytest.mark.parametrize("lidar_name,hub_name", LIDAR_AND_HUB_NAMES)
def test_lidar_script_exports_the_port_of_the_lidar_adapter(tmp_path: Path, lidar_name: str, hub_name: str) -> None:
    add_tty(tmp_path, lidar_name, LIDAR)
    add_tty(tmp_path, hub_name, SENSOR_HUB)

    run = lidar_block(tmp_path, LSLIDAR_USB_ID=LIDAR_ID)

    assert run.returncode == 0 and result_of(run) == f"/dev/{lidar_name}"


@linux_only
def test_lidar_script_does_not_start_the_driver_without_its_adapter(tmp_path: Path) -> None:
    """Плата датчиков заняла ttyACM0, лидара нет: драйвер не должен открыть её порт - скрипт выходит."""
    add_tty(tmp_path, "ttyACM0", SENSOR_HUB)

    run = lidar_block(tmp_path, LSLIDAR_USB_ID=LIDAR_ID)

    assert run.returncode == 1 and "RESULT=" not in run.stdout
    assert "драйвер не запускаю" in run.stderr


@linux_only
def test_lidar_script_does_not_choose_between_two_adapters(tmp_path: Path) -> None:
    add_tty(tmp_path, "ttyACM0", LIDAR)
    add_tty(tmp_path, "ttyACM1", ("1a86", "55d4", "AAAA000000", "usb4/4-1"))

    assert lidar_block(tmp_path, LSLIDAR_USB_ID=LIDAR_ID).returncode == 1
    by_serial = lidar_block(tmp_path, LSLIDAR_USB_ID=LIDAR_ID, LSLIDAR_USB_SERIAL="AAAA000000")
    assert result_of(by_serial) == "/dev/ttyACM1"


@linux_only
def test_lidar_script_takes_an_explicit_port_without_searching(tmp_path: Path) -> None:
    explicit = {"LSLIDAR_SERIAL_PORT": "/dev/ttyAMA3", "LSLIDAR_USB_ID": LIDAR_ID, "USB_SERIAL_PORT_TOOL": "/нет"}
    run = lidar_block(tmp_path, **explicit)
    assert run.returncode == 0 and result_of(run) == "/dev/ttyAMA3"


@linux_only
@pytest.mark.parametrize("env", [{}, {"LSLIDAR_USB_ID": LIDAR_ID, "USB_SERIAL_PORT_TOOL": "/нет/tool.py"}])
def test_lidar_script_falls_back_to_the_old_port_without_the_search(tmp_path: Path, env: dict) -> None:
    """USB-номер не задан (контейнер ещё со старым окружением) или помощника нет: порт прежний, с предупреждением."""
    run = lidar_block(tmp_path, **env)
    assert run.returncode == 0 and result_of(run) == "/dev/ttyACM0"
    assert "WARNING" in run.stderr


@linux_only
@pytest.mark.parametrize("order", list(itertools.permutations(("ttyACM0", "ttyACM1", "ttyACM2"))))
def test_teleop_script_gives_the_node_the_receiver_port(tmp_path: Path, order: tuple) -> None:
    names = dict(zip(("lidar", "receiver", "hub"), order))
    add_tty(tmp_path, names["lidar"], LIDAR)
    add_tty(tmp_path, names["receiver"], RECEIVER)
    add_tty(tmp_path, names["hub"], SENSOR_HUB)

    run = teleop_block(tmp_path, SBUS_USB_ID=RECEIVER_ID)

    assert run.returncode == 0 and result_of(run) == f"/dev/{names['receiver']}"


@linux_only
def test_teleop_script_never_gives_the_node_a_foreign_port(tmp_path: Path) -> None:
    """До правки: порта из конфига нет - брался последний ttyACM*, то есть лидар или плата датчиков."""
    add_tty(tmp_path, "ttyACM0", LIDAR)
    add_tty(tmp_path, "ttyACM1", SENSOR_HUB)

    run = teleop_block(tmp_path, SBUS_USB_ID=RECEIVER_ID)

    assert run.returncode == 0 and result_of(run) == ABSENT


@linux_only
def test_teleop_script_waits_on_the_configured_port_when_it_is_free(tmp_path: Path) -> None:
    add_tty(tmp_path, "ttyACM0", LIDAR)

    run = teleop_block(tmp_path, SBUS_USB_ID=RECEIVER_ID)

    assert run.returncode == 0 and result_of(run) == "/dev/ttyACM1"


@linux_only
@pytest.mark.parametrize(
    "env,expected",
    [
        ({}, "/dev/ttyACM1"),  # USB-номер не задан: порт из конфига
        ({"SBUS_USB_ID": RECEIVER_ID, "USB_SERIAL_PORT_TOOL": "/нет/usb_serial_port.py"}, "/dev/ttyACM1"),
        ({"SBUS_SERIAL_PORT": "/dev/ttyAMA2", "SBUS_USB_ID": RECEIVER_ID}, "/dev/ttyAMA2"),  # задан явно
    ],
)
def test_teleop_script_always_starts_the_node(tmp_path: Path, env: dict, expected: str) -> None:
    """Скрипт из-за порта не выходит: узел сам пробует открыть порт раз в 5 с (до тех пор /joystick_lock молчит)."""
    add_tty(tmp_path, "ttyACM0", LIDAR)

    run = teleop_block(tmp_path, **env)

    assert run.returncode == 0 and result_of(run) == expected


def test_teleop_script_no_longer_grabs_any_ttyacm() -> None:
    text = TELEOP_SCRIPT.read_text(encoding="utf-8")
    assert "for port in /dev/ttyACM*" not in text
    assert 'usb_serial_port.py}"' in text and " pick " in text


@linux_only
@pytest.mark.parametrize("script", [LIDAR_SCRIPT, TELEOP_SCRIPT])
def test_start_scripts_are_valid_bash(script: Path) -> None:
    check = subprocess.run([BASH, "-n", str(script)], capture_output=True, encoding="utf-8", timeout=30)
    assert check.returncode == 0, check.stderr


# ------------------------------------------------------------------------------------------------------- обвязка


def main_services() -> dict:
    return yaml.safe_load((MAIN / "docker-compose.yaml").read_text(encoding="utf-8"))["services"]


def environment(service: dict) -> dict:
    pairs = {}
    for entry in service.get("environment", []):
        if isinstance(entry, str) and "=" in entry:
            key, value = entry.split("=", 1)
            pairs[key] = value
    return pairs


def test_lidar_container_is_not_bound_to_a_tty_number() -> None:
    lidar = main_services()["lslidar"]
    assert not lidar.get("devices"), "devices: /dev/ttyACMn - без узла с таким номером контейнер не создать (#5677)"
    assert lidar.get("privileged") is True, "без devices порт лидара виден контейнеру только через privileged"
    assert environment(lidar)["LSLIDAR_USB_ID"] == "${LSLIDAR_USB_ID:-1a86:55d4}"
    assert "../common/scripts:/ros_scripts:ro" in lidar["volumes"]


def test_teleop_container_knows_the_receiver_adapter() -> None:
    teleop = main_services()["teleop"]
    assert environment(teleop)["SBUS_USB_ID"] == "${SBUS_USB_ID:-1a86:55d3}"
    assert "/dev:/dev" in teleop["volumes"], "приёмник должен быть виден под любым номером ttyACM"
    assert "../common/scripts:/ros_scripts:ro" in teleop["volumes"]


def test_lidar_port_has_one_source() -> None:
    """Порт драйверу даёт launch-файл из окружения; в yaml его нет - двум файлам параметров не о чем спорить."""
    parameters = yaml.safe_load(LIDAR_PARAMS.read_text(encoding="utf-8"))["/lslidar_driver_node"]["ros__parameters"]
    assert "serial_port_" not in parameters
    launch = LIDAR_LAUNCH.read_text(encoding="utf-8")
    assert "os.environ.get('LSLIDAR_SERIAL_PORT'" in launch
    assert "parameters=[driver_dir, {'serial_port_': serial_port}]" in launch
    assert "export LSLIDAR_SERIAL_PORT" in LIDAR_SCRIPT.read_text(encoding="utf-8")

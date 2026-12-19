"""Приёмник пульта, вынутый или вставленный на ходу (#5720): узел это замечает и замок без приёмника молчит.

Что было. ``_read_sbus_packet`` глотал любую ошибку чтения порта. Приёмник вынули - ``pyserial`` на каждом ``read``
бросает ``SerialException``, а цикл чтения шёл дальше: порт считался открытым, узел его заново не открывал, таймер
20 Гц продолжал публиковать ``/joystick_lock`` = False («свободен»). Тулы навигации видели замок, и робот по голосу
ехал без приёмника пульта. Опыт на псевдотерминале 14.12.2026: 22 877 оборотов цикла в секунду, в журнале ни строки.

Что защищает.

* Ошибка чтения порта - это обрыв: порт закрыт, ``device_connected`` снят, ``/joy`` и ``/joystick_lock`` не
  публикуются: узел не говорит «свободен» за приёмник, которого нет. Что делает с замолчавшим замком потребитель -
  его правило: тул поездки, который замка ещё не видел, отвечает «не вижу замок» (#4694), а видевший помнит
  последнее значение (``TwistMuxLocks`` в ``rob_box_mcp_tools``, опыт 14.12.2026).
* Обрыв при взведённом пульте - один стоп сразу.
* Перед каждой попыткой открыть порт узел ищет адаптер приёмника по USB-номеру тем же помощником, что и
  ``start_teleop.sh`` (#5677): приёмник, вставленный после старта или сменивший номер ``ttyACM``, находится без
  перезапуска контейнера. Чужой порт (лидар, плата датчиков) не открывается ни в одном случае.

* Помощника узел спрашивает в своём процессе (его функция ``pick()``): запуск интерпретатора на Main Pi стоит
  0,14 с процессора, функция - 5 мс (замер 14.12.2026), а приёмника у робота может не быть сутками. Отдельный
  процесс - запасной путь: помощник без ``pick()`` (чекаут старше образа) или ``pick()``, которая упала.

``rclpy`` подставной (conftest пакета). ``pyserial`` в большинстве тестов подставной; один тест идёт на настоящем
``pyserial`` и псевдотерминале. Помощник поиска порта - настоящий, на подставном sysfs.
"""

import os
import sys
import threading
import time
from pathlib import Path

import pytest

from rob_box_teleop import joystick_control_node as module
from rob_box_teleop.joystick_control_node import JoystickControlNode

ROOT = Path(__file__).resolve().parents[3]
HELPER = ROOT / "docker" / "common" / "scripts" / "usb_serial_port.py"
needs_helper = pytest.mark.skipif(
    sys.platform != "linux" or not HELPER.is_file(), reason="нужны ссылки sysfs и помощник usb_serial_port.py"
)

#: (VID, PID, серийный номер, разъём) - номера выдуманы, вид как у устройств Main Pi.
RECEIVER = ("1a86", "55d3", "RX00000001", "usb4/4-2")
LIDAR = ("1a86", "55d4", "LD00000001", "usb2/2-1")
SENSOR_HUB = ("2e8a", "800a", "SH00000001", "usb2/2-2")
RECEIVER_ID = "1a86:55d3"
ABSENT = "/dev/rc_receiver_absent"
GONE = "device reports readiness to read but returned no data (device disconnected or multiple access on port?)"

SEARCH_ENV = (
    "SBUS_USB_ID",
    "SBUS_USB_SERIAL",
    "SBUS_SERIAL_PORT",
    "SBUS_ABSENT_PORT",
    "USB_SERIAL_PORT_TOOL",
    "USB_SERIAL_SYSFS",
    "USB_SERIAL_DEV",
)


def sbus_frame(arm: bool = False) -> bytes:
    """Кадр SBUS: все каналы по центру, канал 5 (взвод) - по ``arm``."""
    channels = [992] * 16
    channels[4] = 1792 if arm else 191
    bits = 0
    for index, value in enumerate(channels):
        bits |= value << (11 * index)
    return bytes([0x0F]) + bits.to_bytes(22, "little") + bytes([0x00, 0x00])


class FakePortError(OSError):
    """Как ``serial.SerialException``: подкласс OSError."""


class FakeConnection:
    """Порт, который отдаёт кадры из списка, а потом «пропадает»: каждый ``read`` бросает ошибку порта."""

    def __init__(self, port: str, frames: list) -> None:
        self.port = port
        self.is_open = True
        self.reads = 0
        self.closed = 0
        self._frames = list(frames)

    def read(self, size: int) -> bytes:
        self.reads += 1
        if not self._frames:
            raise FakePortError(GONE)
        return self._frames.pop(0)

    def close(self) -> None:
        self.is_open = False
        self.closed += 1


class FakeSerial:
    """Вместо модуля ``serial``: порты из словаря «путь -> кадры», остальных путей нет."""

    EIGHTBITS = 8
    PARITY_EVEN = "E"
    STOPBITS_TWO = 2
    SerialException = FakePortError

    def __init__(self, ports: dict) -> None:
        self.ports = ports
        self.opened: list = []
        self.connections: list = []

    def Serial(self, port: str, **settings) -> FakeConnection:  # noqa: N802 - имя как в pyserial
        self.opened.append(port)
        if port not in self.ports:
            raise FakePortError(2, f"could not open port {port}: [Errno 2] No such file or directory: {port!r}")
        connection = FakeConnection(port, self.ports[port])
        self.connections.append(connection)
        return connection


def published(node: JoystickControlNode, topic: str) -> list:
    return [publisher.messages for name, publisher in node.publishers if name == topic][0]


def logged(node: JoystickControlNode, level: str) -> list:
    return [str(call.args[0]) for call in getattr(node.get_logger(), level).call_args_list]


@pytest.fixture
def node(node_params, monkeypatch) -> JoystickControlNode:
    """Узел без потока чтения: сеансы порта тест зовёт сам. Окружение поиска порта чистое."""
    for name in SEARCH_ENV:
        monkeypatch.delenv(name, raising=False)
    made = JoystickControlNode()
    made.serial_port = "/dev/ttyACM1"
    made.enable_voice = False
    return made


def use_ports(monkeypatch, ports: dict) -> FakeSerial:
    fake = FakeSerial(ports)
    monkeypatch.setattr(module, "serial", fake, raising=False)
    return fake


# ------------------------------------------------------------------------------------------- обрыв на ходу


def test_lost_port_ends_the_session_closes_the_port_and_is_reported(node, monkeypatch) -> None:
    fake = use_ports(monkeypatch, {"/dev/ttyACM1": [sbus_frame()]})

    node._sbus_session()

    connection = fake.connections[0]
    assert node.sbus_packet_count == 1, "кадр до обрыва прочитан"
    assert connection.reads == 2, "после первой же ошибки чтения цикл не крутится на мёртвом порту"
    assert connection.closed == 1 and node.serial_conn is None
    assert node.device_connected is False
    lost = [line for line in logged(node, "warning") if "lost" in line]
    assert len(lost) == 1 and "/dev/ttyACM1" in lost[0] and "device disconnected" in lost[0]
    assert "/joystick_lock is not published" in lost[0]


def test_without_an_open_port_neither_joy_nor_lock_is_published(node, monkeypatch) -> None:
    """Главное: без открытого порта узел замок не публикует - «свободен» за приёмник, которого нет, не звучит."""
    use_ports(monkeypatch, {"/dev/ttyACM1": [sbus_frame()]})
    node.device_connected = True
    node.last_valid_packet_time = time.monotonic()
    node.publish_joy_from_sbus()
    assert [message.data for message in published(node, "/joystick_lock")] == [False], "с приёмником замок идёт"

    node._sbus_session()  # кадр, затем приёмник пропал
    for _ in range(5):
        node.publish_joy_from_sbus()

    assert len(published(node, "/joystick_lock")) == 1, "после обрыва таймер 20 Гц замок не публикует"
    assert len(published(node, "joy")) == 1


def test_port_that_never_opened_publishes_no_lock_and_is_not_called_lost(node, monkeypatch) -> None:
    fake = use_ports(monkeypatch, {})

    node._sbus_session()
    node.publish_joy_from_sbus()

    assert fake.opened == ["/dev/ttyACM1"]
    assert node.device_connected is False and node.serial_conn is None
    assert published(node, "/joystick_lock") == []
    warnings = logged(node, "warning")
    assert len(warnings) == 1 and "Serial connection failed" in warnings[0]
    assert any("Retrying in 5 seconds" in line for line in logged(node, "info"))


def test_port_lost_while_armed_sends_one_stop_at_once(node) -> None:
    node.device_connected = True
    node.was_enabled = True
    node.sbus_channels = [1792] * 16

    assert node._drop_sbus_connection() is True

    stops = published(node, "cmd_vel_joy")
    assert len(stops) == 1 and (stops[0].linear.x, stops[0].angular.z) == (0.0, 0.0)
    assert node.was_enabled is False
    assert node.sbus_channels == [992] * 16, "последние каналы взведённого пульта не переживают обрыв"
    assert any("ARMED" in line for line in logged(node, "warning"))


def test_port_lost_while_disarmed_sends_no_velocity(node) -> None:
    node.device_connected = True

    assert node._drop_sbus_connection() is True
    assert node._drop_sbus_connection() is False, "второй раз терять нечего"

    assert published(node, "cmd_vel_joy") == []


def test_bad_frame_is_skipped_and_port_error_is_not(node) -> None:
    """Сбой разбора кадра - не обрыв: узел читает дальше. Ошибка порта доходит до цикла чтения."""

    class Garbled(FakeConnection):
        def read(self, size: int) -> bytes:
            raise ValueError("не кадр")

    node.serial_conn = Garbled("/dev/ttyACM1", [])
    assert node._read_sbus_packet() is None
    assert any("SBUS read error" in line for line in logged(node, "debug"))

    node.serial_conn = FakeConnection("/dev/ttyACM1", [])
    with pytest.raises(FakePortError):
        node._read_sbus_packet()


def test_reader_waits_between_attempts(node, monkeypatch) -> None:
    calls: list = []
    monkeypatch.setattr(node, "_sbus_session", lambda: calls.append("session"))

    def fake_sleep(seconds: float) -> None:
        calls.append(seconds)
        if len(calls) >= 6:
            raise RuntimeError("хватит")

    monkeypatch.setattr(module.time, "sleep", fake_sleep)

    with pytest.raises(RuntimeError):
        node._run_sbus_reader()

    assert calls == ["session", 5.0, "session", 5.0, "session", 5.0]


@pytest.mark.skipif(os.name != "posix", reason="нужен псевдотерминал")
def test_real_pyserial_notices_a_vanished_port(node) -> None:
    """Настоящий pyserial на псевдотерминале: закрытая ведущая сторона - пропавшее устройство."""
    pytest.importorskip("serial")
    master, slave = os.openpty()
    node.serial_port = os.ttyname(slave)
    node.serial_baudrate = 115200  # нестандартные 100000 бод псевдотерминалу не задать; на чтение скорость не влияет

    def unplug_after_one_frame() -> None:
        deadline = time.monotonic() + 5.0
        while not node.device_connected and time.monotonic() < deadline:
            time.sleep(0.01)
        os.write(master, sbus_frame())
        while node.sbus_packet_count < 1 and time.monotonic() < deadline:
            time.sleep(0.01)
        os.close(master)

    hand = threading.Thread(target=unplug_after_one_frame, daemon=True)
    started = time.monotonic()
    hand.start()
    try:
        node._sbus_session()
    finally:
        hand.join(timeout=6.0)
        os.close(slave)
    elapsed = time.monotonic() - started

    assert node.sbus_packet_count == 1
    assert elapsed < 5.0, f"сеанс должен кончиться с обрывом, шёл {elapsed:.1f} с"
    assert node.device_connected is False and node.serial_conn is None
    assert len([line for line in logged(node, "warning") if "lost" in line]) == 1
    assert len(logged(node, "debug")) == 0, "ошибка порта не уходит в debug и не повторяется"
    node.publish_joy_from_sbus()
    assert published(node, "/joystick_lock") == []


# --------------------------------------------------------------------------------- поиск порта перед попыткой


def add_tty(root: Path, name: str, device: tuple) -> None:
    """Порт ``name`` (CDC ACM) на USB-устройстве ``device`` в подставных sysfs и /dev под ``root``."""
    vendor, product, serial_number, connector = device
    usb_dir = root / "sys" / "devices" / "platform" / connector
    usb_dir.mkdir(parents=True, exist_ok=True)
    (usb_dir / "idVendor").write_text(vendor + "\n", encoding="ascii")
    (usb_dir / "idProduct").write_text(product + "\n", encoding="ascii")
    (usb_dir / "serial").write_text(serial_number + "\n", encoding="ascii")
    interface = usb_dir / f"{usb_dir.name}:1.0"
    tty_dir = interface / "tty" / name
    tty_dir.mkdir(parents=True)
    (tty_dir / "device").symlink_to(interface, target_is_directory=True)
    class_dir = root / "sys" / "class" / "tty"
    class_dir.mkdir(parents=True, exist_ok=True)
    (class_dir / name).symlink_to(tty_dir, target_is_directory=True)
    (root / "dev").mkdir(exist_ok=True)
    (root / "dev" / name).write_text("", encoding="ascii")


def remove_tty(root: Path, name: str) -> None:
    """Устройство вынули: порта нет ни в sysfs, ни в /dev."""
    (root / "sys" / "class" / "tty" / name).unlink()
    (root / "dev" / name).unlink()


@pytest.fixture
def board(tmp_path: Path, monkeypatch) -> Path:
    """Подставные sysfs и /dev; окружение как у контейнера teleop на роботе."""
    (tmp_path / "sys" / "class" / "tty").mkdir(parents=True)
    (tmp_path / "dev").mkdir()
    monkeypatch.setenv("SBUS_USB_ID", RECEIVER_ID)
    monkeypatch.setenv("USB_SERIAL_PORT_TOOL", str(HELPER))
    monkeypatch.setenv("USB_SERIAL_SYSFS", str(tmp_path / "sys"))
    monkeypatch.setenv("USB_SERIAL_DEV", str(tmp_path / "dev"))
    return tmp_path


@needs_helper
def test_receiver_plugged_in_after_the_start_is_found(node, board: Path, monkeypatch) -> None:
    """Первый случай #5720: на старте приёмника нет, узел получил путь, которого нет."""
    add_tty(board, "ttyACM0", LIDAR)
    add_tty(board, "ttyACM1", SENSOR_HUB)
    node.serial_port = ABSENT
    fake = use_ports(monkeypatch, {"/dev/ttyACM0": [], "/dev/ttyACM1": []})

    node._sbus_session()
    assert fake.opened == [ABSENT] and node.device_connected is False

    add_tty(board, "ttyACM2", RECEIVER)
    fake.ports["/dev/ttyACM2"] = [sbus_frame()]
    node._sbus_session()

    assert fake.opened == [ABSENT, "/dev/ttyACM2"]
    assert any("SBUS connected on /dev/ttyACM2" in line for line in logged(node, "info"))
    assert node.sbus_packet_count == 1


@needs_helper
def test_replugged_receiver_is_found_under_its_new_number(node, board: Path, monkeypatch) -> None:
    """Второй случай #5720: приёмник перевоткнули, прежний номер заняло другое устройство."""
    add_tty(board, "ttyACM0", LIDAR)
    add_tty(board, "ttyACM1", RECEIVER)
    fake = use_ports(monkeypatch, {"/dev/ttyACM0": [], "/dev/ttyACM1": [sbus_frame()]})

    node._sbus_session()  # открыт, кадр, обрыв
    assert fake.opened == ["/dev/ttyACM1"] and node.device_connected is False

    remove_tty(board, "ttyACM1")
    add_tty(board, "ttyACM1", SENSOR_HUB)
    add_tty(board, "ttyACM3", RECEIVER)
    fake.ports["/dev/ttyACM1"] = [sbus_frame()]  # чужое устройство на прежнем номере отвечало бы
    fake.ports["/dev/ttyACM3"] = [sbus_frame()]
    node._sbus_session()

    assert fake.opened == ["/dev/ttyACM1", "/dev/ttyACM3"], "прежний номер с чужим устройством не открыт"
    assert node.sbus_packet_count == 2


@needs_helper
def test_foreign_device_on_the_configured_port_is_never_opened(node, board: Path, monkeypatch) -> None:
    add_tty(board, "ttyACM0", LIDAR)
    add_tty(board, "ttyACM1", SENSOR_HUB)
    fake = use_ports(monkeypatch, {"/dev/ttyACM0": [sbus_frame()], "/dev/ttyACM1": [sbus_frame()]})

    for _ in range(3):
        node._sbus_session()
        node.publish_joy_from_sbus()

    assert fake.opened == [ABSENT] * 3
    assert published(node, "/joystick_lock") == []


@needs_helper
def test_search_result_is_logged_when_it_changes_not_on_every_attempt(node, board: Path, monkeypatch) -> None:
    add_tty(board, "ttyACM0", LIDAR)
    node.serial_port = ABSENT
    fake = use_ports(monkeypatch, {})

    for _ in range(3):
        node._sbus_session()
    notes = [line for line in logged(node, "info") if "SBUS port by USB adapter" in line]
    assert len(notes) == 1 and ABSENT in notes[0]

    add_tty(board, "ttyACM2", RECEIVER)
    fake.ports["/dev/ttyACM2"] = [sbus_frame()]
    node._sbus_session()
    notes = [line for line in logged(node, "info") if "SBUS port by USB adapter" in line]
    assert len(notes) == 2 and "/dev/ttyACM2" in notes[1]


@needs_helper
def test_serial_number_chooses_between_two_same_adapters(node, board: Path, monkeypatch) -> None:
    add_tty(board, "ttyACM1", ("1a86", "55d3", "RX00000002", "usb2/2-3"))
    add_tty(board, "ttyACM2", RECEIVER)
    monkeypatch.setenv("SBUS_USB_SERIAL", RECEIVER[2])
    node.serial_port = ABSENT
    fake = use_ports(monkeypatch, {"/dev/ttyACM1": [sbus_frame()], "/dev/ttyACM2": [sbus_frame()]})

    node._sbus_session()

    assert fake.opened == ["/dev/ttyACM2"]


@needs_helper
def test_two_same_adapters_without_a_serial_number_take_the_parameter_port(node, board: Path, monkeypatch) -> None:
    """Параметр ``serial_port`` - запасной для помощника: из двух одинаковых адаптеров берётся порт из конфига."""
    add_tty(board, "ttyACM1", ("1a86", "55d3", "RX00000002", "usb2/2-3"))
    add_tty(board, "ttyACM2", RECEIVER)
    node.serial_port = "/dev/ttyACM2"
    fake = use_ports(monkeypatch, {"/dev/ttyACM1": [sbus_frame()], "/dev/ttyACM2": [sbus_frame()]})

    node._sbus_session()

    assert fake.opened == ["/dev/ttyACM2"]


def test_without_usb_id_the_parameter_port_is_used_as_is(node, monkeypatch) -> None:
    monkeypatch.setenv("USB_SERIAL_PORT_TOOL", "/нет/такого/помощника.py")
    fake = use_ports(monkeypatch, {"/dev/ttyACM1": [sbus_frame()]})

    node._sbus_session()

    assert fake.opened == ["/dev/ttyACM1"]
    assert node._port_search_note == "", "без SBUS_USB_ID помощник не зовётся"
    assert node._port_helper_tool is None, "и модулем не загружается"


def forbid_new_processes(monkeypatch) -> None:
    def refuse(*arguments, **options):
        raise AssertionError(f"узел запустил процесс: {arguments}")

    monkeypatch.setattr(module.subprocess, "run", refuse)


@needs_helper
def test_port_search_stays_inside_the_node_process(node, board: Path, monkeypatch) -> None:
    """Пока приёмника нет, поиск идёт каждые 5 с: интерпретатор под него узел не запускает."""
    forbid_new_processes(monkeypatch)
    add_tty(board, "ttyACM0", LIDAR)
    add_tty(board, "ttyACM1", SENSOR_HUB)
    fake = use_ports(monkeypatch, {})

    for _ in range(3):
        node._sbus_session()
    add_tty(board, "ttyACM2", RECEIVER)
    fake.ports["/dev/ttyACM2"] = [sbus_frame()]
    node._sbus_session()

    assert fake.opened == [ABSENT, ABSENT, ABSENT, "/dev/ttyACM2"]
    assert not any("Port search" in line for line in logged(node, "warning")), "поиск в процессе узла не отказывал"
    said_once = [line for line in logged(node, "info") if "searched inside the node" in line]
    assert len(said_once) == 1 and str(HELPER) in said_once[0], "какой путь поиска работает - одной строкой в журнале"


#: случай -> (устройства, порт из параметра, серийный номер, какой порт должен быть открыт)
PROCESS_CASES = {
    "two-equal-adapters-the-parameter-port-wins": (
        [("ttyACM1", ("1a86", "55d3", "RX00000002", "usb2/2-3")), ("ttyACM2", RECEIVER)],
        "/dev/ttyACM2",
        "",
        "/dev/ttyACM2",
    ),
    "two-equal-adapters-the-serial-number-wins": (
        [("ttyACM1", ("1a86", "55d3", "RX00000002", "usb2/2-3")), ("ttyACM2", RECEIVER)],
        ABSENT,
        RECEIVER[2],
        "/dev/ttyACM2",
    ),
    "foreign-device-on-the-parameter-port": ([("ttyACM0", LIDAR), ("ttyACM1", SENSOR_HUB)], "/dev/ttyACM1", "", ABSENT),
}


@needs_helper
@pytest.mark.parametrize("case", sorted(PROCESS_CASES))
def test_helper_asked_as_a_process_gets_the_same_arguments(node, board: Path, monkeypatch, case: str) -> None:
    """Запасной путь (команда ``pick`` отдельным процессом) передаёт помощнику то же: номер, порт, серийный номер."""
    devices, parameter_port, serial_number, expected = PROCESS_CASES[case]
    for name, device in devices:
        add_tty(board, name, device)
    if serial_number:
        monkeypatch.setenv("SBUS_USB_SERIAL", serial_number)
    node.serial_port = parameter_port
    node._port_helper_tool = str(HELPER)  # функция pick() «не нашлась»: остаётся процесс
    node._port_helper_pick = None
    fake = use_ports(monkeypatch, {"/dev/ttyACM0": [], "/dev/ttyACM1": [], "/dev/ttyACM2": [sbus_frame()]})

    node._sbus_session()

    assert fake.opened == [expected]


OLD_HELPER = '''import sys

print("/dev/ttyACM7")
print("usb_serial_port: помощник из чекаута старше образа", file=sys.stderr)
'''

FALLING_HELPER = '''from pathlib import Path

CALLS = Path(__file__).with_name("pick_calls.txt")


def pick(usb_id, serial="", fallback="", absent=""):
    CALLS.write_text(str(int(CALLS.read_text()) + 1 if CALLS.exists() else 1))
    raise RuntimeError("sysfs недоступен")


if __name__ == "__main__":
    print("/dev/ttyACM8")
'''


def test_helper_without_pick_function_is_asked_as_a_process(node, tmp_path: Path, monkeypatch) -> None:
    """Чекаут старше образа: в помощнике ещё нет ``pick()`` - узел зовёт его командой, как раньше."""
    helper = tmp_path / "usb_serial_port.py"
    helper.write_text(OLD_HELPER, encoding="utf-8")
    monkeypatch.setenv("SBUS_USB_ID", RECEIVER_ID)
    monkeypatch.setenv("USB_SERIAL_PORT_TOOL", str(helper))
    fake = use_ports(monkeypatch, {"/dev/ttyACM7": [sbus_frame()]})

    node._sbus_session()

    assert fake.opened == ["/dev/ttyACM7"]
    notes = [line for line in logged(node, "info") if "SBUS port by USB adapter" in line]
    assert len(notes) == 1 and "помощник из чекаута старше образа" in notes[0]
    node._sbus_session()
    as_process = [line for line in logged(node, "warning") if "as a process" in line]
    assert len(as_process) == 1 and "has no pick()" in as_process[0], "запасной путь назван в журнале один раз"


def test_failed_pick_function_hands_the_search_over_to_the_process(node, tmp_path: Path, monkeypatch) -> None:
    helper = tmp_path / "usb_serial_port.py"
    helper.write_text(FALLING_HELPER, encoding="utf-8")
    monkeypatch.setenv("SBUS_USB_ID", RECEIVER_ID)
    monkeypatch.setenv("USB_SERIAL_PORT_TOOL", str(helper))
    fake = use_ports(monkeypatch, {})

    for _ in range(3):
        node._sbus_session()

    assert fake.opened == ["/dev/ttyACM8"] * 3
    assert (tmp_path / "pick_calls.txt").read_text() == "1", "упавшую функцию узел второй раз не зовёт"
    failed = [line for line in logged(node, "warning") if "Port search inside the node failed" in line]
    assert len(failed) == 1 and "sysfs недоступен" in failed[0]


@needs_helper
def test_explicit_port_wins_over_the_search(node, board: Path, monkeypatch) -> None:
    add_tty(board, "ttyACM2", RECEIVER)
    monkeypatch.setenv("SBUS_SERIAL_PORT", "/dev/ttyACM1")
    fake = use_ports(monkeypatch, {"/dev/ttyACM1": [sbus_frame()], "/dev/ttyACM2": [sbus_frame()]})

    node._sbus_session()

    assert fake.opened == ["/dev/ttyACM1"]


def test_missing_helper_falls_back_to_the_parameter_with_one_warning(node, monkeypatch) -> None:
    monkeypatch.setenv("SBUS_USB_ID", RECEIVER_ID)
    monkeypatch.setenv("USB_SERIAL_PORT_TOOL", "/нет/такого/помощника.py")
    fake = use_ports(monkeypatch, {})

    for _ in range(3):
        node._sbus_session()

    assert fake.opened == ["/dev/ttyACM1"] * 3
    search_warnings = [line for line in logged(node, "warning") if "Port search" in line]
    assert len(search_warnings) == 1 and "serial_port parameter /dev/ttyACM1" in search_warnings[0]
    not_loaded = [line for line in logged(node, "warning") if "did not load as a module" in line]
    assert len(not_loaded) == 1 and "as a process" in not_loaded[0]

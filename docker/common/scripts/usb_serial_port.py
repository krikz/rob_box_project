#!/usr/bin/env python3
"""usb_serial_port — последовательный порт по USB-номеру адаптера, а не по номеру ttyACM (#5677).

Номер ``/dev/ttyACMn`` ядро выдаёт по порядку, в котором нашло устройства. 13.12.2026 в Main Pi рядом с лидаром
(``ttyACM0``) и приёмником пульта (``ttyACM1``) воткнули третий USB-порт — плату датчиков. После перезагрузки номера
могли сдвинуться: драйвер лидара или узел пульта открыл бы чужое устройство. Здесь порт ищется по тому, что от
порядка не зависит, — VID:PID адаптера из sysfs (и серийному номеру, если адаптеров с одним VID:PID два).

Ни ROS, ни udev не нужны: читается ``/sys/class/tty``. sysfs виден в контейнере и без ``privileged``; сам узел
``/dev/ttyACMn`` должен быть доступен контейнеру (``privileged`` или смонтированный ``/dev``).

Использование::

    usb_serial_port.py find 1a86:55d4 --wait 30
        Ровно один порт с таким адаптером: путь в stdout, код 0. Нет такого — код 4, несколько — код 3
        (кандидаты в stderr). Для драйвера, которому без своего устройства работать незачем.

    usb_serial_port.py pick 1a86:55d3 --fallback /dev/ttyACM1 --absent /dev/rc_receiver_absent --wait 30
        Всегда один путь в stdout и код 0 — для узла, который обязан стартовать и без устройства. Чужой порт не
        называет никогда: адаптера нет, а путь ``--fallback`` занят другим устройством — печатает ``--absent``
        (пути нет: узел ждёт, а не читает чужое).

    usb_serial_port.py list
        Все последовательные USB-порты: путь, VID:PID, серийный номер.

Из Python - функция ``pick()``: тот же ответ, что команда ``pick`` без ожидания, без запуска интерпретатора. Её
зовёт узел пульта перед каждой попыткой открыть порт приёмника (#5720): запуск команды на Main Pi стоит 0,14 с
процессора, а приёмника у робота может не быть сутками.

Коды возврата: 0 — порт назван; 2 — неверные параметры; 3 — ``find`` нашёл несколько; 4 — ``find`` не нашёл.
Код 1 не занят нарочно: им Python завершает упавший скрипт, и вызывающий отличает «устройства нет» от «помощник
сломан».
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time
from pathlib import Path
from typing import Callable, List, NamedTuple, Optional, Sequence, Tuple

SYSFS = Path("/sys")
DEV = Path("/dev")

USB_ID_PATTERN = re.compile(r"^[0-9a-f]{4}:[0-9a-f]{4}$")
#: От каталога, на который указывает ``tty/<имя>/device``, до USB-устройства: у ttyACM один шаг вверх
#: (интерфейс -> устройство), у ttyUSB два (порт -> интерфейс -> устройство). Запас - на хабы драйверов.
MAX_PARENT_HOPS = 4

EXIT_FOUND = 0
EXIT_USAGE = 2
EXIT_AMBIGUOUS = 3
EXIT_NOT_FOUND = 4


class UsbTty(NamedTuple):
    """Последовательный порт на USB."""

    name: str  # ttyACM0
    usb_id: str  # 1a86:55d4, нижний регистр
    serial: str  # серийный номер адаптера, "" если его нет
    node: str  # /dev/ttyACM0
    present: bool  # узел есть в /dev: у privileged-контейнера /dev - снимок на момент старта


def parse_usb_id(text: str) -> str:
    """``1A86:55D4`` -> ``1a86:55d4``; всё остальное - ValueError."""
    usb_id = text.strip().lower()
    if not USB_ID_PATTERN.match(usb_id):
        raise ValueError(f"USB-номер {text!r}: нужен вид VID:PID, например 1a86:55d4")
    return usb_id


def _read(path: Path) -> str:
    try:
        return path.read_text(encoding="ascii", errors="replace").strip()
    except OSError:
        return ""


def _natural_key(name: str) -> List[object]:
    return [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", name)]


def usb_device_dir(tty_dir: Path, sysfs: Path = SYSFS) -> Optional[Path]:
    """Каталог USB-устройства, на котором висит порт, или None, если порт не на USB."""
    try:
        current = (tty_dir / "device").resolve(strict=True)
        root = sysfs.resolve()
    except (OSError, RuntimeError):
        return None
    for _ in range(MAX_PARENT_HOPS):
        if (current / "idVendor").is_file() and (current / "idProduct").is_file():
            return current
        if current == root or current.parent == current:
            return None
        current = current.parent
    return None


def usb_ttys(sysfs: Path = SYSFS, dev: Path = DEV) -> List[UsbTty]:
    """Все последовательные порты на USB, по возрастанию имени."""
    class_dir = sysfs / "class" / "tty"
    try:
        names = os.listdir(class_dir)
    except OSError:
        return []
    # У виртуальных tty (консоли, старые pty) ссылки device нет, а их сотни: на Main Pi 583 записи, со ссылкой - 3.
    # Их отсеивает одна проверка на запись; путь разбирается только у оставшихся. Замер на Main Pi 14.12.2026:
    # разбор всех записей - 41 мс, только записей со ссылкой - 5 мс (#5720).
    prefix = f"{class_dir}{os.sep}"
    with_device = [name for name in names if os.path.lexists(f"{prefix}{name}{os.sep}device")]
    found = []
    for entry in (class_dir / name for name in sorted(with_device, key=_natural_key)):
        device_dir = usb_device_dir(entry, sysfs)
        if device_dir is None:
            continue
        usb_id = f"{_read(device_dir / 'idVendor')}:{_read(device_dir / 'idProduct')}".lower()
        found.append(
            UsbTty(
                name=entry.name,
                usb_id=usb_id,
                serial=_read(device_dir / "serial"),
                node=f"/dev/{entry.name}",
                present=(dev / entry.name).exists(),
            )
        )
    return found


def candidates(ttys: Sequence[UsbTty], usb_id: str, serial: str = "") -> List[UsbTty]:
    """Порты с этим адаптером, узел которых контейнеру виден."""
    return [tty for tty in ttys if tty.usb_id == usb_id and tty.present and (not serial or tty.serial == serial)]


def describe(ttys: Sequence[UsbTty]) -> str:
    if not ttys:
        return "последовательных USB-портов нет"
    parts = []
    for tty in ttys:
        serial = f" s/n {tty.serial}" if tty.serial else ""
        missing = "" if tty.present else " (узла в /dev нет)"
        parts.append(f"{tty.node} {tty.usb_id}{serial}{missing}")
    return "; ".join(parts)


def pick_port(
    ttys: Sequence[UsbTty], usb_id: str, serial: str, fallback: str, absent: str, fallback_exists: bool
) -> Tuple[str, str]:
    """Порт для узла, который стартует в любом случае: (путь, пояснение). Чужой порт не возвращает."""
    found = candidates(ttys, usb_id, serial)
    if len(found) == 1:
        return found[0].node, f"адаптер USB {usb_id} - {found[0].node}"
    if len(found) > 1:
        nodes = [tty.node for tty in found]
        if fallback in nodes:
            return fallback, (
                f"адаптеров USB {usb_id} несколько ({', '.join(nodes)}): беру порт из конфига {fallback}; "
                "чтобы не гадать, задайте серийный номер нужного"
            )
        return absent, (
            f"адаптеров USB {usb_id} несколько ({', '.join(nodes)}), порта из конфига {fallback} среди них нет: "
            "не открываю ни один; задайте серийный номер нужного"
        )
    if fallback and not fallback_exists:
        return fallback, f"адаптера USB {usb_id} нет, порта из конфига {fallback} тоже нет: узел будет ждать его"
    taken = fallback or "порт из конфига"
    return absent, f"адаптера USB {usb_id} нет, а {taken} занят другим устройством: его не открываю"


def _fallback_exists(fallback: str, dev: Path) -> bool:
    """Есть ли путь из конфига. Путь вида /dev/<имя> ищется под ``dev`` (для тестов корень подменяется)."""
    if not fallback:
        return False
    path = Path(fallback)
    if path.parent == Path("/dev"):
        return (dev / path.name).exists()
    return path.exists()


def wait_for(
    scan: Callable[[], List[UsbTty]],
    usb_id: str,
    serial: str,
    wait_s: float,
    sleep: Callable[[float], None] = time.sleep,
    clock: Callable[[], float] = time.monotonic,
) -> List[UsbTty]:
    """Последний снимок портов: сразу, как появился хотя бы один кандидат, иначе - по истечении срока."""
    deadline = clock() + max(0.0, wait_s)
    while True:
        ttys = scan()
        if candidates(ttys, usb_id, serial) or clock() >= deadline:
            return ttys
        sleep(1.0)


def pick(
    usb_id: str,
    serial: str = "",
    fallback: str = "",
    absent: str = "",
    sysfs: Optional[Path] = None,
    dev: Optional[Path] = None,
) -> Tuple[str, str]:
    """То же, что команда ``pick`` без ожидания: (путь, пояснение со списком портов). Чужой порт не возвращает.

    Для вызова из работающего узла (#5720). Корни sysfs и /dev по умолчанию - как у команды: окружение
    ``USB_SERIAL_SYSFS`` и ``USB_SERIAL_DEV``, иначе ``/sys`` и ``/dev``. Неверный USB-номер - ValueError.
    """
    sysfs = Path(sysfs if sysfs is not None else os.environ.get("USB_SERIAL_SYSFS", SYSFS))
    dev = Path(dev if dev is not None else os.environ.get("USB_SERIAL_DEV", DEV))
    ttys = usb_ttys(sysfs, dev)
    port, reason = pick_port(ttys, parse_usb_id(usb_id), serial, fallback, absent, _fallback_exists(fallback, dev))
    return port, f"{reason}. Порты: {describe(ttys)}"


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Последовательный порт по USB-номеру адаптера (VID:PID)")
    # Корни подменяются только в тестах: параметром или, когда помощника зовёт стартовый скрипт, окружением.
    parser.add_argument("--sysfs", type=Path, default=Path(os.environ.get("USB_SERIAL_SYSFS", SYSFS)))
    parser.add_argument("--dev", type=Path, default=Path(os.environ.get("USB_SERIAL_DEV", DEV)))
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("find", "pick"):
        command = commands.add_parser(name)
        command.add_argument("usb_id", help="VID:PID адаптера, например 1a86:55d4")
        command.add_argument("--serial", default="", help="серийный номер адаптера, если таких VID:PID несколько")
        command.add_argument("--wait", type=float, default=0.0, help="сколько секунд ждать появления адаптера")
        if name == "pick":
            command.add_argument("--fallback", default="", help="порт из конфига")
            command.add_argument(
                "--absent", required=True, help="путь, которого нет: его получит узел вместо чужого порта"
            )
    commands.add_parser("list")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    arguments = _parser().parse_args(argv)

    def scan() -> List[UsbTty]:
        return usb_ttys(arguments.sysfs, arguments.dev)

    if arguments.command == "list":
        for tty in scan():
            print(f"{tty.node} {tty.usb_id} {tty.serial or '-'}" + ("" if tty.present else " (узла в /dev нет)"))
        return EXIT_FOUND
    try:
        usb_id = parse_usb_id(arguments.usb_id)
    except ValueError as error:
        print(f"usb_serial_port: {error}", file=sys.stderr)
        return EXIT_USAGE
    ttys = wait_for(scan, usb_id, arguments.serial, arguments.wait)
    if arguments.command == "pick":
        port, reason = pick_port(
            ttys,
            usb_id,
            arguments.serial,
            arguments.fallback,
            arguments.absent,
            _fallback_exists(arguments.fallback, arguments.dev),
        )
        print(f"usb_serial_port: {reason}. Порты: {describe(ttys)}", file=sys.stderr)
        print(port)
        return EXIT_FOUND
    found = candidates(ttys, usb_id, arguments.serial)
    if len(found) == 1:
        print(found[0].node)
        return EXIT_FOUND
    wanted = f"USB {usb_id}" + (f" s/n {arguments.serial}" if arguments.serial else "")
    if not found:
        print(f"usb_serial_port: адаптер {wanted} не найден. Порты: {describe(ttys)}", file=sys.stderr)
        return EXIT_NOT_FOUND
    print(
        f"usb_serial_port: адаптеров {wanted} несколько ({', '.join(tty.node for tty in found)}): "
        f"задайте серийный номер нужного. Порты: {describe(ttys)}",
        file=sys.stderr,
    )
    return EXIT_AMBIGUOUS


if __name__ == "__main__":
    sys.exit(main())

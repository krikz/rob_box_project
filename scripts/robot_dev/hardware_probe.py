"""Снимок железа одной платы робота в JSON. Присылает и запускает его ``hardware_check.py``: ssh, ``python3 -``.

Только стандартная библиотека и только чтение: sysfs, агент здоровья платы и шина CAN на слух - в неё ничего не шлёт.
"""

import glob
import json
import os
import shutil
import socket
import struct
import subprocess
import time
import urllib.request

AGENT = "http://127.0.0.1:9108/containers"
CAN = "can0"
CAN_FRAME = struct.Struct("=IB3x8s")
CAN_EFF_FLAG = 0x80000000
CAN_EFF_MASK = 0x1FFFFFFF
#: Кадры состояния VESC: обороты и ток мотора; температура; напряжение питания.
STATUS_1, STATUS_4, STATUS_5 = 9, 16, 27
LISTEN_S = 1.2


def read(path):
    """Файл sysfs одной строкой; нет файла - пусто."""
    try:
        with open(path, encoding="utf-8", errors="replace") as source:
            return source.read().strip("\x00\n ")
    except OSError:
        return ""


def usb_devices(root="/sys/bus/usb/devices"):
    """Что воткнуто в USB: «изготовитель:изделие», без корневых хабов самой платы."""
    found = []
    for folder in sorted(glob.glob(os.path.join(root, "*"))):
        vendor = read(os.path.join(folder, "idVendor"))
        if vendor and vendor != "1d6b":
            found.append(f"{vendor}:{read(os.path.join(folder, 'idProduct'))}")
    return found


def pci_devices(root="/sys/bus/pci/devices"):
    """Платы на PCIe: «изготовитель:изделие»."""
    return [
        f"{read(os.path.join(folder, 'vendor'))[2:]}:{read(os.path.join(folder, 'device'))[2:]}"
        for folder in sorted(glob.glob(os.path.join(root, "*")))
    ]


def run(*command, seconds=8):
    """Вывод программы; нет её или не ответила - пусто."""
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=seconds)
    except (OSError, subprocess.TimeoutExpired):
        return ""
    return done.stdout + done.stderr


def supply_volts():
    """5 В на входе платы. На Main ``vcgencmd`` не работает: в ядре нет ``/dev/vcio``."""
    for word in run("vcgencmd", "pmic_read_adc", "EXT5V_V").split():
        if word.startswith("volt") and word.endswith("V") and "=" in word:
            return round(float(word.partition("=")[2][:-1]), 2)
    return None


def decode(ident, data):
    """Кадр VESC -> (номер на шине, что в нём сказано); чужой кадр - None."""
    ident &= CAN_EFF_MASK
    kind, number = ident >> 8, ident & 0xFF
    if kind == STATUS_1 and len(data) >= 4:
        return number, {"erpm": struct.unpack_from(">i", data)[0]}
    if kind == STATUS_4 and len(data) >= 2:
        return number, {"fet_c": struct.unpack_from(">h", data)[0] / 10.0}
    if kind == STATUS_5 and len(data) >= 6:
        return number, {"volts": struct.unpack_from(">h", data, 4)[0] / 10.0}
    return None


def controllers(interface=CAN, seconds=LISTEN_S):
    """Послушать шину: {номер регулятора: его последние обороты, температура и напряжение}."""
    found = {}
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.bind((interface,))
        bus.settimeout(0.3)
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            try:
                ident, length, data = CAN_FRAME.unpack(bus.recv(CAN_FRAME.size))
            except socket.timeout:
                continue
            entry = decode(ident, data[:length]) if ident & CAN_EFF_FLAG else None
            if entry is not None:
                found.setdefault(entry[0], {}).update(entry[1])
    return found


def can_bus(interface=CAN):
    """Состояние шины и регуляторы на ней; шины на плате нет - None."""
    links = run("ip", "-json", "-details", "link", "show", interface)
    if not links.startswith("["):
        return None
    details = json.loads(links)[0].get("linkinfo", {}).get("info_data", {})
    bus = {
        "state": details.get("state", ""),
        "bitrate": details.get("bittiming", {}).get("bitrate", 0),
    }
    try:
        bus["controllers"] = controllers(interface)
    except OSError as error:
        bus["error"] = str(error)
    return bus


def hub_words():
    """Что мост платы датчиков записал о ней в журнал: последние строки."""
    lines = run("docker", "logs", "--tail", "3000", "sensor-bridge").splitlines()
    marks = ("sensor hub", "emergency stop", "hazard:", "floor rangefinders")
    return [
        line.partition("]: ")[2] or line
        for line in lines
        if any(mark in line for mark in marks)
    ][-12:]


def agent(url=AGENT):
    """Снимок агента здоровья: температура, вентилятор, просадка питания, контейнеры."""
    try:
        with urllib.request.urlopen(url, timeout=6) as answer:
            return json.load(answer)
    except (OSError, ValueError) as error:
        return {"error": str(error)}


def snapshot():
    """Всё о плате одним словарём."""
    disk = shutil.disk_usage("/")
    has_hub = os.path.exists("/dev/sensor_hub")
    return {
        "model": read("/proc/device-tree/model"),
        "health": agent(),
        "supply_v": supply_volts(),
        "disk_free_gb": round(disk.free / 1e9, 1),
        "disk_used": round(disk.used / disk.total, 3),
        "clock_synced": run(
            "timedatectl", "show", "-p", "NTPSynchronized", "--value"
        ).strip()
        == "yes",
        "wire_mbps": int(read("/sys/class/net/eth0/speed") or 0),
        "usb": usb_devices(),
        "pci": pci_devices(),
        "lamp_line": os.path.exists("/dev/spidev0.0"),
        "sensor_hub": has_hub,
        "hub_words": hub_words() if has_hub else [],
        "can": can_bus(),
    }


if __name__ == "__main__":
    print(json.dumps(snapshot()))

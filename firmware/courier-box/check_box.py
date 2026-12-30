#!/usr/bin/env python3
"""Прошивка ящика в эмуляторе чипа: весы, щелчок замка, тревога, память после отключения.

Собрать и проверить, нужны docker и QEMU от Espressif (qemu-system-xtensa)::

    docker run --rm -v "$PWD:/config" ghcr.io/esphome/esphome compile emulator.yaml
    python3 check_box.py .esphome/build/robbox-box-emu/build/firmware.factory.bin

Чип, сеть, страница и память - настоящие, прошивка та же. Датчиков, замка и ленты нет: вместо них числа, которые двигает эта проверка.
"""

import re
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import requests
from requests.auth import HTTPDigestAuth

PORT = 8088
FLASH_BYTES = 4 * 1024 * 1024
BOOT_S = 120.0
SIGN = HTTPDigestAuth("robot", "emulator")


class Box:
    """Ящик в эмуляторе: одно включение. Флеш остаётся в файле, как у платы, которую выключили и включили."""

    def __init__(self, flash):
        self.lines = []
        self._qemu = subprocess.Popen(
            [
                "qemu-system-xtensa", "-nographic", "-machine", "esp32",
                "-drive", f"file={flash},if=mtd,format=raw",
                "-global", "driver=timer.esp32.timg,property=wdt_disable,value=true",
                "-nic", f"user,model=open_eth,hostfwd=tcp:127.0.0.1:{PORT}-:80",
            ],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
        )
        threading.Thread(target=self._read, daemon=True).start()
        until = time.monotonic() + BOOT_S
        while time.monotonic() < until:
            try:
                if requests.get(self.url("binary_sensor/closed"), auth=SIGN, timeout=2).ok:
                    return
            except requests.RequestException:
                time.sleep(0.5)
        self.off()
        raise SystemExit("ящик не ответил за две минуты:\n" + "\n".join(self.lines[-40:]))

    def _read(self):
        for line in self._qemu.stdout:
            self.lines.append(re.sub(r"\x1b\[[0-9;]*m", "", line).rstrip())

    def url(self, path):
        return f"http://127.0.0.1:{PORT}/{path}"

    def ask(self, path):
        answer = requests.get(self.url(path), auth=SIGN, timeout=5)
        answer.raise_for_status()
        return answer.json()

    def tell(self, path, **values):
        requests.post(self.url(path), params=values, auth=SIGN, timeout=5, data=b"").raise_for_status()

    def raw(self, value):
        """Столько показывает датчик; весы успевают пересчитать."""
        self.tell("number/fake raw/set", value=value)
        time.sleep(1.5)

    def weight(self):
        return self.ask("sensor/weight")["value"]

    def said(self, words):
        return [line for line in self.lines if words in line]

    def off(self):
        self._qemu.kill()
        self._qemu.wait()


CHECKS = []


def check(function):
    CHECKS.append(function)
    return function


@check
def it_wants_the_password(box):
    assert requests.get(box.url("sensor/weight"), timeout=5).status_code == 401
    assert requests.post(box.url("button/open/press"), data=b"", timeout=5).status_code == 401
    assert not box.said("замок: открыт")


@check
def the_scale_learns_from_an_empty_tray_and_a_known_weight(box):
    box.raw(-84000)
    box.tell("button/tare/press")
    box.raw(-84000)
    assert abs(box.weight()) < 1
    box.raw(-84000 + 500 * 37)
    box.tell("number/known weight/set", value=500)
    time.sleep(1.0)
    assert abs(box.weight() - 500) < 1
    box.raw(-84000 + 240 * 37)
    assert abs(box.weight() - 240) < 1


@check
def a_known_weight_that_did_not_move_the_sensor_is_refused(box):
    before = box.weight()
    box.raw(-84000)
    box.tell("number/known weight/set", value=500)
    time.sleep(1.0)
    assert box.said("Датчик не сдвинулся")
    box.raw(-84000 + 240 * 37)
    assert abs(box.weight() - before) < 1


@check
def the_lock_clicks_once_for_half_a_second(box):
    box.tell("button/open/press")
    box.tell("button/open/press")
    time.sleep(1.5)
    assert len(box.said("ток замка: есть")) == 1, "второе нажатие, пока замок остывает, не щёлкает"
    times = [re.search(r"(\d\d):(\d\d):(\d\d)\.(\d+)", line) for line in box.said("замок: ")]
    if all(times):
        opened, closed = (int(m[1]) * 3600 + int(m[2]) * 60 + int(m[3]) + float("0." + m[4]) for m in times[-2:])
        assert 0.4 < closed - opened < 0.7
    assert box.lines.index(box.said("ток замка: нет")[-1]) > box.lines.index(box.said("ток замка: есть")[-1])
    time.sleep(2.0)


@check
def a_jammed_lock_is_told_and_the_alarm_stays_armed(box):
    box.tell("select/mood/set", option="carry")
    box.tell("button/open/press")
    time.sleep(3.5)
    assert box.said("а крышка не вышла")
    box.tell("switch/fake lid/turn_off")
    time.sleep(1.0)
    assert box.ask("select/mood")["value"] == "alarm"
    box.tell("switch/fake lid/turn_on")
    time.sleep(1.0)


@check
def the_lid_opened_by_the_robot_raises_no_alarm(box):
    box.tell("select/mood/set", option="take")
    box.tell("button/open/press")
    box.tell("switch/fake lid/turn_off")
    time.sleep(1.0)
    assert box.ask("binary_sensor/closed")["value"] is False
    assert box.ask("select/mood")["value"] == "take"
    box.tell("switch/fake lid/turn_on")
    time.sleep(1.0)
    assert box.ask("binary_sensor/closed")["value"] is True


@check
def the_lid_forced_open_is_an_alarm(box):
    box.tell("select/mood/set", option="carry")
    box.tell("switch/fake lid/turn_off")
    time.sleep(1.0)
    assert box.ask("select/mood")["value"] == "alarm" and box.said("крышку подняли без команды")
    box.tell("switch/fake lid/turn_on")
    box.tell("select/mood/set", option="wait")


def main():
    factory = Path(sys.argv[1]).read_bytes()
    with tempfile.TemporaryDirectory() as folder:
        flash = Path(folder) / "flash.bin"
        flash.write_bytes(factory + b"\xff" * (FLASH_BYTES - len(factory)))
        box, failed = Box(flash), 0
        for one in CHECKS:
            try:
                one(box)
                print("прошло", one.__name__, flush=True)
            except Exception as problem:  # noqa: BLE001 - дальше остальные проверки
                failed += 1
                print("НЕ ПРОШЛО", one.__name__, repr(problem)[:300], flush=True)
        weight = box.weight()
        box.off()
        box = Box(flash)
        box.raw(-84000 + 240 * 37)
        kept = abs(box.weight() - weight) < 1
        print("прошло" if kept else "НЕ ПРОШЛО", "the_scale_is_remembered_without_power", flush=True)
        failed += not kept
        if failed:
            print("\n".join(box.lines[-60:]))
        box.off()
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Проверка железа робота одной командой: что должно быть и что есть сейчас. Только чтение.

С ПК площадки, нужен ssh-ключ к платам::

    python scripts/robot_dev/hardware_check.py                        # весь робот
    python scripts/robot_dev/hardware_check.py --only boards devices  # часть: после каждого шага сборки своя
    python scripts/robot_dev/hardware_check.py --hub                  # с платой датчиков, на нынешнем роботе её нет

Части: ``boards`` - питание, температура, вентилятор, сеть, часы, карта памяти, контейнеры; ``devices`` - USB,
ускоритель, линия ламп, плата датчиков; ``motors`` - шина CAN и четыре регулятора. Колёс проверка не крутит, звука не
подаёт: чего она не видит, перечислено в конце - посмотреть и послушать самому.

Код выхода: 0 - всё в норме, 1 - что-то не так. Адреса плат и опции ssh - переменные ``DEPLOY_GATE_SSH_*``, как у
соседнего ``deploy_gate.py``. Снимок с платы делает ``hardware_probe.py``: он уходит туда по ssh и ничего не оставляет.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import deploy_gate as gate  # noqa: E402

PROBE = Path(__file__).with_name("hardware_probe.py")
SECTIONS = ("boards", "devices", "motors")
ROLES = {"main": "Main", "vision": "Vision", "sound": "Sound"}
#: Плата троттлит с 85 градусов; рабочие температуры - docs/architecture/HARDWARE.md, раздел 2.
BOARD_TEMP_C = 80.0
#: У Sound Pi свой вентилятор на плате PoE, его оборотов не видно.
WITH_FAN = ("main", "vision")
FAN_RPM = 1000
SUPPLY_V = (4.75, 5.25)
DISK_USED = 0.90
#: USB: что это и где искать, если пропало (HARDWARE.md, раздел 3).
USB = {
    "main": {
        "1a86:55d4": ("лидар", "чёрный кабель, USB Main Pi"),
        "1a86:55d3": ("приёмник пульта", "USB Main Pi"),
    },
    "vision": {
        "03e7:f63b": ("камера OAK-D", "белый кабель, USB Vision Pi"),
        "32e4:9310": ("потолочная камера", "чёрный кабель, USB Vision Pi"),
    },
    "sound": {"2886:0018": ("микрофоны ReSpeaker", "серый кабель, USB Sound Pi")},
}
HAILO = "1e60:2864"
CAN_BITRATE = 500_000
#: Регуляторы на шине: rob_box_ros2_control.xacro.
WHEELS = {
    49: "левое переднее",
    94: "правое переднее",
    81: "левое заднее",
    124: "правое заднее",
}
#: Батарея 10S. Ниже 33 В она почти пуста, выше 42 В не бывает; 0,5 В сверху - разброс датчиков VESC.
BATTERY_V = (33.0, 42.5)
SPREAD_V = 0.8
FET_TEMP_C = 70.0
BY_HAND = {
    "devices": (
        "лампы: рот и все четыре глаза светятся, без мёртвых точек",
        "звук: слышно из обоих динамиков",
    ),
    "motors": (
        "грибок: нажать - колёса без тока, а платы живут",
        "колёса в воздухе: каждое крутится в свою сторону",
    ),
}


@dataclass(frozen=True)
class Row:
    """Строка таблицы: что проверили, как должно быть, как сейчас и что делать, если не так."""

    what: str
    norm: str
    now: str
    good: bool
    hint: str = ""


def number(value: float, digits: int = 1) -> str:
    """Число по-русски: с запятой."""
    return f"{value:.{digits}f}".replace(".", ",")


def container_row(health: dict) -> Row:
    """Контейнеры платы, как их видит агент здоровья."""
    if "error" in health:
        return Row(
            "контейнеры",
            "все работают",
            "агент здоровья молчит",
            False,
            "docker ps на плате",
        )
    everyone = health.get("containers", [])
    bad = [
        item["name"]
        for item in everyone
        if item.get("state") != "running" or item.get("health") == "unhealthy"
    ]
    now = "не так: " + ", ".join(bad) if bad else f"{len(everyone)} из {len(everyone)}"
    return Row(
        "контейнеры",
        "все работают",
        now,
        not bad and bool(everyone),
        "docker logs <имя>",
    )


def board_rows(role: str, taken: dict) -> list[Row]:
    """Сама плата: питание, жар, вентилятор, сеть, часы, карта памяти, контейнеры."""
    board = taken["health"].get("board", {})
    rows = []
    volts = taken.get("supply_v")
    if volts is not None:
        low, high = SUPPLY_V
        rows.append(
            Row(
                "питание 5 В",
                f"{number(low, 2)}–{number(high, 2)} В",
                f"{number(volts, 2)} В",
                low <= volts <= high,
                "разъём и блок 5 В этой платы",
            )
        )
    if "under_voltage" in board:
        sagged = board["under_voltage"]
        rows.append(
            Row(
                "просадка питания",
                "нет",
                "есть" if sagged else "нет",
                not sagged,
                "провод и блок 5 В",
            )
        )
    if "temp_c" in board:
        rows.append(
            Row(
                "процессор",
                f"до {BOARD_TEMP_C:.0f} °C",
                f"{number(board['temp_c'])} °C",
                board["temp_c"] < BOARD_TEMP_C,
                "вентилятор и чем закрыт воздух",
            )
        )
    if role in WITH_FAN:
        speed = board.get("fan_rpm") or 0
        rows.append(
            Row(
                "вентилятор",
                "крутится",
                f"{speed} об/мин",
                speed >= FAN_RPM,
                "разъём вентилятора на плате",
            )
        )
    rows.append(
        Row(
            "сеть по проводу",
            "1000 Мбит/с",
            f"{taken['wire_mbps']} Мбит/с" if taken["wire_mbps"] > 0 else "нет связи",
            taken["wire_mbps"] >= 1000,
            "патч-корд и свитч: 100 вместо 1000 - плохая пара",
        )
    )
    rows.append(
        Row(
            "часы",
            "по сети",
            "по сети" if taken["clock_synced"] else "сами по себе",
            taken["clock_synced"],
            "есть ли у робота интернет",
        )
    )
    rows.append(
        Row(
            "карта памяти",
            f"занято до {DISK_USED * 100:.0f} %",
            f"{taken['disk_used'] * 100:.0f} %, свободно {taken['disk_free_gb']:.0f} ГБ",
            taken["disk_used"] < DISK_USED,
            "старые образы docker",
        )
    )
    rows.append(container_row(taken["health"]))
    return rows


def hub_rows(taken: dict) -> list[Row]:
    """Плата датчиков: видна ли и на что жалуется сама."""
    if not taken["sensor_hub"]:
        return [
            Row(
                "плата датчиков",
                "/dev/sensor_hub",
                "нет",
                False,
                "кабель USB к Sound Pi, правило udev",
            )
        ]
    words = taken["hub_words"]
    firmware = [line for line in words if line.startswith("sensor hub: firmware")]
    states = [line for line in words if line.startswith("sensor hub errors")]
    healthy = not states or states[-1].endswith("cleared")
    pressed = [line for line in words if line.startswith("emergency stop")]
    rows = [
        Row(
            "плата датчиков",
            "отвечает",
            firmware[-1].partition(": ")[2] if firmware else "молчит",
            bool(firmware),
            "docker logs sensor-bridge",
        )
    ]
    rows.append(
        Row(
            "её датчики",
            "без ошибок",
            "без ошибок" if healthy else states[-1].partition(": ")[2],
            healthy,
            "разъём датчика",
        )
    )
    if pressed:
        released = pressed[-1].endswith("released")
        rows.append(
            Row(
                "грибок",
                "отпущен",
                "отпущен" if released else "нажат",
                released,
                "повернуть и отпустить",
            )
        )
    return rows


def device_rows(role: str, taken: dict, hub: bool) -> list[Row]:
    """Что воткнуто в плату."""
    rows = [
        Row(
            name,
            f"USB {ident}",
            "есть" if ident in taken["usb"] else "нет",
            ident in taken["usb"],
            where,
        )
        for ident, (name, where) in USB[role].items()
    ]
    if role == "vision":
        there = HAILO in taken["pci"]
        rows.append(
            Row(
                "ускоритель Hailo",
                "на PCIe",
                "есть" if there else "нет",
                there,
                "шлейф между платами",
            )
        )
        rows.append(
            Row(
                "линия ламп",
                "/dev/spidev0.0",
                "есть" if taken["lamp_line"] else "нет",
                taken["lamp_line"],
                "SPI в config.txt",
            )
        )
    if role == "sound" and hub:
        rows.extend(hub_rows(taken))
    return rows


def motor_rows(taken: dict) -> list[Row]:
    """Шина CAN и четыре регулятора."""
    bus = taken["can"]
    if bus is None:
        return [Row("шина CAN", "can0", "нет", False, "плата CAN на Main Pi")]
    if "error" in bus:
        return [Row("шина CAN", "слушается", bus["error"], False, "ip link show can0")]
    state = f"{bus['state']}, {bus['bitrate'] // 1000} кбит/с"
    good = bus["state"] == "ERROR-ACTIVE" and bus["bitrate"] == CAN_BITRATE
    rows = [
        Row(
            "шина CAN",
            f"ERROR-ACTIVE, {CAN_BITRATE // 1000} кбит/с",
            state,
            good,
            "провод CAN и резисторы 120 Ом",
        )
    ]
    seen = {int(key): value for key, value in bus["controllers"].items()}
    low, high = BATTERY_V
    for can_id, wheel in WHEELS.items():
        words = seen.get(can_id)
        norm = f"{low:.0f}–{number(high)} В, до {FET_TEMP_C:.0f} °C"
        if not words:
            rows.append(
                Row(
                    f"регулятор {can_id}, {wheel}",
                    norm,
                    "молчит",
                    False,
                    "питание моторов (грибок, предохранитель), провод CAN",
                )
            )
            continue
        volts, heat = words.get("volts"), words.get("fet_c")
        now = ", ".join(
            text
            for text, value in (
                (f"{number(volts or 0)} В", volts),
                (f"{number(heat or 0)} °C", heat),
            )
            if value is not None
        )
        fits = volts is not None and low <= volts <= high
        cool = heat is None or heat < FET_TEMP_C
        rows.append(
            Row(
                f"регулятор {can_id}, {wheel}",
                norm,
                now,
                fits and cool,
                "батарея разряжена или горячо",
            )
        )
    volts = [words["volts"] for words in seen.values() if "volts" in words]
    if len(volts) == len(WHEELS):
        spread = max(volts) - min(volts)
        rows.append(
            Row(
                "разница между ними",
                f"до {number(SPREAD_V)} В",
                f"{number(spread)} В",
                spread <= SPREAD_V,
                "плохой контакт в питании одного",
            )
        )
    strangers = sorted(set(seen) - set(WHEELS))
    if strangers:
        rows.append(
            Row(
                "чужие на шине",
                "никого",
                ", ".join(map(str, strangers)),
                False,
                "номер регулятора в VESC Tool",
            )
        )
    return rows


def take(role: str) -> dict:
    """Снимок платы; не ответила - ``{"silent": почему}``."""
    code, out, err = gate.ssh(
        role, "python3 -", timeout=60, stdin_text=PROBE.read_text(encoding="utf-8")
    )
    try:
        return json.loads(out.strip().splitlines()[-1])
    except (IndexError, ValueError):
        return {"silent": (err.strip() or f"код {code}")[-160:]}


def rows_of(
    role: str, taken: dict, sections: tuple[str, ...], hub: bool
) -> list[tuple[str, Row]]:
    """Строки одной платы: (заголовок, строка)."""
    title = f"{ROLES[role]} Pi"
    if "silent" in taken:
        lost = Row(
            "плата", "отвечает", "молчит", False, f"питание, сеть; {taken['silent']}"
        )
        return [(title, lost)]
    rows = []
    if "boards" in sections:
        rows += [(title, row) for row in board_rows(role, taken)]
    if "devices" in sections:
        rows += [
            (f"{title}: что воткнуто", row) for row in device_rows(role, taken, hub)
        ]
    if "motors" in sections and role == "main":
        rows += [("Моторы", row) for row in motor_rows(taken)]
    return rows


def table(rows: list[tuple[str, Row]]) -> str:
    """Таблица для глаз."""
    wide = max(len(row.what) for _, row in rows)
    norm = max(len(row.norm) for _, row in rows)
    lines, header = [], None
    for title, row in rows:
        if title != header:
            lines += ["", title]
            header = title
        mark = "+" if row.good else "!"
        line = f"  {mark} {row.what:<{wide}}  {row.norm:<{norm}}  {row.now}"
        lines.append(
            line if row.good or not row.hint else f"{line}  <- смотреть: {row.hint}"
        )
    return "\n".join(lines[1:])


def verdict(
    rows: list[tuple[str, Row]], sections: tuple[str, ...], locked: bool
) -> tuple[str, int]:
    """Итог и код выхода."""
    bad = [f"{title}: {row.what} - {row.now}" for title, row in rows if not row.good]
    lines = []
    if locked:
        lines.append(
            "На Main стоит замок стенда HIL: моторы и часть контейнеров молчат намеренно."
        )
    if bad:
        lines.append(f"Не так {len(bad)} из {len(rows)}:")
        lines += [f"  ! {line}" for line in bad]
    else:
        lines.append(f"Всё в норме: {len(rows)} из {len(rows)}.")
    by_hand = [line for part in sections for line in BY_HAND.get(part, ())]
    if by_hand:
        lines.append("Программа этого не видит, проверить самому:")
        lines += [f"  - {line}" for line in by_hand]
    return "\n".join(lines), 1 if bad else 0


def main(argv: list[str] | None = None) -> int:
    """Снять три платы сразу, напечатать таблицу и итог."""
    sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--only",
        nargs="+",
        choices=SECTIONS,
        default=list(SECTIONS),
        help="какие части проверить",
    )
    parser.add_argument(
        "--hub", action="store_true", help="ждать плату датчиков на Sound Pi"
    )
    parser.add_argument(
        "--json", action="store_true", help="снимки плат как есть, без таблицы"
    )
    options = parser.parse_args(argv)
    sections = tuple(part for part in SECTIONS if part in options.only)
    roles = [role for role in ROLES if role == "main" or sections != ("motors",)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(roles)) as pool:
        taken = dict(zip(roles, pool.map(take, roles)))
    if options.json:
        print(json.dumps(taken, ensure_ascii=False, indent=1))
        return 0
    rows = [
        pair
        for role in roles
        for pair in rows_of(role, taken[role], sections, options.hub)
    ]
    locked = bool(taken["main"].get("health", {}).get("hil_locked"))
    text, code = verdict(rows, sections, locked)
    print(table(rows))
    print()
    print(text)
    return code


if __name__ == "__main__":
    sys.exit(main())

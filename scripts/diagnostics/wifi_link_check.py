#!/usr/bin/env python3
"""Проверка канала Wi-Fi машины перед сеансом консоли (#5554, #5579).

Запускается на той машине, чей канал проверяется (сборочная машина площадки, ноутбук оператора). Только читает:
ping шлюза и свойство LastScan у NetworkManager. Настроек не меняет, sudo не нужен.

    python3 scripts/diagnostics/wifi_link_check.py
    python3 scripts/diagnostics/wifi_link_check.py --seconds 60 --device wlp59s0 --target 192.168.2.1

Что ищет. 12.12.2026 путь консоли шлема через сборочную машину рвался каждые 15 с. На машине было открыто окно
«Настройки → Wi-Fi»: пока оно открыто, оно раз в 15 с запускает сканирование эфира. Сканирование шло 4,8 с, и в эти
секунды машина отвечала с задержкой до 120 мс и теряла пакеты; между сканированиями ответ шёл за 2 мс. Сторож
консоли ждёт 0,6 с. Все 111 медленных ответов из 949 за 48 с пришлись на три сканирования.

Что делает. Шлёт ping шлюзу 20 раз в секунду и раз в полсекунды читает у NetworkManager время последнего
сканирования. Потом сводит: сколько было сканирований и с каким периодом, сколько медленных ответов пришлось на них,
медиана и 99-й процентиль ответа, потери. Называет процессы, которые просят сканировать.

Итог — строка `wifi_link_check … verdict=PASS|FAIL` и код возврата:
    0 — сканирований не было, ответы быстрые;
    2 — эфир сканировался во время замера, либо ответы медленные, либо потери выше порога;
    3 — измерить не удалось (нет Wi-Fi под NetworkManager, нет ping, шлюз не отвечает).
"""

from __future__ import annotations

import argparse
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field

SLOW_MS = 40.0  # ответ медленнее — «медленный»: в сканирование ответы шли 40–120 мс, вне его — 2 мс
BURST_GAP_S = 0.6  # медленные ответы ближе друг к другу — один всплеск
SCAN_MARGIN_S = 0.3  # допуск на границах сканирования: опрос LastScan идёт раз в полсекунды
SCAN_LENGTH_S = 6.0  # сколько секунд перед концом сканирования считать сканированием (измерено 4,7–4,9 с)
BURSTS_SHOWN = 12  # сколько всплесков печатать построчно
PING_LINE = re.compile(r"^\[(\d+\.\d+)\] .*icmp_seq=(\d+) .*time=([\d.]+) ms")
PING_SENT = re.compile(r"^(\d+) packets transmitted, (\d+) received")
NM = "org.freedesktop.NetworkManager"
SCAN_REQUESTERS = "gnome-control-center|nm-applet|nm-connection-editor|plasma-nm|kcm_networkmanagement"


@dataclass
class Report:
    answers: int = 0
    sent: int = 0
    median_ms: float = float("nan")
    p99_ms: float = float("nan")
    max_ms: float = float("nan")
    slow: int = 0
    slow_in_scans: int = 0
    bursts: list = field(default_factory=list)  # (начало, конец, число ответов, максимум мс) — секунды от начала
    scans: list = field(default_factory=list)  # концы сканирований, секунды от начала замера
    scan_period_s: float = float("nan")
    reasons: list = field(default_factory=list)

    @property
    def lost(self) -> int:
        return max(0, self.sent - self.answers)

    @property
    def verdict(self) -> str:
        return "FAIL" if self.reasons else "PASS"


def parse_ping(text: str) -> tuple[list[tuple[float, float]], int]:
    """Ответы `ping -D`: (время стены, задержка мс) и число отправленных пакетов (0 — строки итога нет)."""
    answers, sent = [], 0
    for line in text.splitlines():
        found = PING_LINE.match(line)
        if found:
            answers.append((float(found.group(1)), float(found.group(3))))
            continue
        total = PING_SENT.match(line)
        if total:
            sent = int(total.group(1))
    return answers, sent


def parse_last_scan(text: str) -> int | None:
    """Свойство LastScan: `x 3362459692` у busctl, `variant int64 3362459692` у dbus-send. Мс с загрузки машины."""
    found = re.search(r"(?:^x|int64)\s+(-?\d+)\s*$", text.strip(), re.MULTILINE)
    return int(found.group(1)) if found else None


def find_bursts(answers: list[tuple[float, float]], start: float) -> list[tuple[float, float, int, float]]:
    bursts: list[list[float]] = []
    for moment, delay in answers:
        if delay < SLOW_MS:
            continue
        if bursts and moment - start - bursts[-1][1] < BURST_GAP_S:
            bursts[-1][1] = moment - start
            bursts[-1][2] += 1
            bursts[-1][3] = max(bursts[-1][3], delay)
        else:
            bursts.append([moment - start, moment - start, 1, delay])
    return [(first, last, int(count), peak) for first, last, count, peak in bursts]


def analyze(
    ping_text: str,
    scan_ends: list[float],
    *,
    p99_limit_ms: float = 60.0,
    loss_limit: float = 0.005,
    allowed_scans: int = 0,
) -> Report | None:
    """Свести замер. `scan_ends` — время стены концов сканирований. None — ответов нет, измерить не удалось."""
    answers, sent = parse_ping(ping_text)
    if not answers:
        return None
    start = answers[0][0]
    delays = sorted(delay for _moment, delay in answers)
    report = Report(answers=len(answers), sent=max(sent, len(answers)))
    report.median_ms = statistics.median(delays)
    report.p99_ms = delays[min(len(delays) - 1, int(0.99 * len(delays)))]
    report.max_ms = delays[-1]
    report.bursts = find_bursts(answers, start)
    report.scans = sorted(end - start for end in scan_ends if start - SCAN_MARGIN_S <= end <= answers[-1][0] + 1.0)
    if len(report.scans) >= 2:
        steps = [later - earlier for earlier, later in zip(report.scans, report.scans[1:])]
        report.scan_period_s = statistics.median(steps)
    slow = [moment - start for moment, delay in answers if delay >= SLOW_MS]
    report.slow = len(slow)
    report.slow_in_scans = sum(
        1 for moment in slow if any(end - SCAN_LENGTH_S <= moment <= end + SCAN_MARGIN_S for end in report.scans)
    )
    if len(report.scans) > allowed_scans:
        period = "" if report.scan_period_s != report.scan_period_s else f", период {report.scan_period_s:.1f} с"
        report.reasons.append(f"эфир сканировался во время замера: {len(report.scans)} раз{period}")
    if report.p99_ms > p99_limit_ms:
        report.reasons.append(f"99 % ответов медленнее {p99_limit_ms:.0f} мс: {report.p99_ms:.0f} мс")
    if report.lost / report.sent > loss_limit:
        report.reasons.append(f"потеряно {report.lost} из {report.sent}")
    return report


def render(report: Report, facts: dict[str, str]) -> str:
    lines = []
    for first, last, count, peak in report.bursts[:BURSTS_SHOWN]:
        lines.append(f"  всплеск медленных ответов: {first:6.2f}..{last:6.2f} с, ответов {count}, до {peak:.0f} мс")
    if len(report.bursts) > BURSTS_SHOWN:
        lines.append(f"  … и ещё всплесков: {len(report.bursts) - BURSTS_SHOWN}")
    for end in report.scans:
        lines.append(f"  конец сканирования эфира:  {end:6.2f} с")
    for reason in report.reasons:
        lines.append(f"  отказ: {reason}")
    if report.scans and facts.get("scan_requesters"):
        lines.append(f"  сканирование просят процессы: {facts['scan_requesters']}")
        lines.append("  окно настроек Wi-Fi или список сетей открыты — закройте их и повторите замер")
    period = "nan" if report.scan_period_s != report.scan_period_s else f"{report.scan_period_s:.1f}"
    lines.append(
        f"wifi_link_check device={facts.get('device', '?')} target={facts.get('target', '?')} "
        f"answers={report.answers} lost={report.lost} median_ms={report.median_ms:.1f} p99_ms={report.p99_ms:.1f} "
        f"max_ms={report.max_ms:.1f} slow={report.slow} slow_in_scans={report.slow_in_scans} "
        f"scans={len(report.scans)} scan_period_s={period} powersave={facts.get('powersave', 'unknown')} "
        f"verdict={report.verdict}"
    )
    return "\n".join(lines)


# ── Чтение машины ────────────────────────────────────────────────────────────────────────────────────────────────


def run(command: list[str], timeout: float = 10.0) -> str:
    """Вывод команды; пустая строка, если команды нет, она упала или не уложилась в срок."""
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL)
    except (OSError, subprocess.TimeoutExpired):
        return ""
    return done.stdout if done.returncode == 0 else ""


def wifi_device(wanted: str | None) -> tuple[str, str, str] | None:
    """(устройство, соединение, путь D-Bus) подключённого Wi-Fi под NetworkManager."""
    for line in run(["nmcli", "-t", "-f", "DEVICE,TYPE,STATE,CONNECTION,DBUS-PATH", "device"]).splitlines():
        # nmcli -t делит поля двоеточием, а двоеточие внутри значения пишет как «\:».
        parts = [part.replace("\\:", ":") for part in re.split(r"(?<!\\):", line)]
        if len(parts) != 5 or parts[1] != "wifi" or parts[2] != "connected":
            continue
        if wanted in (None, parts[0]):
            return parts[0], parts[3], parts[4]
    return None


def default_gateway(device: str) -> str | None:
    for line in run(["ip", "-4", "route", "show", "default"]).splitlines():
        words = line.split()
        if "via" in words and device in words:
            return words[words.index("via") + 1]
    return None


def powersave(connection: str) -> str:
    """Энергосбережение Wi-Fi: значение соединения, иначе общая настройка NetworkManager."""
    own = run(["nmcli", "-g", "802-11-wireless.powersave", "connection", "show", connection]).strip().split(" ")[0]
    if own in ("2", "disable"):
        return "off"
    if own in ("3", "enable"):
        return "on"
    # Порядок чтения — как у NetworkManager: позднее значение перебивает раннее.
    files = "/usr/lib/NetworkManager/conf.d/*.conf /etc/NetworkManager/NetworkManager.conf /etc/NetworkManager/conf.d/*.conf"
    conf = run(["sh", "-c", f"cat {files} 2>/dev/null; true"])
    values = re.findall(r"(?m)^\s*wifi\.powersave\s*=\s*(\d)", conf)
    return {"2": "off", "3": "on"}.get(values[-1], "unknown") if values else "unknown"


def last_scan(path: str) -> int | None:
    interface = f"{NM}.Device.Wireless"
    if shutil.which("busctl"):
        value = parse_last_scan(run(["busctl", "--system", "get-property", NM, path, interface, "LastScan"], 3.0))
        if value is not None:
            return value
    get = ["org.freedesktop.DBus.Properties.Get", f"string:{interface}", "string:LastScan"]
    return parse_last_scan(run(["dbus-send", "--system", "--print-reply", f"--dest={NM}", path, *get], 3.0))


def measure(path: str, target: str, seconds: int) -> tuple[str, list[float]]:
    """ping шлюза и концы сканирований (время стены) за время замера."""
    boot_to_wall = time.time() - time.clock_gettime(time.CLOCK_BOOTTIME)
    scan_ends: list[float] = []
    # Вывод ping идёт в файл, а не в канал: за минуту его больше, чем вмещает канал, и ping встал бы.
    with tempfile.TemporaryFile(mode="w+", encoding="utf-8", errors="replace") as output:
        command = ["ping", "-D", "-i", "0.05", "-w", str(seconds), target]
        ping = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        previous = last_scan(path)
        while ping.poll() is None:
            time.sleep(0.5)
            current = last_scan(path)
            if current is not None and previous is not None and current != previous:
                scan_ends.append(current / 1000.0 + boot_to_wall)
            if current is not None:
                previous = current
        output.seek(0)
        return output.read(), scan_ends


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Канал Wi-Fi этой машины: сканирования эфира и задержка ответа шлюза")
    parser.add_argument("--device", help="устройство Wi-Fi; по умолчанию — первое подключённое")
    parser.add_argument("--target", help="кого спрашивать; по умолчанию — шлюз устройства")
    parser.add_argument("--seconds", type=int, default=45, help="длина замера, с (45 — три периода по 15 с)")
    parser.add_argument("--p99-ms", type=float, default=60.0, help="порог 99-го процентиля ответа, мс")
    parser.add_argument("--allow-scans", type=int, default=0, help="сколько сканирований за замер не считать отказом")
    args = parser.parse_args(argv)

    found = wifi_device(args.device)
    if found is None:
        print("wifi_link_check: подключённого Wi-Fi под NetworkManager нет (nmcli device)", file=sys.stderr)
        return 3
    device, connection, path = found
    target = args.target or default_gateway(device)
    if not target or not shutil.which("ping"):
        print(f"wifi_link_check: нет шлюза у {device} или нет команды ping", file=sys.stderr)
        return 3
    ping_text, scan_ends = measure(path, target, args.seconds)
    report = analyze(ping_text, scan_ends, p99_limit_ms=args.p99_ms, allowed_scans=args.allow_scans)
    if report is None:
        print(f"wifi_link_check: {target} не ответил ни разу за {args.seconds} с", file=sys.stderr)
        print("\n".join(ping_text.splitlines()[:3]), file=sys.stderr)
        return 3
    requesters = run(["pgrep", "-af", SCAN_REQUESTERS]).strip().replace("\n", "; ")
    facts = {"device": device, "target": target, "powersave": powersave(connection), "scan_requesters": requesters}
    print(render(report, facts))
    return 0 if report.verdict == "PASS" else 2


if __name__ == "__main__":
    sys.exit(main())

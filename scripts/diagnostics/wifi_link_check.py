#!/usr/bin/env python3
"""Проверка канала машины перед сеансом консоли (#5554, #5579).

Запускается на той машине, чей канал проверяется: сборочная машина площадки, ноутбук оператора, плата робота.
Только читает: ping шлюза и свойство LastScan у NetworkManager. Настроек не меняет, sudo не нужен.

    python3 scripts/diagnostics/wifi_link_check.py
    python3 scripts/diagnostics/wifi_link_check.py --seconds 60 --device wlp59s0 --target 192.168.2.1
    python3 scripts/diagnostics/wifi_link_check.py --target 192.168.2.1      # на плате робота: выход робота в сеть

На плате робота своего Wi-Fi нет: она на проводе за роутером робота, а в сеть площадки по радио выходит роутер.
С ключом --target проверка идёт и без Wi-Fi на машине: цель — шлюз площадки, сканирования эфира не читаются.

Что ищет. 12.12.2026 путь консоли шлема через сборочную машину рвался каждые 15 с. На машине было открыто окно
«Настройки → Wi-Fi»: пока оно открыто, оно раз в 15 с запускает сканирование эфира. Сканирование шло 4,8 с, и в эти
секунды машина отвечала с задержкой до 120 мс и теряла пакеты; между сканированиями ответ шёл за 2 мс. Сторож
консоли ждёт 0,6 с. Все 111 медленных ответов из 949 за 48 с пришлись на три сканирования.

13.12.2026 нашлась вторая причина, уже не на машине: точка доступа площадки. Она мерила эфир в фоне и каждые 10,5
или 13,8 с уходила с рабочего канала (обход каналов за 180 с: 17 каналов 5 ГГц, 13 каналов 2,4 ГГц). У роутера
робота (радио 2,4 ГГц) связь на каждый уход молчала 0,52–0,56 с: за 370 с — 32 заминки, первый пакет заминки ждал
ответа 0,5 с, шаги только 10,5 и 13,8 с. Провод внутри робота в те же секунды отвечал за 0,4 мс. Руль консоли
слетал (порог 0,5 с), сеанс рвался (0,6 с).

У клиентов радио 5 ГГц той же точки (сборочная машина, ПК оператора) заминка той же длины обычно одна за цикл,
в одном и том же его месте: шаг 179,2 с. Десять слётов руля и разрывов сеанса консоли 13.12.2026 легли на эту
сетку. За 30 минут замера заминок было 11 на 10 циклов: девять на сетке, две вне её. Замер короче цикла такую
заминку чаще пропускает, чем ловит: на машине с радио 5 ГГц запускайте с `--seconds 200`.

Лечение нашлось там же, на точке: интервал её измерений подняли со 180 до 3600 с (13.12.2026, 11:19Z). На выходе
робота стало 2 заминки за 20,5 минуты вместо 19 за 4,5 минуты; длина заминки прежняя.

Что делает. Шлёт ping шлюзу 20 раз в секунду и раз в полсекунды читает у NetworkManager время последнего
сканирования. Потом сводит: сколько было сканирований и с каким периодом, сколько медленных ответов пришлось на них,
медиана и 99-й процентиль ответа, потери; заминки (ответ дольше 300 мс) и их шаг. Называет процессы, которые просят
сканировать. Заминки с ровным шагом — признак точки доступа, которая уходит с канала мерить эфир. По одной-двум
заминкам шага не видно: тогда скрипт называет длину замера, на которой шаг будет виден.

Итог — строка `wifi_link_check … verdict=PASS|FAIL` и код возврата:
    0 — сканирований и заминок не было, ответы быстрые;
    2 — эфир сканировался во время замера, либо были заминки, либо ответы медленные, либо потери выше порога;
    3 — измерить не удалось (нет ни Wi-Fi под NetworkManager, ни ключа --target; нет ping; цель не отвечает).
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
STALL_MS = 300.0  # ответ дольше — «заминка»: половина срока сторожа сеанса консоли (0,6 с)
STALL_GAP_S = 1.5  # ответы дольше порога ближе друг к другу — одна заминка (она длится 0,5 с)
STEP_TOLERANCE_S = 0.6  # шаги между заминками, которые отличаются от среднего меньше, — «ровный шаг»
REGULAR_STEPS = 2  # столько ровных шагов (три заминки) — уже расписание, а не случай
AP_CYCLE_S = 180  # цикл измерения эфира у точки площадки; на радио 5 ГГц заминка обычно одна за цикл (179,2 с)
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
    stalls: list = field(default_factory=list)  # (начало, самый долгий ответ мс) — секунды от начала замера
    stall_step_s: float = float("nan")  # обычный шаг между заминками (медиана)
    stall_steps_alike: int = 0  # сколько шагов отличаются от обычного меньше STEP_TOLERANCE_S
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


def find_stalls(answers: list[tuple[float, float]], start: float) -> list[tuple[float, float]]:
    """Заминки: ответы дольше STALL_MS, идущие подряд, — одна заминка. (начало, самый долгий ответ мс)."""
    stalls: list[list[float]] = []
    last = float("-inf")
    for moment, delay in answers:
        if delay < STALL_MS:
            continue
        if stalls and moment - start - last < STALL_GAP_S:
            stalls[-1][1] = max(stalls[-1][1], delay)
        else:
            stalls.append([moment - start, delay])
        last = moment - start
    return [(first, peak) for first, peak in stalls]


def stall_rhythm(stalls: list[tuple[float, float]]) -> tuple[float, int]:
    """Обычный шаг между заминками (медиана) и число шагов, которые отличаются от него меньше STEP_TOLERANCE_S."""
    steps = [later[0] - earlier[0] for earlier, later in zip(stalls, stalls[1:])]
    if not steps:
        return float("nan"), 0
    usual = statistics.median(steps)
    return usual, sum(1 for step in steps if abs(step - usual) <= STEP_TOLERANCE_S)


def analyze(
    ping_text: str,
    scan_ends: list[float],
    *,
    p99_limit_ms: float = 60.0,
    loss_limit: float = 0.005,
    allowed_scans: int = 0,
    allowed_stalls: int = 0,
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
    report.stalls = find_stalls(answers, start)
    report.stall_step_s, report.stall_steps_alike = stall_rhythm(report.stalls)
    if len(report.scans) > allowed_scans:
        period = "" if report.scan_period_s != report.scan_period_s else f", период {report.scan_period_s:.1f} с"
        report.reasons.append(f"эфир сканировался во время замера: {len(report.scans)} раз{period}")
    if len(report.stalls) > allowed_stalls:
        length = answers[-1][0] - start
        report.reasons.append(f"заминки (ответ дольше {STALL_MS:.0f} мс): {len(report.stalls)} за {length:.0f} с")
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
    for first, peak in report.stalls[:BURSTS_SHOWN]:
        lines.append(f"  заминка:                   {first:6.2f} с, ответ до {peak:.0f} мс")
    if len(report.stalls) > BURSTS_SHOWN:
        lines.append(f"  … и ещё заминок: {len(report.stalls) - BURSTS_SHOWN}")
    if report.stall_steps_alike >= REGULAR_STEPS and not report.scans:
        lines.append(
            f"  заминки идут с ровным шагом {report.stall_step_s:.1f} с (ровных шагов {report.stall_steps_alike} из "
            f"{len(report.stalls) - 1}), эфир эта машина не сканировала"
        )
        lines.append("  так уходит с рабочего канала точка доступа, которая в фоне мерит эфир: настройка — на точке")
        lines.append("  (docs/runbooks/quest-site-probe.md, раздел 2)")
    elif report.stalls and len(report.stalls) <= REGULAR_STEPS and not report.scans:
        enough = (REGULAR_STEPS + 1) * AP_CYCLE_S + 20
        lines.append(f"  заминок мало, чтобы судить о шаге: {len(report.stalls)}; эфир эта машина не сканировала")
        lines.append(f"  у точки, которая в фоне мерит эфир, на радио 5 ГГц заминка обычно одна за {AP_CYCLE_S} с:")
        lines.append(f"  шаг покажет замер от {enough} с, --seconds {enough} (docs/runbooks/quest-site-probe.md)")
    for reason in report.reasons:
        lines.append(f"  отказ: {reason}")
    if report.scans and facts.get("scan_requesters"):
        lines.append(f"  сканирование просят процессы: {facts['scan_requesters']}")
        lines.append("  окно настроек Wi-Fi или список сетей открыты — закройте их и повторите замер")
    period = "nan" if report.scan_period_s != report.scan_period_s else f"{report.scan_period_s:.1f}"
    step = "nan" if report.stall_step_s != report.stall_step_s else f"{report.stall_step_s:.1f}"
    lines.append(
        f"wifi_link_check device={facts.get('device', '?')} target={facts.get('target', '?')} "
        f"answers={report.answers} lost={report.lost} median_ms={report.median_ms:.1f} p99_ms={report.p99_ms:.1f} "
        f"max_ms={report.max_ms:.1f} slow={report.slow} slow_in_scans={report.slow_in_scans} "
        f"scans={len(report.scans)} scan_period_s={period} stalls={len(report.stalls)} stall_step_s={step} "
        f"powersave={facts.get('powersave', 'unknown')} verdict={report.verdict}"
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


def measure(path: str | None, target: str, seconds: int) -> tuple[str, list[float]]:
    """ping цели и концы сканирований (время стены) за время замера. Без пути D-Bus сканирования не читаются."""
    boot_to_wall = time.time() - time.clock_gettime(time.CLOCK_BOOTTIME)
    scan_ends: list[float] = []
    # Вывод ping идёт в файл, а не в канал: за минуту его больше, чем вмещает канал, и ping встал бы.
    with tempfile.TemporaryFile(mode="w+", encoding="utf-8", errors="replace") as output:
        command = ["ping", "-D", "-i", "0.05", "-w", str(seconds), target]
        ping = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        previous = last_scan(path) if path else None
        while ping.poll() is None:
            time.sleep(0.5)
            current = last_scan(path) if path else None
            if current is not None and previous is not None and current != previous:
                scan_ends.append(current / 1000.0 + boot_to_wall)
            if current is not None:
                previous = current
        output.seek(0)
        return output.read(), scan_ends


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Канал этой машины: сканирования эфира, заминки и задержка ответа шлюза"
    )
    parser.add_argument("--device", help="устройство Wi-Fi; по умолчанию — первое подключённое")
    parser.add_argument(
        "--target", help="кого спрашивать; по умолчанию — шлюз устройства. На плате робота — шлюз площадки"
    )
    parser.add_argument("--seconds", type=int, default=45, help="длина замера, с (45 — три периода по 15 с)")
    parser.add_argument("--p99-ms", type=float, default=60.0, help="порог 99-го процентиля ответа, мс")
    parser.add_argument("--allow-scans", type=int, default=0, help="сколько сканирований за замер не считать отказом")
    parser.add_argument("--allow-stalls", type=int, default=0, help="сколько заминок за замер не считать отказом")
    args = parser.parse_args(argv)

    found = wifi_device(args.device)
    if found is None and (args.device or not args.target):
        print("wifi_link_check: подключённого Wi-Fi под NetworkManager нет (nmcli device).", file=sys.stderr)
        print("  На машине без Wi-Fi (плата робота) назовите цель: --target <шлюз площадки>", file=sys.stderr)
        return 3
    # Машина на проводе: канал до цели меряется, сканирования эфира читать не у кого.
    device, connection, path = found if found is not None else ("-", "", None)
    target = args.target or default_gateway(device)
    if not target or not shutil.which("ping"):
        print(f"wifi_link_check: нет шлюза у {device} или нет команды ping", file=sys.stderr)
        return 3
    ping_text, scan_ends = measure(path, target, args.seconds)
    report = analyze(
        ping_text,
        scan_ends,
        p99_limit_ms=args.p99_ms,
        allowed_scans=args.allow_scans,
        allowed_stalls=args.allow_stalls,
    )
    if report is None:
        print(f"wifi_link_check: {target} не ответил ни разу за {args.seconds} с", file=sys.stderr)
        print("\n".join(ping_text.splitlines()[:3]), file=sys.stderr)
        return 3
    requesters = run(["pgrep", "-af", SCAN_REQUESTERS]).strip().replace("\n", "; ")
    saving = powersave(connection) if connection else "-"
    facts = {"device": device, "target": target, "powersave": saving, "scan_requesters": requesters}
    print(render(report, facts))
    return 0 if report.verdict == "PASS" else 2


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Агент здоровья узла (#5261): состояние контейнеров этой Pi по HTTP в сети робота.

Сторож (``container_alert.py`` на Sound Pi) не может спросить docker соседней Pi: между Pi нет ssh, а
``docker.sock`` наружу не выставляют. Поэтому на каждой Pi работает этот агент: читает ``docker.sock`` и отдаёт
JSON. Контейнеры он только читает. Единственное, что он делает, - выключает робота, когда его просят:
``/power_off``, модуль ``board_power``.

``GET /containers`` — снимок::

    {"host": "main", "project": "main", "time": 1796660000.0, "hil_locked": false,
     "boot_id": "ee323176-1feb-4981-a073-cc81f5798244",
     "containers": [{"name": "nav2", "id": "3f5accc2d19b", "state": "running", "health": "unhealthy", "exit_code": 0,
                     "started_at": "2026-12-07T15:35:39.2Z", "restart_count": 0, "restart_policy": "unless-stopped",
                     "reason": "nav2 healthcheck: /planner_server is 'inactive', want active"}]}

В снимке — только контейнеры compose-проекта этой Pi (метка ``com.docker.compose.project``): стендовые и
разовые контейнеры сторожа не касаются. ``reason`` — хвост вывода последней проверки docker, без ANSI и без
служебных строк zenoh. ``hil_locked`` — на узле стоит замок HIL: контейнеры гасят намеренно, сторож молчит.

``id`` контейнера и ``boot_id`` платы нужны правилу «перезапускается по кругу» (#5392): деплой создаёт
контейнер заново (``id`` другой), перезагрузка платы меняет ``boot_id`` — сторож не считает это стартами.

``GET /health`` — 200, если docker отвечает (healthcheck самого агента).

``GET /board`` — температура, вентилятор и просадка питания платы (#5409, уровень «всегда, мало»)::

    {"host": "vision", "time": 1796660000.0,
     "board": {"temp_c": 73.8, "fan_state": 3, "fan_state_max": 4, "fan_rpm": 9520, "under_voltage": false}}

Тот же блок ``board`` есть в снимке ``/containers``. Источник — классы sysfs ``thermal`` и ``hwmon``, а не ``vcgencmd``:
на Main (ядро 6.14) ``/dev/vcio`` нет вовсе. Чего на плате нет, того нет и в блоке: у Sound Pi нет вентилятора — нет
``fan_*``.

Раз в минуту агент печатает строку состояния платы (ADR-0180: это всё, что робот шлёт на площадку всегда, кроме самих
журналов; опрос Prometheus для неё не нужен)::

    board: temp=73.8C fan=3/4 rpm=9520 undervoltage=0 mem=34% load=1.25 eth=812/2310kbps wifi=1/0kbps
    containers=8/9 bad=oak-d logs_dropped=0

(одной строкой). ``eth`` и ``wifi`` — приём и отдача сетевых карт платы, среднее с прошлой строки; своей сети у
контейнеров робота нет, все сидят в сети хоста. ``containers`` — сколько контейнеров проекта работает и не
``unhealthy``, ``bad`` — остальные по именам (есть только при неполадке), ``logs_dropped`` — сколько строк журнала
promtail этой платы выбросил с запуска: сверх потолка на контейнер или по отказу Loki. Строки, снятые отбором
намеренно, туда не входят.

Слово прошивки ``…:firmware/get_throttled`` агент не читает. Ядро помечает его устаревшим: первое чтение после
загрузки печатает ``WARNING … get_throttled_show`` со стеком и ставит ядру флаг taint ``W`` (21.12, все три платы).
К тому же ``raspberrypi_hwmon`` раз в 2 с сам опрашивает прошивку и сбрасывает её «липкие» биты, так что «было с
загрузки» в этом слове — на деле «за последние 2 с». Просадку питания отдаёт тот же драйвер: ``rpi_volt`` —
``in0_lcrit_alarm``. Троттлинг Pi 5 по жару начинается с 85 °C — его видно по температуре.

Только стандартная библиотека: агент запускается из образа, который уже стоит на Pi.
"""

from __future__ import annotations

import http.client
import json
import os
import re
import socket
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict, Iterable, List, Mapping, Optional, Tuple

import board_power

DOCKER_SOCKET = "/var/run/docker.sock"
PROJECT_LABEL = "com.docker.compose.project"
#: Порт агента в сети робота. Занятые рядом: 8000 (zenoh REST), 8080 (cadvisor), 9080 (promtail), 9100+ (метрики).
DEFAULT_PORT = 9108
#: Сколько знаков причины красного уходит сторожу.
REASON_MAX = 200
#: Идентификатор загрузки платы. Ядро у контейнера и хоста одно: файл в контейнере тот же, что на хосте.
BOOT_ID_PATH = "/proc/sys/kernel/random/boot_id"
#: Сколько знаков id контейнера уходит сторожу (как в ``docker ps``).
ID_LENGTH = 12
#: Корень sysfs. У контейнера он тот же, что у хоста (только чтение).
SYS_ROOT = "/sys"
#: Память и нагрузка: ``/proc`` контейнера показывает числа всей платы.
PROC_ROOT = "/proc"
#: ``/sys/class/net/<имя>/type`` у ethernet и wifi; у ``can0`` — 280.
NET_TYPE_ETHERNET = "1"
#: Метрики promtail этой же платы: сеть у него и у агента — хоста.
PROMTAIL_METRICS = "http://127.0.0.1:9080/metrics"
#: Строка ``board: …`` в журнал агента — раз в столько секунд: 1440 строк в сутки на плату.
BOARD_LOG_EVERY_S = 60.0

_ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
#: Строки лога zenoh, которые rmw печатает в stdout любой пробы: к причине отказа они не относятся.
_NOISE = re.compile(r"zenoh_config|zenoh::|ThreadId\(")
#: Счётчики потерянных строк promtail: потолок ``limit`` и пачки, от которых Loki отказался. Счётчики намеренного
#: отбора (``drop`` со своим ``drop_counter_reason``) сюда не попадают.
_LINES_LOST = re.compile(
    r'^(?:logentry_dropped_lines_total\{reason="ratelimit_drop_stage"\}'
    r"|promtail_dropped_entries_total\{[^}]*\}) (\S+)$",
    re.MULTILINE,
)


class _UnixConnection(http.client.HTTPConnection):
    """HTTP поверх unix-сокета docker."""

    def __init__(self, path: str, timeout: float) -> None:
        super().__init__("localhost", timeout=timeout)
        self._path = path

    def connect(self) -> None:
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        self.sock.connect(self._path)


def docker_get(path: str, socket_path: str = DOCKER_SOCKET, timeout: float = 5.0) -> Any:
    """``GET`` к Docker Engine API. Ошибка транспорта или не-200 — исключение."""
    connection = _UnixConnection(socket_path, timeout)
    try:
        connection.request("GET", path, headers={"Host": "docker"})
        response = connection.getresponse()
        body = response.read()
        if response.status != 200:
            raise RuntimeError(f"docker {path}: HTTP {response.status}")
        return json.loads(body.decode("utf-8"))
    finally:
        connection.close()


def clean_reason(output: str) -> str:
    """Вывод проверки docker — в одну строку причины: без ANSI, без строк zenoh, не длиннее ``REASON_MAX``."""
    lines = []
    for raw in _ANSI.sub("", output or "").splitlines():
        line = " ".join(raw.split())
        if line and not _NOISE.search(line):
            lines.append(line)
    reason = "; ".join(lines)
    return reason if len(reason) <= REASON_MAX else reason[: REASON_MAX - 1].rstrip() + "…"


def describe(inspect: Mapping[str, Any]) -> Dict[str, Any]:
    """Запись снимка по ответу ``/containers/<id>/json``."""
    state = inspect.get("State") or {}
    health = state.get("Health") or {}
    log = health.get("Log") or []
    status = str(health.get("Status") or "none")
    reason = ""
    if status == "unhealthy" and log:
        reason = clean_reason(str(log[-1].get("Output") or ""))
        if not reason and int(log[-1].get("ExitCode") or 0) == -1:
            reason = "проверка не уложилась в timeout"
    return {
        "name": str(inspect.get("Name") or "").lstrip("/"),
        "id": str(inspect.get("Id") or "")[:ID_LENGTH],
        "state": str(state.get("Status") or ""),
        "health": status,
        "exit_code": int(state.get("ExitCode") or 0),
        "started_at": str(state.get("StartedAt") or ""),
        "restart_count": int(inspect.get("RestartCount") or 0),
        "restart_policy": str(((inspect.get("HostConfig") or {}).get("RestartPolicy") or {}).get("Name") or ""),
        "reason": reason,
    }


def read_boot_id(path: str = BOOT_ID_PATH) -> str:
    """Идентификатор нынешней загрузки платы; файла нет — пустая строка (сторож тогда считает по-старому)."""
    try:
        with open(path, encoding="ascii") as handle:
            return handle.read().strip()
    except (OSError, ValueError):
        return ""


def _read_sys(path: str) -> str:
    """Содержимое файла sysfs без пробелов по краям; не прочёлся — пустая строка."""
    try:
        with open(path, encoding="ascii") as handle:
            return handle.read().strip()
    except (OSError, ValueError):
        return ""


def _children(directory: str, prefix: str = "") -> List[str]:
    """Пути вложенных записей каталога с именем на ``prefix``, по порядку имён; каталога нет — пусто."""
    try:
        names = sorted(name for name in os.listdir(directory) if name.startswith(prefix))
    except OSError:
        return []
    return [os.path.join(directory, name) for name in names]


def _find_device(directory: str, prefix: str, name_file: str, wanted: str) -> str:
    """Первое устройство класса (``thermal_zone*``, ``hwmon*``…), у которого в ``name_file`` записано ``wanted``."""
    for entry in _children(directory, prefix):
        if _read_sys(os.path.join(entry, name_file)) == wanted:
            return entry
    return ""


def _number(value: str, base: int = 10) -> Optional[int]:
    try:
        return int(value, base)
    except ValueError:
        return None


def read_board(root: str = SYS_ROOT) -> Dict[str, Any]:
    """Температура, вентилятор и просадка питания платы из sysfs. Чего нет или не прочлось — того нет в ответе."""
    board: Dict[str, Any] = {}
    thermal = os.path.join(root, "class", "thermal")
    zone = _find_device(thermal, "thermal_zone", "type", "cpu-thermal")
    millidegrees = _number(_read_sys(os.path.join(zone, "temp"))) if zone else None
    if millidegrees is not None:
        board["temp_c"] = round(millidegrees / 1000.0, 1)
    fan = _find_device(thermal, "cooling_device", "type", "pwm-fan")
    if fan:
        state = _number(_read_sys(os.path.join(fan, "cur_state")))
        top = _number(_read_sys(os.path.join(fan, "max_state")))
        if state is not None and top is not None:
            board["fan_state"] = state
            board["fan_state_max"] = top
    hwmon_class = os.path.join(root, "class", "hwmon")
    hwmon = _find_device(hwmon_class, "hwmon", "name", "pwmfan")
    rpm = _number(_read_sys(os.path.join(hwmon, "fan1_input"))) if hwmon else None
    if rpm is not None:
        board["fan_rpm"] = rpm
    # Просадка питания за последний опрос драйвера (раз в 2 с): 1 — была, 0 — нет.
    volt = _find_device(hwmon_class, "hwmon", "name", "rpi_volt")
    alarm = _number(_read_sys(os.path.join(volt, "in0_lcrit_alarm"))) if volt else None
    if alarm is not None:
        board["under_voltage"] = alarm != 0
    return board


def read_load(root: str = PROC_ROOT) -> Dict[str, Any]:
    """Занятая память платы (%) и нагрузка за минуту. Не прочлось — поля нет."""
    load: Dict[str, Any] = {}
    memory = dict(re.findall(r"^(\w+):\s+(\d+) kB$", _read_sys(os.path.join(root, "meminfo")), re.MULTILINE))
    total = int(memory.get("MemTotal", 0))
    if total and "MemAvailable" in memory:
        load["mem_pct"] = round(100.0 * (total - int(memory["MemAvailable"])) / total)
    average = re.match(r"\d+\.\d+", _read_sys(os.path.join(root, "loadavg")))
    if average:
        load["load_1m"] = float(average.group(0))
    return load


def read_traffic(root: str = SYS_ROOT) -> Dict[str, Tuple[int, int]]:
    """Байты сетевых карт платы с её загрузки: ``{"eth": (принято, отдано), "wifi": …}``.

    Считаем только настоящие карты (у них есть ``device``): мосты и пары docker повторили бы тот же обмен.
    """
    traffic: Dict[str, Tuple[int, int]] = {}
    for card in _children(os.path.join(root, "class", "net")):
        if not os.path.exists(os.path.join(card, "device")):
            continue
        received = _number(_read_sys(os.path.join(card, "statistics", "rx_bytes")))
        sent = _number(_read_sys(os.path.join(card, "statistics", "tx_bytes")))
        if _read_sys(os.path.join(card, "type")) != NET_TYPE_ETHERNET or received is None or sent is None:
            continue
        kind = "wifi" if os.path.exists(os.path.join(card, "wireless")) else "eth"
        already = traffic.get(kind, (0, 0))
        traffic[kind] = (already[0] + received, already[1] + sent)
    return traffic


class TrafficRate:
    """Приём и отдача платы, кбит/с: среднее между двумя вызовами. Сравнить не с чем — поля нет."""

    def __init__(
        self,
        read: Callable[[], Dict[str, Tuple[int, int]]] = read_traffic,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._read = read
        self._clock = clock
        self._last: Dict[str, Tuple[float, int, int]] = {}

    def __call__(self) -> Dict[str, Any]:
        now = self._clock()
        rates: Dict[str, Any] = {}
        for kind, (received, sent) in self._read().items():
            then, received_then, sent_then = self._last.get(kind, (now, 0, 0))
            self._last[kind] = (now, received, sent)
            # Счётчик меньше прошлого — карта переподключилась и считает с нуля.
            if now > then and received >= received_then and sent >= sent_then:
                kbps = 8 / 1000 / (now - then)
                rates[f"{kind}_kbps"] = (round((received - received_then) * kbps), round((sent - sent_then) * kbps))
        return rates


def count_containers(items: Iterable[Mapping[str, Any]], project: str) -> Dict[str, Any]:
    """Сколько контейнеров проекта всего и какие не в порядке: не ``running`` или ``unhealthy``."""
    total = 0
    bad = []
    for item in items:
        if (item.get("Labels") or {}).get(PROJECT_LABEL) != project:
            continue
        total += 1
        if item.get("State") != "running" or "(unhealthy)" in str(item.get("Status") or ""):
            bad.append(str((item.get("Names") or ["?"])[0]).lstrip("/"))
    return {"containers": total, "containers_bad": sorted(bad)}


def lines_lost(metrics: str) -> int:
    """Сколько строк журнала promtail потерял с запуска — по его ``/metrics``."""
    return sum(int(float(value)) for value in _LINES_LOST.findall(metrics))


def fetch_text(url: str, timeout: float = 3.0) -> str:
    with urllib.request.urlopen(url, timeout=timeout) as response:
        return response.read().decode("utf-8", errors="replace")


def read_state(
    project: str,
    traffic: Callable[[], Dict[str, Any]],
    get: Callable[[str], Any] = docker_get,
    fetch: Callable[[str], str] = fetch_text,
    board: Callable[[], Dict[str, Any]] = read_board,
    load: Callable[[], Dict[str, Any]] = read_load,
) -> Dict[str, Any]:
    """Всё для строки ``board: …``. Молчит docker или promtail — нет только их полей: плата отвечает о себе сама."""
    state = {**board(), **load(), **traffic()}
    try:
        state.update(count_containers(get("/containers/json?all=1"), project))
    except Exception:  # noqa: BLE001 — любая ошибка docker: в строке будет ``containers=-``
        pass
    try:
        state["logs_dropped"] = lines_lost(fetch(PROMTAIL_METRICS))
    except Exception:  # noqa: BLE001 — promtail не поднят (профиль monitoring): ``logs_dropped=-``
        pass
    return state


def _traffic_field(kind: str, rate: Optional[Tuple[int, int]]) -> str:
    return f"{kind}={rate[0]}/{rate[1]}kbps" if rate else f"{kind}=-"


def format_board(board: Mapping[str, Any]) -> str:
    """Строка состояния платы для журнала и Loki (вид — в начале файла); чего нет — ``-``."""
    temp = f"{board['temp_c']}C" if "temp_c" in board else "-"
    fan = f"{board['fan_state']}/{board['fan_state_max']}" if "fan_state" in board else "-"
    under_voltage = board.get("under_voltage")
    bad = board.get("containers_bad") or []
    containers = f"{board['containers'] - len(bad)}/{board['containers']}" if "containers" in board else "-"
    parts = [
        f"temp={temp}",
        f"fan={fan}",
        f"rpm={board.get('fan_rpm', '-')}",
        f"undervoltage={'-' if under_voltage is None else int(bool(under_voltage))}",
        f"mem={board['mem_pct']}%" if "mem_pct" in board else "mem=-",
        f"load={board.get('load_1m', '-')}",
        _traffic_field("eth", board.get("eth_kbps")),
        _traffic_field("wifi", board.get("wifi_kbps")),
        f"containers={containers}",
        *([f"bad={','.join(bad)}"] if bad else []),
        f"logs_dropped={board.get('logs_dropped', '-')}",
    ]
    return "board: " + " ".join(parts)


def log_board_forever(
    read: Callable[[], Mapping[str, Any]],
    every: float = BOARD_LOG_EVERY_S,
    sleep: Callable[[float], None] = time.sleep,
    ticks: Optional[int] = None,
) -> None:
    """Печатать строку платы раз в ``every`` секунд (``ticks`` — сколько раз, для проверки; ``None`` — вечно)."""
    done = 0
    while ticks is None or done < ticks:
        print(format_board(read()), flush=True)
        done += 1
        sleep(every)


def snapshot(
    host: str,
    project: str,
    hil_lock: str = "",
    get: Callable[[str], Any] = docker_get,
    now: Callable[[], float] = time.time,
    boot_id: Callable[[], str] = read_boot_id,
    board: Callable[[], Dict[str, Any]] = read_board,
) -> Dict[str, Any]:
    """Снимок контейнеров compose-проекта ``project``. Ошибка docker — исключение: агент отдаст 503."""
    containers: List[Dict[str, Any]] = []
    for item in get("/containers/json?all=1"):
        if (item.get("Labels") or {}).get(PROJECT_LABEL) != project:
            continue
        containers.append(describe(get(f"/containers/{item['Id']}/json")))
    containers.sort(key=lambda record: record["name"])
    return {
        "host": host,
        "project": project,
        "time": now(),
        "hil_locked": bool(hil_lock) and os.path.exists(hil_lock),
        "boot_id": boot_id(),
        "board": board(),
        "containers": containers,
    }


def make_handler(
    host: str,
    project: str,
    hil_lock: str,
    get: Callable[[str], Any] = docker_get,
    board: Callable[[], Dict[str, Any]] = read_board,
    power: Optional[board_power.PowerOff] = None,
) -> type:
    class Handler(BaseHTTPRequestHandler):
        def _send(self, status: int, payload: Any) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802 — имя задаёт http.server
            path = self.path.split("?", 1)[0]
            try:
                if path == "/containers":
                    self._send(200, snapshot(host, project, hil_lock, get, board=board))
                elif path == "/board":
                    # Без docker: плата отвечает о себе и тогда, когда docker лежит.
                    self._send(200, {"host": host, "time": time.time(), "board": board()})
                elif path == "/power_off" and power is not None:
                    self._send(*power.get())
                elif path == "/health":
                    get("/version")
                    self._send(200, {"ok": True})
                else:
                    self._send(404, {"error": "not found"})
            except Exception as exc:  # noqa: BLE001 — docker недоступен: сторож увидит 503 и посчитает узел молчащим
                self._send(503, {"error": f"{type(exc).__name__}: {exc}"})

        def do_POST(self) -> None:  # noqa: N802 — имя задаёт http.server
            if power is None or self.path not in board_power.PATHS:
                self._send(404, {"error": "not found"})
                return
            length = min(int(self.headers.get("Content-Length") or 0), board_power.BODY_MAX)
            self._send(*power.post(self.path, self.rfile.read(length), self.client_address[0]))

        def log_message(self, *_args: Any) -> None:  # опрос раз в 30 с не должен заполнять лог контейнера
            return None

    return Handler


def main(argv: Optional[List[str]] = None) -> int:
    del argv
    host = os.environ.get("HEALTH_AGENT_HOST", "")
    project = os.environ.get("HEALTH_AGENT_PROJECT", "") or host
    if not host:
        print("container_agent: HEALTH_AGENT_HOST не задан (main / vision / sound)", file=sys.stderr)
        return 2
    port = int(os.environ.get("HEALTH_AGENT_PORT") or DEFAULT_PORT)
    hil_lock = os.environ.get("HEALTH_AGENT_HIL_LOCK", "")
    power = board_power.from_env(host, hil_lock, os.environ)
    server = ThreadingHTTPServer(("0.0.0.0", port), make_handler(host, project, hil_lock, power=power))
    print(
        f"container_agent: host={host} project={project} port={port} hil_lock={hil_lock or '-'}"
        f" power_off={'да' if power else 'нет'}",
        flush=True,
    )
    traffic = TrafficRate()
    threading.Thread(
        target=log_board_forever, args=(lambda: read_state(project, traffic),), name="board-log", daemon=True
    ).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

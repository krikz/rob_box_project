#!/usr/bin/env python3
"""Агент здоровья узла (#5261): состояние контейнеров этой Pi по HTTP в сети робота.

Сторож (``container_alert.py`` на Sound Pi) не может спросить docker соседней Pi: между Pi нет ssh, а
``docker.sock`` наружу не выставляют. Поэтому на каждой Pi работает этот агент: читает ``docker.sock`` и отдаёт
JSON. Только чтение, только ``GET``.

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

Только стандартная библиотека: агент запускается из образа, который уже стоит на Pi.
"""

from __future__ import annotations

import http.client
import json
import os
import re
import socket
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict, List, Mapping, Optional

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

_ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
#: Строки лога zenoh, которые rmw печатает в stdout любой пробы: к причине отказа они не относятся.
_NOISE = re.compile(r"zenoh_config|zenoh::|ThreadId\(")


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


def snapshot(
    host: str,
    project: str,
    hil_lock: str = "",
    get: Callable[[str], Any] = docker_get,
    now: Callable[[], float] = time.time,
    boot_id: Callable[[], str] = read_boot_id,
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
        "containers": containers,
    }


def make_handler(host: str, project: str, hil_lock: str, get: Callable[[str], Any] = docker_get) -> type:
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
                    self._send(200, snapshot(host, project, hil_lock, get))
                elif path == "/health":
                    get("/version")
                    self._send(200, {"ok": True})
                else:
                    self._send(404, {"error": "not found"})
            except Exception as exc:  # noqa: BLE001 — docker недоступен: сторож увидит 503 и посчитает узел молчащим
                self._send(503, {"error": f"{type(exc).__name__}: {exc}"})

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
    server = ThreadingHTTPServer(("0.0.0.0", port), make_handler(host, project, hil_lock))
    print(f"container_agent: host={host} project={project} port={port} hil_lock={hil_lock or '-'}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

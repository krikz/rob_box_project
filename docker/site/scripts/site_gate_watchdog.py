#!/usr/bin/env python3
"""Сторож ворот площадки: сеанс шлюза робота есть, а службы робота у площадки нет — перезапустить ворота (#5847).

Беда (ADR-0178 §7.5, §7.6). После обрыва Wi-Fi или перезапуска шлюз робота открывает связь с роутером площадки
заново, а объявления робота до площадки могут не дойти: сеанс шлюза у роутера площадки есть, темы идут, а служб
робота нет — руль и цель с мостика не работают. Само это не проходит: 15.12.2026 так было с 06:08Z до 06:42Z, пока
шлюз не перезапустили руками. Лечит новое открытие связи: ворота остановить, подождать, запустить (стенд — 2 из 2).

Признак: у роутера площадки есть сеанс шлюза (сосед-роутер на линке SITE_GATE_LINK) не моложе
SITE_WATCHDOG_SESSION_MIN_S, а службы SITE_WATCHDOG_SERVICE робота ROBOT_ID (по умолчанию supervisor/execute: без неё
нет руля) у площадки нет дольше SITE_WATCHDOG_SILENCE_S при живом сеансе. Служба робота — та, что пришла от роутеров
робота; свои службы площадки (узел консоли) объявляет только сама площадка.

Действие: ворота SITE_GATE_CONTAINER остановить, подождать SITE_WATCHDOG_HOLD_S, запустить (Docker Engine API на
сокете DOCKER_SOCKET). Не чаще раза в SITE_WATCHDOG_COOLDOWN_S; после SITE_WATCHDOG_MAX_ATTEMPTS перезапусков, не
вернувших службу, — только журнал, пока служба не появится. Без сеанса шлюза (робот выключен, нет сети, шлюз завис)
и при нескольких шлюзах — только журнал: перезапуск ворот тут не поможет или оборвёт чужие линки.

    SITE_WATCHDOG_MODE=log  — ничего не перезапускать, только писать, что сделал бы
    docker compose -p site -f compose.site.yaml stop zenoh-site-watchdog  — выключить совсем

Журнал: docker logs zenoh-site-watchdog. Порядок — docs/runbooks/quest-site-probe.md, раздел 3.8.
Только стандартная библиотека Python: образ python:3.12-alpine (docker/site/compose.site.yaml).
"""

from __future__ import annotations

import http.client
import json
import os
import re
import signal
import socket
import sys
import threading
import time
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Mapping

DEFAULT_REST = "http://127.0.0.1:8002"
DEFAULT_GATE = "zenoh-site-gate"
DEFAULT_LINK = "ws/127.0.0.1:7450"
DEFAULT_SERVICE = "supervisor/execute"
DEFAULT_SOCKET = "/var/run/docker.sock"
DEFAULT_HEARTBEAT = "/tmp/site_gate_watchdog.alive"
MODES = ("restart", "log")
# docker stop -t: столько Caddy даётся на выход до SIGKILL.
STOP_WAIT_S = 10
START_TRIES = 3
REST_TIMEOUT_S = 5.0

_ROBOT_ID = re.compile(r"[A-Za-z0-9_]+")
_SERVICE = re.compile(r"[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*")
_ADMIN_KEY = re.compile(r"^@/[0-9a-f]+/router/queryable/(?P<key>.+)$")


@dataclass(frozen=True)
class Settings:
    """Пороги сторожа, секунды."""

    session_min_s: float = 30.0
    silence_s: float = 60.0
    cooldown_s: float = 300.0
    max_attempts: int = 3
    report_every_s: float = 600.0


@dataclass(frozen=True)
class Observation:
    """Что видно у роутера площадки за один опрос."""

    error: str | None = None
    gateways: tuple[str, ...] = ()
    robot_services: int = 0
    service_visible: bool = False


@dataclass
class Verdict:
    """Решение по одному опросу: перезапускать ли ворота и что написать в журнал."""

    restart: bool = False
    lines: list[str] = field(default_factory=list)


class Watchdog:
    """Решение без ввода-вывода. Время — монотонные секунды опроса."""

    def __init__(self, settings: Settings, service: str) -> None:
        self._settings = settings
        self._service = service
        self._born: dict[str, float] = {}
        self._births: list[float] = []
        self._missing_since: float | None = None
        self._attempts = 0
        self._last_restart: float | None = None
        self._topic = ""
        self._topic_at = 0.0

    def step(self, now: float, seen: Observation) -> Verdict:
        verdict = Verdict()
        if seen.error is not None:
            self._say(verdict, now, "rest", f"REST роутера площадки не ответил ({seen.error}) — ворота не трогаю")
            return verdict
        self._track(now, seen.gateways)
        if seen.service_visible:
            self._on_visible(verdict, now, seen)
        elif not seen.gateways:
            self._missing_since = None
            self._say(
                verdict,
                now,
                "no_gateway",
                "нет сеанса шлюза робота — ворота не трогаю: робот выключен, нет сети или шлюз завис (лечится на Main"
                f" Pi: docker restart zenoh-site-gateway); новых сеансов за {self._window_text()}: {len(self._births)}",
            )
        elif len({session.split("@", 1)[0] for session in seen.gateways}) > 1:
            self._missing_since = None
            self._say(
                verdict,
                now,
                "many",
                f"шлюзов у роутера площадки {len(seen.gateways)}: перезапуск ворот оборвал бы все — только журнал",
            )
        else:
            self._on_missing(verdict, now, seen)
        return verdict

    def _track(self, now: float, gateways: tuple[str, ...]) -> None:
        """Возраст сеансов шлюза: сеанс — сосед и его линк; новое соединение — новый сеанс."""
        for session in gateways:
            if session not in self._born:
                self._born[session] = now
                self._births.append(now)
        for session in [known for known in self._born if known not in gateways]:
            del self._born[session]
        oldest = now - self._settings.report_every_s
        self._births = [born for born in self._births if born >= oldest]

    def _on_visible(self, verdict: Verdict, now: float, seen: Observation) -> None:
        if self._attempts and self._last_restart is not None:
            # Перезапуск помог — об этом строка всегда, даже если прошлая строка была о том же.
            self._topic = ""
            text = (
                f"служба {self._service} робота снова видна через {now - self._last_restart:.0f} с после перезапуска"
                f" ворот (попытка {self._attempts}); служб робота у площадки {seen.robot_services}"
            )
        else:
            text = (
                f"служба {self._service} робота видна: служб робота у площадки {seen.robot_services};"
                f" {self._session_text(now)}"
            )
        self._attempts = 0
        self._missing_since = None
        self._say(verdict, now, "visible", text)

    def _on_missing(self, verdict: Verdict, now: float, seen: Observation) -> None:
        settings = self._settings
        if self._missing_since is None:
            self._missing_since = now
        missing = now - self._missing_since
        age = now - min(self._born.values())
        head = (
            f"службы {self._service} робота нет у площадки {missing:.0f} с, сеанс шлюза виден {age:.0f} с"
            f" (служб робота у площадки {seen.robot_services})"
        )
        if age < settings.session_min_s or missing < settings.silence_s:
            self._say(
                verdict,
                now,
                "waiting",
                f"{head} — жду: ворота перезапускаю после {settings.silence_s:.0f} с без службы"
                f" при сеансе не моложе {settings.session_min_s:.0f} с",
            )
        elif self._attempts >= settings.max_attempts:
            self._say(
                verdict,
                now,
                "gave_up",
                f"{head} — {self._attempts} перезапуска ворот её не вернули: больше не трогаю, нужен человек"
                " (docs/runbooks/quest-site-probe.md, раздел 3.8)",
            )
        elif self._last_restart is not None and now - self._last_restart < settings.cooldown_s:
            left = settings.cooldown_s - (now - self._last_restart)
            self._say(verdict, now, "cooldown", f"{head} — следующий перезапуск ворот не раньше чем через {left:.0f} с")
        else:
            self._attempts += 1
            self._last_restart = now
            self._topic = "restart"
            self._topic_at = now
            verdict.restart = True
            verdict.lines.append(f"{head} — перезапускаю ворота (попытка {self._attempts} из {settings.max_attempts})")

    def _session_text(self, now: float) -> str:
        if not self._born:
            return "сеанса шлюза нет"
        session, born = min(self._born.items(), key=lambda item: item[1])
        return f"сеанс шлюза {session.split('@', 1)[0][:8]} виден {now - born:.0f} с"

    def _window_text(self) -> str:
        return f"{self._settings.report_every_s / 60:.0f} мин"

    def _say(self, verdict: Verdict, now: float, topic: str, text: str) -> None:
        """Строка в журнал при смене состояния и раз в report_every_s, пока состояние держится."""
        if topic != self._topic or now - self._topic_at >= self._settings.report_every_s:
            verdict.lines.append(text)
            self._topic = topic
            self._topic_at = now


def parse_router(payload: object, link: str) -> tuple[str, tuple[str, ...]]:
    """Ответ REST `@/local/router` -> zid роутера площадки и сеансы шлюзов роботов («<zid>@<адрес>») на линке link."""
    entries = payload if isinstance(payload, list) else [payload]
    if len(entries) != 1 or not isinstance(entries[0], dict):
        raise ValueError(f"@/local/router: ждал одну запись, пришло {str(payload)[:120]}")
    value = entries[0].get("value", entries[0])
    if isinstance(value, str):
        value = json.loads(value)
    if (
        not isinstance(value, dict)
        or not isinstance(value.get("zid"), str)
        or not isinstance(value.get("sessions"), list)
    ):
        raise ValueError(f"@/local/router: нет zid или sessions: {str(value)[:120]}")
    gateways = []
    for session in value["sessions"]:
        if not isinstance(session, dict) or session.get("whatami") != "router":
            continue
        for item in session.get("links") or []:
            if isinstance(item, dict) and item.get("src") == link:
                gateways.append(f"{session.get('peer')}@{item.get('dst')}")
    return value["zid"], tuple(sorted(gateways))


def parse_queryables(payload: object, site_zid: str, robot_id: str, service: str) -> tuple[int, bool]:
    """Ответ REST `@/*/router/queryable/robots/<робот>/**` -> (служб робота у площадки, видна ли служба service).

    Ключ службы: robots/<робот>/<домен>/<узел>/<служба>/<тип>/<хеш>. Служба робота — объявление, у которого среди
    роутеров-источников есть не сама площадка: свои службы площадки (узел консоли) объявляет только она.
    Ответ не по форме — ошибка, а не «служб нет»: пустая таблица и есть беда, путать её с неответом нельзя.
    """
    if not isinstance(payload, list):
        raise ValueError(f"таблица служб: ждал список, пришло {type(payload).__name__}")
    wanted = service.split("/")
    count = 0
    visible = False
    for entry in payload:
        match = _ADMIN_KEY.match(entry.get("key", "")) if isinstance(entry, dict) else None
        if match is None:
            raise ValueError(f"таблица служб: чужая запись {str(entry)[:120]}")
        value = entry.get("value")
        routers = value.get("routers", []) if isinstance(value, dict) else []
        if not any(router != site_zid for router in routers):
            continue
        count += 1
        parts = match.group("key").split("/")
        if parts[:2] == ["robots", robot_id] and parts[3:-2] == wanted:
            visible = True
    return count, visible


def fetch_json(url: str, timeout: float) -> object:
    with urllib.request.urlopen(url, timeout=timeout) as response:  # noqa: S310 — REST роутера на петлевом адресе
        return json.loads(response.read().decode("utf-8"))


def observe(
    rest: str,
    robot_id: str,
    service: str,
    link: str,
    fetch: Callable[[str, float], object] = fetch_json,
) -> Observation:
    """Один опрос роутера площадки. Не бросает: неответ и ответ не по форме — Observation.error."""
    try:
        site_zid, gateways = parse_router(fetch(f"{rest}/@/local/router", REST_TIMEOUT_S), link)
        table = fetch(f"{rest}/@/*/router/queryable/robots/{robot_id}/**", REST_TIMEOUT_S)
        services, visible = parse_queryables(table, site_zid, robot_id, service)
    except (OSError, ValueError) as error:
        return Observation(error=f"{type(error).__name__}: {error}"[:300])
    return Observation(gateways=gateways, robot_services=services, service_visible=visible)


class GateError(RuntimeError):
    """Docker не выполнил команду над воротами."""


class _UnixConnection(http.client.HTTPConnection):
    """HTTP к Docker Engine API через unix-сокет."""

    def __init__(self, path: str, timeout: float) -> None:
        super().__init__("localhost", timeout=timeout)
        self._path = path

    def connect(self) -> None:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self.timeout)
        sock.connect(self._path)
        self.sock = sock


class DockerGate:
    """Ворота через Docker Engine API: только осмотреть, остановить и запустить один названный контейнер."""

    def __init__(
        self,
        container: str,
        socket_path: str = DEFAULT_SOCKET,
        connect: Callable[[], http.client.HTTPConnection] | None = None,
    ) -> None:
        self.container = container
        self._connect = connect or (lambda: _UnixConnection(socket_path, STOP_WAIT_S + 20))

    def _call(self, method: str, action: str, accepted: tuple[int, ...]) -> bytes:
        path = f"/containers/{urllib.parse.quote(self.container, safe='')}/{action}"
        connection = self._connect()
        try:
            connection.request(method, path)
            response = connection.getresponse()
            body = response.read()
        finally:
            connection.close()
        if response.status not in accepted:
            raise GateError(f"{method} {path}: HTTP {response.status} {body[:200].decode('utf-8', 'replace')}")
        return body

    def running(self) -> bool:
        state = json.loads(self._call("GET", "json", (200,)).decode("utf-8")).get("State") or {}
        return bool(state.get("Running"))

    def stop(self) -> None:
        self._call("POST", f"stop?t={STOP_WAIT_S}", (204, 304))

    def start(self) -> None:
        self._call("POST", "start", (204, 304))


def restart_gate(
    gate: DockerGate,
    hold_s: float,
    log: Callable[[str], None],
    sleep: Callable[[float], None] = time.sleep,
    clock: Callable[[], float] = time.monotonic,
) -> bool:
    """Ворота: стоп, пауза hold_s, старт. Старт повторяется: остановленные ворота — площадка без робота."""
    began = clock()
    try:
        gate.stop()
    except (OSError, GateError) as error:
        log(f"ворота {gate.container} не остановились: {error}")
        return False
    stopped_in = clock() - began
    sleep(hold_s)
    for attempt in range(1, START_TRIES + 1):
        try:
            gate.start()
        except (OSError, GateError) as error:
            log(f"ворота {gate.container} не запустились (попытка {attempt} из {START_TRIES}): {error}")
            sleep(2.0)
            continue
        log(f"ворота {gate.container} перезапущены: остановлены за {stopped_in:.1f} с, пауза {hold_s:g} с, запущены")
        return True
    log(f"ВОРОТА {gate.container} ОСТАНОВЛЕНЫ И НЕ ЗАПУЩЕНЫ — запустите руками: docker start {gate.container}")
    return False


def _number(env: Mapping[str, str], name: str, default: float) -> float:
    raw = env.get(name, "")
    if raw == "":
        return default
    try:
        value = float(raw)
    except ValueError:
        raise ValueError(f"{name}={raw!r} — нужно число секунд") from None
    if not value > 0:
        raise ValueError(f"{name}={raw!r} — нужно больше нуля")
    return value


@dataclass(frozen=True)
class Config:
    """Окружение сторожа. Без ROBOT_ID и с неверным значением — отказ, а не старт с чужим умолчанием."""

    robot_id: str
    mode: str = "restart"
    rest: str = DEFAULT_REST
    gate: str = DEFAULT_GATE
    link: str = DEFAULT_LINK
    service: str = DEFAULT_SERVICE
    socket_path: str = DEFAULT_SOCKET
    heartbeat: str = DEFAULT_HEARTBEAT
    poll_s: float = 5.0
    hold_s: float = 4.0
    settings: Settings = field(default_factory=Settings)

    @classmethod
    def from_env(cls, env: Mapping[str, str]) -> Config:
        robot_id = env.get("ROBOT_ID", "")
        if not _ROBOT_ID.fullmatch(robot_id):
            raise ValueError(f"ROBOT_ID={robot_id!r} — нужен ID робота: буквы, цифры, _")
        mode = env.get("SITE_WATCHDOG_MODE") or "restart"
        if mode not in MODES:
            raise ValueError(f"SITE_WATCHDOG_MODE={mode!r} — нужно restart или log")
        service = env.get("SITE_WATCHDOG_SERVICE") or DEFAULT_SERVICE
        if not _SERVICE.fullmatch(service):
            raise ValueError(f"SITE_WATCHDOG_SERVICE={service!r} — нужно имя службы: узел/служба")
        attempts = _number(env, "SITE_WATCHDOG_MAX_ATTEMPTS", 3)
        if attempts != int(attempts):
            raise ValueError(f"SITE_WATCHDOG_MAX_ATTEMPTS={attempts:g} — нужно целое")
        settings = Settings(
            session_min_s=_number(env, "SITE_WATCHDOG_SESSION_MIN_S", 30.0),
            silence_s=_number(env, "SITE_WATCHDOG_SILENCE_S", 60.0),
            cooldown_s=_number(env, "SITE_WATCHDOG_COOLDOWN_S", 300.0),
            max_attempts=int(attempts),
        )
        return cls(
            robot_id=robot_id,
            mode=mode,
            rest=(env.get("SITE_ROUTER_REST") or DEFAULT_REST).rstrip("/"),
            gate=env.get("SITE_GATE_CONTAINER") or DEFAULT_GATE,
            link=env.get("SITE_GATE_LINK") or DEFAULT_LINK,
            service=service,
            socket_path=env.get("DOCKER_SOCKET") or DEFAULT_SOCKET,
            heartbeat=env.get("SITE_WATCHDOG_HEARTBEAT") or DEFAULT_HEARTBEAT,
            poll_s=_number(env, "SITE_WATCHDOG_POLL_S", 5.0),
            hold_s=_number(env, "SITE_WATCHDOG_HOLD_S", 4.0),
            settings=settings,
        )

    def describe(self) -> str:
        settings = self.settings
        return (
            f"сторож ворот площадки: робот {self.robot_id}, служба {self.service}, ворота {self.gate},"
            f" REST {self.rest}, линк шлюзов {self.link}, режим {self.mode}; перезапуск после {settings.silence_s:g} с"
            f" без службы при сеансе не моложе {settings.session_min_s:g} с, пауза {self.hold_s:g} с,"
            f" не чаще раза в {settings.cooldown_s:g} с, не больше {settings.max_attempts} раз на беду"
        )


def log_line(text: str) -> None:
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    print(f"{stamp} {text}", flush=True)


def _touch(path: str) -> None:
    try:
        Path(path).write_text(f"{time.time():.0f}\n", encoding="utf-8")
    except OSError:
        pass


def run(
    config: Config,
    gate: DockerGate,
    stop: threading.Event,
    log: Callable[[str], None] = log_line,
    look: Callable[[], Observation] | None = None,
    clock: Callable[[], float] = time.monotonic,
    restart: Callable[[DockerGate, float, Callable[[str], None]], bool] = restart_gate,
) -> None:
    """Цикл опроса до сигнала stop. Перезапуск ворот, начатый до сигнала, доводится до конца."""
    watchdog = Watchdog(config.settings, config.service)
    look = look or (lambda: observe(config.rest, config.robot_id, config.service, config.link))
    while not stop.is_set():
        verdict = watchdog.step(clock(), look())
        for line in verdict.lines:
            log(line)
        if verdict.restart:
            if config.mode == "restart":
                restart(gate, config.hold_s, log)
            else:
                log("режим log (SITE_WATCHDOG_MODE): ворота не трогаю")
        _touch(config.heartbeat)
        stop.wait(config.poll_s)


def main() -> int:
    try:
        config = Config.from_env(os.environ)
    except ValueError as error:
        print(f"❌ ОШИБКА: {error}", file=sys.stderr)
        return 2
    gate = DockerGate(config.gate, config.socket_path)
    log_line(config.describe())
    if config.mode == "restart":
        try:
            running = gate.running()
        except (OSError, GateError, ValueError) as error:
            print(
                f"❌ ОШИБКА: нет доступа к Docker ({config.socket_path}) или к воротам {config.gate}: {error}",
                file=sys.stderr,
            )
            return 1
        log_line(f"ворота {config.gate}: {'работают' if running else 'остановлены'}")
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    run(config, gate, stop)
    log_line("сторож остановлен")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

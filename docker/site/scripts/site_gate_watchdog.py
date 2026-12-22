#!/usr/bin/env python3
"""Сторож площадки (#5847): роутер завис — перезапустить роутер; связь шлюза есть, а робота нет — перезапустить ворота.

Две беды, обе были (ADR-0178 §7.5, §7.6):

* **Связь шлюза есть, а робота нет.** После обрыва Wi-Fi или перезапуска шлюз робота открывает связь с роутером
  площадки заново, а объявления робота до площадки не доходят: соединение ворот с роутером живо, а консоль робота не
  слышит или не видит его службу руля. Само это не проходит: 15.12.2026 так было с 06:08Z до 06:42Z. Лечит новое
  открытие связи — ворота остановить, подождать, запустить (стенд: 2 из 2).
* **Роутер площадки завис.** zenohd 1.7–1.10 встаёт навсегда, если его таблицы опрашивают через админку
  (``@/*/router/queryable/**``) в момент объявлений (eclipse-zenoh/zenoh#2581): не читает линки, не отвечает на REST,
  healthcheck контейнера — ``unhealthy``. 15.12.2026 13:25–13:45Z так висел роутер площадки под опросом первой
  версии этого сторожа. Лечит перезапуск роутера.

Поэтому админку роутера сторож не опрашивает. Признаки:

* соединение ворот с роутером — установленный TCP-сокет с локальным портом ``SITE_GATE_LINK_PORT`` (7450) в
  ``/proc/net/tcp`` (сеть хоста); одно соединение — один шлюз;
* робот у консоли — поле ``robot`` в ``/healthz`` консоли (``SITE_CONSOLE_HEALTH_URL``): сколько миллисекунд назад
  пришла одометрия робота и видна ли служба ``supervisor/execute`` (#5817);
* роутер — состояние healthcheck контейнера ``SITE_ROUTER_CONTAINER`` (Docker Engine API на сокете).

Правила:

* healthcheck роутера ``unhealthy`` дольше ``SITE_WATCHDOG_ROUTER_STALL_S`` → перезапуск роутера;
* соединение шлюза одно и живёт не меньше ``SITE_WATCHDOG_SESSION_MIN_S``, консоль отвечает, а робот молчит (одометрии
  нет дольше 5 с) или служба руля не видна — и так дольше ``SITE_WATCHDOG_SILENCE_S`` → ворота: стоп,
  ``SITE_WATCHDOG_HOLD_S``, старт;
* робот на стенде HIL (поле ``hil`` в ``/healthz`` консоли, #6565) — молчание одометрии не беда: ``ros2-control``
  робота на стенде остановлен, пока не поднимутся контроллеры сима. Так же ``SITE_WATCHDOG_HIL_GRACE_S`` после того,
  как стенд пропал из ``/healthz``: между прогонами сим перезапускается, ``/hil/state`` молчит 50–60 с — на волосок от
  минуты беды (22.12.2026 08:39–08:45Z). Окно ``hil.sh on`` до первого ``/hil/state`` (60–80 с; 20.12 13:17:37Z и
  22.12 06:50:43Z — лишний перезапуск ворот) отсрочка не закрывает: стенда перед ним не было. Невидимая служба руля —
  беда и на стенде;
* каждое действие — не чаще раза в ``SITE_WATCHDOG_COOLDOWN_S`` и не больше ``SITE_WATCHDOG_MAX_ATTEMPTS`` раз на одну
  беду: беда кончается, когда роутер снова здоров / робот снова слышен со службой; дальше — только журнал;
* без соединения шлюза (робот выключен, нет сети, шлюз завис), при нескольких шлюзах и без ответа консоли — только
  журнал: перезапуск ворот тут не поможет, оборвёт чужие линки или будет вслепую.

    SITE_WATCHDOG_MODE=log  — ничего не перезапускать, только писать, что сделал бы
    docker compose -p site -f compose.site.yaml stop zenoh-site-watchdog  — выключить совсем

Журнал: docker logs zenoh-site-watchdog. Порядок — docs/runbooks/quest-site-probe.md, раздел 3.8.
Только стандартная библиотека Python: образ python:3.12-alpine (docker/site/compose.site.yaml).
"""

from __future__ import annotations

import http.client
import json
import os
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

DEFAULT_GATE = "zenoh-site-gate"
DEFAULT_ROUTER = "zenoh-site-router"
DEFAULT_LINK_PORT = 7450
DEFAULT_CONSOLE_HEALTH = "http://127.0.0.1:8766/healthz"
DEFAULT_PROC_NET_TCP = "/proc/net/tcp"
DEFAULT_SOCKET = "/var/run/docker.sock"
DEFAULT_HEARTBEAT = "/tmp/site_gate_watchdog.alive"
MODES = ("restart", "log")
# docker stop -t / restart -t: столько контейнеру даётся на выход до SIGKILL.
STOP_WAIT_S = 10
START_TRIES = 3
HTTP_TIMEOUT_S = 5.0
# Одометрия старше этого — робот консоли не слышен. Одометрия идёт десятки раз в секунду.
ROBOT_SILENT_MS = 5000
TCP_ESTABLISHED = "01"
ACTION_GATE = "restart_gate"
ACTION_ROUTER = "restart_router"


@dataclass(frozen=True)
class Settings:
    """Пороги сторожа, секунды."""

    session_min_s: float = 30.0
    silence_s: float = 60.0
    router_stall_s: float = 60.0
    cooldown_s: float = 300.0
    max_attempts: int = 3
    report_every_s: float = 600.0
    # Стенд HIL пропал из /healthz консоли — столько ещё молчание одометрии считается стендом: сим перезапускается
    # между прогонами (/hil/state молчит 50–60 с), а hil.sh off возвращает ros2-control робота за десятки секунд.
    hil_grace_s: float = 120.0


@dataclass(frozen=True)
class Observation:
    """Что видно за один опрос."""

    links: tuple[str, ...] = ()
    links_error: str | None = None
    console_error: str | None = None
    robot_age_ms: int | None = None
    supervisor_service: str | None = None
    hil_on: bool = False
    router_health: str | None = None
    router_error: str | None = None


@dataclass
class Verdict:
    """Решение по одному опросу: что перезапустить (или ничего) и что написать в журнал."""

    action: str | None = None
    lines: list[str] = field(default_factory=list)


class _Journal:
    """Строка в журнал при смене состояния и раз в ``every_s``, пока состояние держится."""

    def __init__(self, every_s: float) -> None:
        self._every_s = every_s
        self._topic = ""
        self._topic_at = 0.0

    def say(self, verdict: Verdict, now: float, topic: str, text: str) -> None:
        if topic != self._topic or now - self._topic_at >= self._every_s:
            verdict.lines.append(text)
            self._topic = topic
            self._topic_at = now

    def force(self, verdict: Verdict, now: float, topic: str, text: str) -> None:
        verdict.lines.append(text)
        self._topic = topic
        self._topic_at = now


class _Attempts:
    """Перезапуски в одной беде: не чаще раза в ``cooldown_s``, не больше ``max_attempts``."""

    def __init__(self, settings: Settings) -> None:
        self._settings = settings
        self.count = 0
        self.last: float | None = None

    def blocked(self, now: float) -> str | None:
        """Почему перезапускать нельзя сейчас; ``None`` — можно."""
        if self.count >= self._settings.max_attempts:
            return "gave_up"
        if self.last is not None and now - self.last < self._settings.cooldown_s:
            return "cooldown"
        return None

    def wait_left(self, now: float) -> float:
        return 0.0 if self.last is None else max(0.0, self._settings.cooldown_s - (now - self.last))

    def take(self, now: float) -> int:
        self.count += 1
        self.last = now
        return self.count

    def reset(self) -> None:
        self.count = 0


class RouterGuard:
    """Роутер площадки завис (healthcheck ``unhealthy``) — перезапустить."""

    def __init__(self, settings: Settings, journal: _Journal) -> None:
        self._settings = settings
        self._journal = journal
        self._attempts = _Attempts(settings)
        self._unhealthy_since: float | None = None

    def step(self, now: float, seen: Observation, verdict: Verdict) -> bool:
        """``True`` — роутер нездоров или запускается: о воротах в этом опросе думать рано."""
        health = seen.router_health
        if health == "unhealthy":
            self._on_unhealthy(now, verdict)
            return True
        self._unhealthy_since = None
        if health == "healthy":
            if self._attempts.count and self._attempts.last is not None:
                self._journal.force(
                    verdict,
                    now,
                    "router_ok",
                    f"роутер снова здоров через {now - self._attempts.last:.0f} с после перезапуска"
                    f" (попытка {self._attempts.count})",
                )
            self._attempts.reset()
            return False
        if health == "starting":
            self._journal.say(
                verdict, now, "router_starting", "роутер площадки запускается (healthcheck starting) — жду"
            )
            return True
        self._journal.say(
            verdict,
            now,
            "router_unknown",
            f"состояние роутера неизвестно ({seen.router_error}) — о воротах сужу без него",
        )
        return False

    def _on_unhealthy(self, now: float, verdict: Verdict) -> None:
        if self._unhealthy_since is None:
            self._unhealthy_since = now
        stalled = now - self._unhealthy_since
        head = f"роутер площадки не отвечает на healthcheck {stalled:.0f} с"
        blocked = self._attempts.blocked(now)
        if stalled < self._settings.router_stall_s:
            self._journal.say(verdict, now, "router_wait", f"{head} — жду {self._settings.router_stall_s:.0f} с")
        elif blocked == "gave_up":
            self._journal.say(
                verdict,
                now,
                "router_gave_up",
                f"{head} — {self._attempts.count} перезапуска не помогли: больше не трогаю, нужен человек",
            )
        elif blocked == "cooldown":
            self._journal.say(
                verdict,
                now,
                "router_cooldown",
                f"{head} — следующий перезапуск роутера не раньше чем через {self._attempts.wait_left(now):.0f} с",
            )
        else:
            attempt = self._attempts.take(now)
            verdict.action = ACTION_ROUTER
            self._journal.force(
                verdict,
                now,
                "router_restart",
                f"{head} — перезапускаю роутер (попытка {attempt} из {self._settings.max_attempts})",
            )


class GateGuard:
    """Связь шлюза с воротами есть, а робота у консоли нет — перезапустить ворота."""

    def __init__(self, settings: Settings, journal: _Journal) -> None:
        self._settings = settings
        self._journal = journal
        self._attempts = _Attempts(settings)
        self._born: dict[str, float] = {}
        self._births: list[float] = []
        self._trouble_since: float | None = None
        self._hil_seen_at: float | None = None

    def step(self, now: float, seen: Observation, verdict: Verdict) -> None:
        hil_ago = self._hil_ago(now, seen)
        if seen.links_error is not None:
            self._trouble_since = None
            self._journal.say(verdict, now, "no_links_info", f"{seen.links_error} — ворота не трогаю")
            return
        self._track(now, seen.links)
        if not seen.links:
            self._trouble_since = None
            self._journal.say(
                verdict,
                now,
                "no_link",
                "нет связи шлюза робота с воротами — ворота не трогаю: робот выключен, нет сети или шлюз завис (лечится"
                f" на Main Pi: docker restart zenoh-site-gateway); новых соединений за {self._window_text()}:"
                f" {len(self._births)}",
            )
            return
        if len(seen.links) > 1:
            self._trouble_since = None
            self._journal.say(
                verdict,
                now,
                "many",
                f"соединений шлюзов с воротами {len(seen.links)}: перезапуск ворот оборвал бы все — только журнал",
            )
            return
        if seen.console_error is not None:
            self._trouble_since = None
            self._journal.say(
                verdict,
                now,
                "no_console",
                f"консоль не ответила ({seen.console_error}) — не знаю, слышен ли робот; ворота не трогаю",
            )
            return
        trouble = trouble_text(seen.robot_age_ms, seen.supervisor_service, hil_ago is not None)
        if trouble is None:
            self._on_robot_ok(verdict, now, seen, hil_ago)
        else:
            self._on_trouble(verdict, now, trouble)

    def _hil_ago(self, now: float, seen: Observation) -> float | None:
        """Сколько секунд назад консоль видела стенд HIL; ``None`` — не видела или это было ``hil_grace_s`` и раньше.

        Между прогонами стенда сим перезапускается: ``/hil/state`` молчит 50–60 с, одометрия — на секунды дольше
        (22.12.2026 08:39–08:45Z). Пока стенд был недавно, молчание одометрии — тоже стенд.
        """
        if seen.hil_on:
            self._hil_seen_at = now
        if self._hil_seen_at is None or now - self._hil_seen_at >= self._settings.hil_grace_s:
            return None
        return now - self._hil_seen_at

    def _track(self, now: float, links: tuple[str, ...]) -> None:
        """Возраст соединений: новое соединение (новый порт ворот) — новый сеанс шлюза."""
        for link in links:
            if link not in self._born:
                self._born[link] = now
                self._births.append(now)
        for link in [known for known in self._born if known not in links]:
            del self._born[link]
        oldest = now - self._settings.report_every_s
        self._births = [born for born in self._births if born >= oldest]

    def _on_robot_ok(self, verdict: Verdict, now: float, seen: Observation, hil_ago: float | None) -> None:
        self._trouble_since = None
        link_age = now - min(self._born.values())
        if hil_ago is not None and trouble_text(seen.robot_age_ms, seen.supervisor_service) is not None:
            where = (
                "робот на стенде HIL (консоль слышит /hil/state)"
                if seen.hil_on
                else f"стенд HIL был {hil_ago:.0f} с назад (сим перезапускается между прогонами или стенд снимают)"
            )
            self._journal.say(
                verdict,
                now,
                "hil",
                f"{where}: одометрия молчит по замыслу стенда, служба руля видна; соединение шлюза видно"
                f" {link_age:.0f} с — ворота не трогаю",
            )
            return
        if self._attempts.count and self._attempts.last is not None:
            self._journal.force(
                verdict,
                now,
                "robot_ok",
                f"робот снова слышен и служба руля видна через {now - self._attempts.last:.0f} с после перезапуска"
                f" ворот (попытка {self._attempts.count})",
            )
        else:
            self._journal.say(
                verdict,
                now,
                "robot_ok",
                f"робот слышен (одометрия {seen.robot_age_ms} мс назад), служба руля видна; соединение шлюза видно"
                f" {link_age:.0f} с",
            )
        self._attempts.reset()

    def _on_trouble(self, verdict: Verdict, now: float, trouble: str) -> None:
        settings = self._settings
        if self._trouble_since is None:
            self._trouble_since = now
        lasting = now - self._trouble_since
        link_age = now - min(self._born.values())
        head = f"{trouble} {lasting:.0f} с, соединение шлюза видно {link_age:.0f} с"
        blocked = self._attempts.blocked(now)
        if link_age < settings.session_min_s or lasting < settings.silence_s:
            self._journal.say(
                verdict,
                now,
                "waiting",
                f"{head} — жду: ворота перезапускаю после {settings.silence_s:.0f} с такой беды при соединении"
                f" не моложе {settings.session_min_s:.0f} с",
            )
        elif blocked == "gave_up":
            self._journal.say(
                verdict,
                now,
                "gave_up",
                f"{head} — {self._attempts.count} перезапуска ворот не помогли: больше не трогаю, нужен человек"
                " (docs/runbooks/quest-site-probe.md, раздел 3.8)",
            )
        elif blocked == "cooldown":
            self._journal.say(
                verdict,
                now,
                "cooldown",
                f"{head} — следующий перезапуск ворот не раньше чем через {self._attempts.wait_left(now):.0f} с",
            )
        else:
            attempt = self._attempts.take(now)
            verdict.action = ACTION_GATE
            self._journal.force(
                verdict, now, "restart", f"{head} — перезапускаю ворота (попытка {attempt} из {settings.max_attempts})"
            )

    def _window_text(self) -> str:
        return f"{self._settings.report_every_s / 60:.0f} мин"


def trouble_text(robot_age_ms: int | None, supervisor_service: str | None, hil_on: bool = False) -> str | None:
    """Что не так с роботом у консоли; ``None`` — всё в порядке. На стенде HIL одометрия не в счёт (#6565)."""
    if not hil_on and (robot_age_ms is None or robot_age_ms < 0):
        return "консоль не слышала робота ни разу"
    if not hil_on and robot_age_ms is not None and robot_age_ms > ROBOT_SILENT_MS:
        return f"робот молчит (одометрия {robot_age_ms / 1000:.0f} с назад)"
    if supervisor_service == "missing":
        return "служба руля supervisor/execute консоли не видна"
    return None


class Watchdog:
    """Решение без ввода-вывода. Время — монотонные секунды опроса."""

    def __init__(self, settings: Settings) -> None:
        journal_router = _Journal(settings.report_every_s)
        journal_gate = _Journal(settings.report_every_s)
        self._router = RouterGuard(settings, journal_router)
        self._gate = GateGuard(settings, journal_gate)

    def step(self, now: float, seen: Observation) -> Verdict:
        verdict = Verdict()
        if not self._router.step(now, seen, verdict):
            self._gate.step(now, seen, verdict)
        return verdict


def _decode_address(text: str) -> str:
    """``0100007F:1D1A`` из /proc/net/tcp → ``127.0.0.1:7450``."""
    address, port = text.split(":")
    octets = [str(int(address[index : index + 2], 16)) for index in range(len(address) - 2, -2, -2)]
    return f"{'.'.join(octets)}:{int(port, 16)}"


def parse_links(text: str, port: int) -> tuple[str, ...]:
    """Строки /proc/net/tcp → удалённые концы установленных соединений с локальным портом ``port``."""
    links = []
    for line in text.splitlines()[1:]:
        parts = line.split()
        if len(parts) < 4 or parts[3] != TCP_ESTABLISHED or ":" not in parts[1]:
            continue
        if int(parts[1].rsplit(":", 1)[1], 16) == port:
            links.append(_decode_address(parts[2]))
    return tuple(sorted(links))


def parse_console_health(payload: object) -> tuple[int, str]:
    """Ответ ``/healthz`` консоли → (сколько мс назад слышен робот, состояние службы руля)."""
    robot = payload.get("robot") if isinstance(payload, dict) else None
    if not isinstance(robot, dict):
        raise ValueError("в /healthz консоли нет поля robot — консоль старше #5847?")
    age_ms = robot.get("age_ms")
    service = robot.get("supervisor_service")
    if not isinstance(age_ms, int) or isinstance(age_ms, bool) or not isinstance(service, str):
        raise ValueError(f"поле robot в /healthz не по форме: {str(robot)[:120]}")
    return age_ms, service


def parse_console_hil(payload: object) -> bool:
    """Поле ``hil`` ответа ``/healthz`` (#6565): робот на стенде HIL. Нет поля (консоль старше), не по форме — нет."""
    hil = payload.get("hil") if isinstance(payload, dict) else None
    return isinstance(hil, dict) and hil.get("on") is True


def fetch_json(url: str, timeout: float) -> object:
    with urllib.request.urlopen(url, timeout=timeout) as response:  # noqa: S310 — консоль на петлевом адресе
        return json.loads(response.read().decode("utf-8"))


class GateError(RuntimeError):
    """Docker не выполнил команду над контейнером."""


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


class DockerContainer:
    """Один названный контейнер через Docker Engine API: осмотреть, остановить, запустить, перезапустить."""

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

    def state(self) -> dict:
        return json.loads(self._call("GET", "json", (200,)).decode("utf-8")).get("State") or {}

    def health(self) -> str:
        """``healthy`` / ``unhealthy`` / ``starting``; ``stopped`` — не запущен; ``none`` — без healthcheck."""
        state = self.state()
        if not state.get("Running"):
            return "stopped"
        return (state.get("Health") or {}).get("Status") or "none"

    def stop(self) -> None:
        self._call("POST", f"stop?t={STOP_WAIT_S}", (204, 304))

    def start(self) -> None:
        self._call("POST", "start", (204, 304))

    def restart(self) -> None:
        self._call("POST", f"restart?t={STOP_WAIT_S}", (204,))


def observe(
    config: Config,
    router: DockerContainer,
    fetch: Callable[[str, float], object] = fetch_json,
    read_text: Callable[[str], str] = lambda path: Path(path).read_text(encoding="ascii"),
) -> Observation:
    """Один опрос. Не бросает: неответ и ответ не по форме — поля ``*_error``."""
    values: dict = {}
    try:
        values["links"] = parse_links(read_text(config.proc_net_tcp), config.link_port)
    except (OSError, ValueError) as error:
        values["links_error"] = f"соединения шлюзов не прочитаны: {type(error).__name__}: {error}"[:300]
    try:
        payload = fetch(config.console_health, HTTP_TIMEOUT_S)
        values["robot_age_ms"], values["supervisor_service"] = parse_console_health(payload)
        values["hil_on"] = parse_console_hil(payload)
    except (OSError, ValueError) as error:
        values["console_error"] = f"{type(error).__name__}: {error}"[:300]
    try:
        health = router.health()
        values["router_health"] = health if health in ("healthy", "unhealthy", "starting") else None
        if values["router_health"] is None:
            values["router_error"] = f"контейнер {router.container}: {health}"
    except (OSError, ValueError, GateError) as error:
        values["router_error"] = f"{type(error).__name__}: {error}"[:300]
    return Observation(**values)


def restart_gate(
    gate: DockerContainer,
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


def restart_router(router: DockerContainer, log: Callable[[str], None]) -> bool:
    try:
        router.restart()
    except (OSError, GateError) as error:
        log(f"роутер {router.container} не перезапустился: {error} — руками: docker restart {router.container}")
        return False
    log(f"роутер {router.container} перезапущен")
    return True


def _number(env: Mapping[str, str], name: str, default: float) -> float:
    raw = env.get(name, "")
    if raw == "":
        return default
    try:
        value = float(raw)
    except ValueError:
        raise ValueError(f"{name}={raw!r} — нужно число") from None
    if not value > 0:
        raise ValueError(f"{name}={raw!r} — нужно больше нуля")
    return value


def _integer(env: Mapping[str, str], name: str, default: int) -> int:
    value = _number(env, name, default)
    if value != int(value):
        raise ValueError(f"{name}={value:g} — нужно целое")
    return int(value)


@dataclass(frozen=True)
class Config:
    """Окружение сторожа. Неверное значение — отказ, а не старт с чужим умолчанием."""

    mode: str = "restart"
    gate: str = DEFAULT_GATE
    router: str = DEFAULT_ROUTER
    link_port: int = DEFAULT_LINK_PORT
    console_health: str = DEFAULT_CONSOLE_HEALTH
    proc_net_tcp: str = DEFAULT_PROC_NET_TCP
    socket_path: str = DEFAULT_SOCKET
    heartbeat: str = DEFAULT_HEARTBEAT
    poll_s: float = 5.0
    hold_s: float = 4.0
    settings: Settings = field(default_factory=Settings)

    @classmethod
    def from_env(cls, env: Mapping[str, str]) -> Config:
        mode = env.get("SITE_WATCHDOG_MODE") or "restart"
        if mode not in MODES:
            raise ValueError(f"SITE_WATCHDOG_MODE={mode!r} — нужно restart или log")
        console_health = env.get("SITE_CONSOLE_HEALTH_URL") or DEFAULT_CONSOLE_HEALTH
        if not console_health.startswith(("http://127.0.0.1:", "http://localhost:")):
            raise ValueError(
                f"SITE_CONSOLE_HEALTH_URL={console_health!r} — консоль этой машины, http://127.0.0.1:<порт>/…"
            )
        link_port = _integer(env, "SITE_GATE_LINK_PORT", DEFAULT_LINK_PORT)
        if link_port > 65535:
            raise ValueError(f"SITE_GATE_LINK_PORT={link_port} — нужен порт TCP")
        settings = Settings(
            session_min_s=_number(env, "SITE_WATCHDOG_SESSION_MIN_S", 30.0),
            silence_s=_number(env, "SITE_WATCHDOG_SILENCE_S", 60.0),
            router_stall_s=_number(env, "SITE_WATCHDOG_ROUTER_STALL_S", 60.0),
            cooldown_s=_number(env, "SITE_WATCHDOG_COOLDOWN_S", 300.0),
            max_attempts=_integer(env, "SITE_WATCHDOG_MAX_ATTEMPTS", 3),
            hil_grace_s=_number(env, "SITE_WATCHDOG_HIL_GRACE_S", 120.0),
        )
        return cls(
            mode=mode,
            gate=env.get("SITE_GATE_CONTAINER") or DEFAULT_GATE,
            router=env.get("SITE_ROUTER_CONTAINER") or DEFAULT_ROUTER,
            link_port=link_port,
            console_health=console_health,
            proc_net_tcp=env.get("SITE_PROC_NET_TCP") or DEFAULT_PROC_NET_TCP,
            socket_path=env.get("DOCKER_SOCKET") or DEFAULT_SOCKET,
            heartbeat=env.get("SITE_WATCHDOG_HEARTBEAT") or DEFAULT_HEARTBEAT,
            poll_s=_number(env, "SITE_WATCHDOG_POLL_S", 5.0),
            hold_s=_number(env, "SITE_WATCHDOG_HOLD_S", 4.0),
            settings=settings,
        )

    def describe(self) -> str:
        settings = self.settings
        return (
            f"сторож площадки: ворота {self.gate}, роутер {self.router}, соединения шлюзов — порт {self.link_port},"
            f" консоль {self.console_health}, режим {self.mode}; ворота — после {settings.silence_s:g} с без робота"
            f" при соединении не моложе {settings.session_min_s:g} с (пауза {self.hold_s:g} с), роутер — после"
            f" {settings.router_stall_s:g} с unhealthy; не чаще раза в {settings.cooldown_s:g} с, не больше"
            f" {settings.max_attempts} раз на беду; стенд HIL прощает молчание одометрии ещё {settings.hil_grace_s:g} с"
        )


def log_line(text: str) -> None:
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    print(f"{stamp} {text}", flush=True)


def _touch(path: str) -> None:
    try:
        Path(path).write_text(f"{time.time():.0f}\n", encoding="utf-8")
    except OSError:
        pass


def act(
    config: Config,
    action: str,
    gate: DockerContainer,
    router: DockerContainer,
    log: Callable[[str], None],
    restart_gate_fn: Callable[[DockerContainer, float, Callable[[str], None]], bool] = restart_gate,
    restart_router_fn: Callable[[DockerContainer, Callable[[str], None]], bool] = restart_router,
) -> None:
    if config.mode != "restart":
        log("режим log (SITE_WATCHDOG_MODE): ничего не перезапускаю")
    elif action == ACTION_GATE:
        restart_gate_fn(gate, config.hold_s, log)
    elif action == ACTION_ROUTER:
        restart_router_fn(router, log)


def run(
    config: Config,
    gate: DockerContainer,
    router: DockerContainer,
    stop: threading.Event,
    log: Callable[[str], None] = log_line,
    look: Callable[[], Observation] | None = None,
    clock: Callable[[], float] = time.monotonic,
    do: Callable[[str], None] | None = None,
) -> None:
    """Цикл опроса до сигнала stop. Перезапуск, начатый до сигнала, доводится до конца."""
    watchdog = Watchdog(config.settings)
    look = look or (lambda: observe(config, router))
    do = do or (lambda action: act(config, action, gate, router, log))
    while not stop.is_set():
        verdict = watchdog.step(clock(), look())
        for line in verdict.lines:
            log(line)
        if verdict.action is not None:
            do(verdict.action)
        _touch(config.heartbeat)
        stop.wait(config.poll_s)


def main() -> int:
    try:
        config = Config.from_env(os.environ)
    except ValueError as error:
        print(f"❌ ОШИБКА: {error}", file=sys.stderr)
        return 2
    gate = DockerContainer(config.gate, config.socket_path)
    router = DockerContainer(config.router, config.socket_path)
    log_line(config.describe())
    if config.mode == "restart":
        try:
            states = {container.container: container.health() for container in (gate, router)}
        except (OSError, GateError, ValueError) as error:
            print(
                f"❌ ОШИБКА: нет доступа к Docker ({config.socket_path}) или к контейнерам стека: {error}",
                file=sys.stderr,
            )
            return 1
        log_line("контейнеры: " + ", ".join(f"{name} — {state}" for name, state in states.items()))
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    run(config, gate, router, stop)
    log_line("сторож остановлен")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

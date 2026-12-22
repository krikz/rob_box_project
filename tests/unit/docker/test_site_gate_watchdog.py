"""Сторож площадки (#5847): docker/site/scripts/site_gate_watchdog.py и его сервис в compose.site.yaml.

Две беды. Связь шлюза робота с воротами есть, а консоль робота не слышит или не видит его службу руля (15.12.2026,
06:08–06:42Z) — лечит перезапуск ворот. Роутер площадки завис (zenohd 1.10 под опросом админки во время объявлений,
eclipse-zenoh/zenoh#2581; 15.12.2026 13:25–13:45Z) — лечит перезапуск роутера.

Ошибиться сторожу можно в две стороны: промолчать, когда площадка осталась без робота, и дёргать ворота или роутер,
когда беда не здесь (робот выключен, шлюз завис, сеть дребезжит, консоль лежит) — каждый перезапуск рвёт линк робота.
Тесты держат обе стороны, частоту, предел попыток, строки журнала, то, что админку роутера сторож не трогает, и то, что
сервис в стеке смотрит туда же, куда настроены роутер, ворота и консоль.
"""

from __future__ import annotations

import ast
import importlib.util
import json
import re
import socket
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SITE = REPO / "docker" / "site"
SCRIPT = SITE / "scripts" / "site_gate_watchdog.py"
COMPOSE = SITE / "compose.site.yaml"
ROUTER_CONFIG = SITE / "config" / "zenoh_site_router.json5"
QUEST = REPO / "src" / "rob_box_quest" / "rob_box_quest"


def _load():
    spec = importlib.util.spec_from_file_location("site_gate_watchdog", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


wd = _load()

# /proc/net/tcp katana в сети хоста (формат ядра): слушающий ws-порт роутера, его конец соединения с воротами,
# конец ворот, соединение консоли с tcp-портом роутера и чужое соединение.
PROC_NET_TCP = """\
  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode
   0: 0100007F:1D1A 00000000:0000 0A 00000000:00000000 00:00000000 00000000     0        0 4101 1 0000000000000000
   1: 0100007F:1D1A 0100007F:A5C0 01 00000000:00000000 00:00000000 00000000     0        0 4102 1 0000000000000000
   2: 0100007F:A5C0 0100007F:1D1A 01 00000000:00000000 00:00000000 00000000     0        0 4103 1 0000000000000000
   3: 0100007F:1D17 0100007F:8822 01 00000000:00000000 00:00000000 00000000     0        0 4104 1 0000000000000000
   4: 7A02A8C0:01BB 6502A8C0:D431 01 00000000:00000000 00:00000000 00000000     0        0 4105 1 0000000000000000
   5: 0100007F:1D1A 0100007F:B000 06 00000000:00000000 00:00000000 00000000     0        0 4106 1 0000000000000000
"""
GATE_LINK = "127.0.0.1:42432"


def _healthz(age_ms: int = 40, service: str = "ok") -> dict:
    return {
        "status": "ok",
        "sessions_active": 0,
        "server_version": "0.1.0",
        "robot": {"age_ms": age_ms, "supervisor_service": service},
    }


# --- соединения шлюзов из /proc/net/tcp ---


def test_gate_link_is_the_routers_end_of_an_established_connection_on_the_link_port() -> None:
    """Слушающий сокет, конец ворот, соединение консоли и TIME_WAIT — не шлюзы."""
    assert wd.parse_links(PROC_NET_TCP, 7450) == (GATE_LINK,)


def test_addresses_are_decoded_from_the_kernel_format() -> None:
    assert wd._decode_address("0100007F:1D1A") == "127.0.0.1:7450"
    assert wd._decode_address("7A02A8C0:01BB") == "192.168.2.122:443"


def test_no_gateway_means_no_link_and_two_gateways_mean_two() -> None:
    header = PROC_NET_TCP.splitlines()[0]
    assert wd.parse_links(header + "\n", 7450) == ()
    second = "   6: 0100007F:1D1A 0100007F:C000 01 00000000:00000000 00:00000000 00000000 0 0 4107 1 0\n"
    assert len(wd.parse_links(PROC_NET_TCP + second, 7450)) == 2


# --- /healthz консоли ---


def test_console_health_gives_the_robot_age_and_the_service_state() -> None:
    assert wd.parse_console_health(_healthz(1234, "missing")) == (1234, "missing")


@pytest.mark.parametrize(
    "payload",
    [
        {"status": "ok", "sessions_active": 0},
        {"robot": {"age_ms": "12", "supervisor_service": "ok"}},
        {"robot": {"age_ms": True, "supervisor_service": "ok"}},
        {"robot": {"age_ms": 12}},
        ["robot"],
    ],
    ids=["консоль без поля robot", "возраст строкой", "возраст bool", "без службы", "список"],
)
def test_console_health_out_of_shape_is_an_error(payload: object) -> None:
    with pytest.raises(ValueError):
        wd.parse_console_health(payload)


@pytest.mark.parametrize(
    ("payload", "on"),
    [
        ({**_healthz(), "hil": {"on": True, "world": "building_recess", "since": 1797550000.0}}, True),
        ({**_healthz(), "hil": {"on": False, "world": None, "since": None}}, False),
        (_healthz(), False),
        ({**_healthz(), "hil": {"on": "true"}}, False),
        ({**_healthz(), "hil": True}, False),
        (["hil"], False),
    ],
    ids=["стенд", "стенда нет", "консоль старше #6565", "on строкой", "hil не словарь", "список"],
)
def test_console_hil_field_is_read_defensively(payload: object, on: bool) -> None:
    """Стенд — только явное ``hil.on is True``: что угодно другое — обычные правила (#6565)."""
    assert wd.parse_console_hil(payload) is on


# --- опрос ---


class FakeRouter:
    container = "zenoh-site-router"

    def __init__(self, health: str = "healthy", error: Exception | None = None) -> None:
        self._health = health
        self._error = error

    def health(self) -> str:
        if self._error is not None:
            raise self._error
        return self._health


def test_observe_reads_links_console_and_router_without_the_router_admin_space() -> None:
    asked = []

    def fetch(url: str, timeout: float) -> object:
        asked.append(url)
        return _healthz(55, "ok")

    seen = wd.observe(wd.Config(), FakeRouter("healthy"), fetch=fetch, read_text=lambda path: PROC_NET_TCP)
    assert seen == wd.Observation(links=(GATE_LINK,), robot_age_ms=55, supervisor_service="ok", router_health="healthy")
    assert asked == ["http://127.0.0.1:8766/healthz"]


def test_observe_takes_the_hil_stand_from_the_same_answer() -> None:
    asked = []

    def fetch(url: str, timeout: float) -> object:
        asked.append(url)
        return {**_healthz(68000, "ok"), "hil": {"on": True, "world": "building_recess", "since": 1.0}}

    seen = wd.observe(wd.Config(), FakeRouter("healthy"), fetch=fetch, read_text=lambda path: PROC_NET_TCP)
    assert seen.hil_on is True and seen.robot_age_ms == 68000
    assert len(asked) == 1, "одно обращение к консоли за опрос"


def test_observe_turns_every_failure_into_an_error_field() -> None:
    def fetch(url: str, timeout: float) -> object:
        raise ConnectionRefusedError("refused")

    def read_text(path: str) -> str:
        raise PermissionError("denied")

    seen = wd.observe(wd.Config(), FakeRouter(error=wd.GateError("HTTP 404")), fetch=fetch, read_text=read_text)
    assert "PermissionError" in seen.links_error and "ConnectionRefusedError" in seen.console_error
    assert seen.router_health is None and "HTTP 404" in seen.router_error


def test_router_without_healthcheck_or_stopped_is_unknown() -> None:
    for state in ("none", "stopped"):
        seen = wd.observe(
            wd.Config(), FakeRouter(state), fetch=lambda u, t: _healthz(), read_text=lambda p: PROC_NET_TCP
        )
        assert seen.router_health is None and state in seen.router_error


# --- решение сторожа: мир с опросом раз в 5 с ---


class World:
    """Площадка глазами сторожа. Перезапуск ворот: 10 с без соединения, потом новое (новый порт ворот).

    heal_on=k — после k-го перезапуска ворот робот снова слышен через 25 с; healthy — промежутки, когда робот слышен
    и служба видна сама; trouble — какая беда в остальное время: робот молчит или служба не видна.
    """

    def __init__(
        self,
        heal_on: int | None = None,
        healthy: tuple[tuple[float, float], ...] = (),
        link_from: float = 0.0,
        trouble: str = "silent",
        hil: tuple[tuple[float, float], ...] = (),
    ) -> None:
        self.port = 50000
        self.down_until = -1.0
        self.restarts: list[float] = []
        self.heal_on = heal_on
        self.healed_at: float | None = None
        self.healthy = healthy
        self.link_from = link_from
        self.trouble = trouble
        self.hil = hil

    def robot_ok(self, now: float) -> bool:
        return (self.healed_at is not None and now >= self.healed_at) or any(a <= now < b for a, b in self.healthy)

    def look(self, now: float) -> object:
        linked = now >= self.link_from and now >= self.down_until
        links = (f"127.0.0.1:{self.port}",) if linked else ()
        hil_on = any(a <= now < b for a, b in self.hil)
        if self.robot_ok(now):
            return wd.Observation(
                links=links, robot_age_ms=40, supervisor_service="ok", router_health="healthy", hil_on=hil_on
            )
        if self.trouble == "missing":
            return wd.Observation(
                links=links, robot_age_ms=40, supervisor_service="missing", router_health="healthy", hil_on=hil_on
            )
        service = "ok" if self.trouble == "silent_on_stand" else "unknown"
        return wd.Observation(
            links=links,
            robot_age_ms=int(now * 1000) + 60000,
            supervisor_service=service,
            router_health="healthy",
            hil_on=hil_on,
        )

    def act(self, now: float, action: str) -> None:
        assert action == wd.ACTION_GATE
        self.restarts.append(now)
        self.port += 1
        self.down_until = now + 10
        if self.heal_on == len(self.restarts):
            self.healed_at = now + 25


def _drive(world, until: float, settings=None, poll: float = 5.0) -> list[tuple[float, str]]:
    watchdog = wd.Watchdog(settings or wd.Settings())
    lines = []
    now = 0.0
    while now <= until:
        verdict = watchdog.step(now, world.look(now))
        lines.extend((now, line) for line in verdict.lines)
        if verdict.action is not None:
            world.act(now, verdict.action)
        now += poll
    return lines


def test_healthy_link_is_never_touched_and_reported_every_ten_minutes() -> None:
    world = World(healthy=((0.0, 1e9),))
    lines = _drive(world, 3600)
    assert world.restarts == []
    assert [at for at, _ in lines] == [0, 600, 1200, 1800, 2400, 3000, 3600]
    assert lines[0][1].startswith("робот слышен (одометрия 40 мс назад), служба руля видна")
    assert "соединение шлюза видно 600 с" in lines[1][1]


def test_link_without_robot_gets_the_gate_restarted_after_a_minute_and_heals() -> None:
    """Случай 15.12.2026 06:08Z: соединение ворот живо, робота консоль не слышит. Перезапуск — через 60 с, не 34 мин."""
    world = World(heal_on=1)
    lines = _drive(world, 900)
    assert world.restarts == [60]
    restart_line = next(line for at, line in lines if at == 60)
    assert restart_line.startswith("робот молчит (одометрия ")
    assert "60 с, соединение шлюза видно 60 с — перезапускаю ворота (попытка 1 из 3)" in restart_line
    healed = [line for _, line in lines if "снова слышен" in line]
    assert healed == ["робот снова слышен и служба руля видна через 25 с после перезапуска ворот (попытка 1)"]


def test_missing_service_with_a_heard_robot_also_gets_the_gate_restarted() -> None:
    """Случай 14.12.2026: темы идут, а службы руля у площадки нет (#5772, #5817)."""
    world = World(heal_on=1, trouble="missing")
    lines = _drive(world, 600)
    assert world.restarts == [60]
    assert any(line.startswith("служба руля supervisor/execute консоли не видна 60 с") for _, line in lines)


def test_normal_reconnect_is_not_trouble() -> None:
    """Связь открылась, робот слышен через 15 с (стенд: все службы за ≤ 15 с) — ворота не трогаем."""
    world = World(healthy=((15.0, 1e9),))
    lines = _drive(world, 600)
    assert world.restarts == []
    assert "жду" in lines[0][1] and "робот слышен" in lines[1][1]


def test_flapping_link_is_never_restarted() -> None:
    """Соединение живёт по 20 с (Wi-Fi рвётся): ворота тут ни при чём, перезапуск только добавит обрывов."""

    class Flapping(World):
        def look(self, now: float) -> object:
            self.port = 50000 + int(now // 20)
            return super().look(now)

    world = Flapping()
    lines = _drive(world, 1800)
    assert world.restarts == []
    assert len(lines) <= 4, lines


def test_without_a_link_only_the_journal_speaks() -> None:
    """Робот выключен или шлюз завис (как 09:46–11:09Z 15.12): ворота не трогаем, пишем причину и как лечить."""
    world = World(link_from=1e9)
    lines = _drive(world, 3600)
    assert world.restarts == []
    assert [at for at, _ in lines] == [0, 600, 1200, 1800, 2400, 3000, 3600]
    assert "нет связи шлюза робота с воротами" in lines[0][1] and "docker restart zenoh-site-gateway" in lines[0][1]


def test_trouble_is_counted_only_while_the_link_lives() -> None:
    """Робот включился через 5 минут: ему даётся минута от появления соединения, а не от старта сторожа."""
    world = World(link_from=300.0)
    _drive(world, 400)
    assert world.restarts == [360]


def test_restarts_are_spaced_limited_and_then_a_human_is_called() -> None:
    world = World()
    lines = _drive(world, 3600)
    assert world.restarts == [60, 360, 660], "не чаще раза в 5 минут и не больше трёх раз на одну беду"
    gave_up = [at for at, line in lines if "нужен человек" in line]
    assert gave_up == [730, 1330, 1930, 2530, 3130]
    assert "3 перезапуска ворот не помогли" in next(line for at, line in lines if at == 730)
    assert any("следующий перезапуск ворот не раньше чем через" in line for _, line in lines)


def test_new_trouble_after_recovery_gets_fresh_attempts() -> None:
    """Беда кончилась (человек перезапустил шлюз, робот слышен) — следующая беда снова получает три попытки."""
    world = World(healthy=((1000.0, 2000.0),))
    _drive(world, 3600)
    assert world.restarts == [60, 360, 660, 2060, 2360, 2660]


def test_robot_on_the_hil_stand_is_not_a_link_failure() -> None:
    """20.12.2026 13:16:29–13:17:47Z: на стенде ``ros2-control`` робота стоит, одометрии нет дольше минуты — сторож
    перезапустил ворота. Консоль знает, что робот на стенде (``/hil/state``): ворота не трогаем, пока стенд (#6565)."""
    world = World(healthy=((0.0, 30.0), (900.0, 1e9)), trouble="silent_on_stand", hil=((40.0, 900.0),))
    lines = _drive(world, 1200)
    assert world.restarts == []
    assert any("робот на стенде HIL" in line and "ворота не трогаю" in line for _, line in lines)
    # Минута молчания до первого /hil/state (тема приходит не сразу) — тоже не повод: счёт беды начинается заново.
    late = World(healthy=((0.0, 30.0),), trouble="silent_on_stand", hil=((85.0, 1e9),))
    _drive(late, 1200)
    assert late.restarts == []


def test_stand_without_the_steering_service_is_still_trouble() -> None:
    """Невидимая служба руля — беда связи шлюза и на стенде: стенд её не объясняет (#5772)."""
    world = World(heal_on=1, trouble="missing", hil=((0.0, 1e9),))
    lines = _drive(world, 600)
    assert world.restarts == [60]
    assert any(line.startswith("служба руля supervisor/execute консоли не видна 60 с") for _, line in lines)


def test_after_the_stand_silence_counts_again() -> None:
    """Стенд снят, а одометрии нет — обычные правила, но после отсрочки стенда: последний /hil/state в 295 с,
    отсрочка 120 с (до 415 с), затем минута беды — перезапуск ворот в 475 с."""
    world = World(healthy=((0.0, 30.0),), trouble="silent_on_stand", hil=((30.0, 300.0),))
    _drive(world, 600)
    assert world.restarts == [475]


def test_sim_restart_between_stand_runs_is_still_the_stand() -> None:
    """22.12.2026 08:39–08:45Z: между прогонами стенда сим перезапускается — /hil/state молчит 50–60 с, одометрия на
    секунды дольше: на волосок от минуты беды. Пока стенд был недавно — ворота не трогаем (окна по 75 с и 85 с)."""
    runs = ((0.0, 100.0), (175.0, 300.0), (385.0, 500.0), (590.0, 700.0))
    world = World(trouble="silent_on_stand", hil=runs)
    lines = _drive(world, 800)
    assert world.restarts == []
    gap = [line for at, line in lines if 100.0 <= at < 175.0]
    assert gap == [] or all("ворота не трогаю" in line for line in gap)
    assert not any(line.startswith("робот молчит") for _, line in lines)
    # Окно длиннее отсрочки — уже не стенд: минута беды после её конца, как без стенда.
    long_gap = World(trouble="silent_on_stand", hil=((0.0, 100.0), (400.0, 500.0)))
    _drive(long_gap, 400)
    assert long_gap.restarts == [275]


def test_stand_grace_line_says_how_long_ago_the_stand_was() -> None:
    def seen(age_ms: int, service: str = "ok", hil_on: bool = False) -> object:
        return wd.Observation(
            links=(GATE_LINK,), robot_age_ms=age_ms, supervisor_service=service, router_health="healthy", hil_on=hil_on
        )

    watchdog = wd.Watchdog(wd.Settings())
    watchdog.step(0.0, seen(40, hil_on=True))
    watchdog.step(5.0, seen(40))
    line = watchdog.step(10.0, seen(60000)).lines[-1]
    assert line.startswith("стенд HIL был 10 с назад (сим перезапускается между прогонами или стенд снимают)")
    assert line.endswith("— ворота не трогаю")
    # Служба руля пропала — беда и в отсрочке стенда (#5772).
    line = watchdog.step(15.0, seen(40, service="missing")).lines[-1]
    assert line.startswith("служба руля supervisor/execute консоли не видна")


def _steps(observations: list, settings=None) -> list:
    watchdog = wd.Watchdog(settings or wd.Settings())
    return [watchdog.step(float(index * 5), seen) for index, seen in enumerate(observations)]


def test_several_gateways_are_never_cut_together() -> None:
    two = wd.Observation(
        links=("127.0.0.1:1", "127.0.0.1:2"), robot_age_ms=-1, supervisor_service="unknown", router_health="healthy"
    )
    verdicts = _steps([two] * 180)
    assert not any(verdict.action for verdict in verdicts)
    assert verdicts[0].lines == ["соединений шлюзов с воротами 2: перезапуск ворот оборвал бы все — только журнал"]


def test_without_the_console_the_gate_is_not_touched_blindly() -> None:
    blind = wd.Observation(links=(GATE_LINK,), console_error="ConnectionRefusedError: refused", router_health="healthy")
    verdicts = _steps([blind] * 180)
    assert not any(verdict.action for verdict in verdicts)
    assert "консоль не ответила (ConnectionRefusedError: refused)" in verdicts[0].lines[0]


def test_unreadable_links_are_not_a_reason_to_act() -> None:
    blind = wd.Observation(
        links_error="соединения шлюзов не прочитаны: PermissionError",
        robot_age_ms=-1,
        supervisor_service="unknown",
        router_health="healthy",
    )
    verdicts = _steps([blind] * 180)
    assert not any(verdict.action for verdict in verdicts)


def test_stalled_router_is_restarted_after_a_minute_and_the_gate_waits() -> None:
    """Случай 15.12.2026 13:25Z: healthcheck роутера unhealthy, робот консоли не слышен — виноват роутер, не ворота."""
    stalled = wd.Observation(
        links=(GATE_LINK,), robot_age_ms=600000, supervisor_service="unknown", router_health="unhealthy"
    )
    starting = wd.Observation(links=(), robot_age_ms=600000, supervisor_service="unknown", router_health="starting")
    healthy = wd.Observation(links=(GATE_LINK,), robot_age_ms=40, supervisor_service="ok", router_health="healthy")
    verdicts = _steps([stalled] * 13 + [starting] * 3 + [healthy] * 3)
    actions = [(index * 5, verdict.action) for index, verdict in enumerate(verdicts) if verdict.action]
    assert actions == [(60, wd.ACTION_ROUTER)], "только роутер и только через минуту"
    lines = [line for verdict in verdicts for line in verdict.lines]
    assert "роутер площадки не отвечает на healthcheck 60 с — перезапускаю роутер (попытка 1 из 3)" in lines
    assert "роутер снова здоров через 20 с после перезапуска (попытка 1)" in lines


def test_router_restarts_are_spaced_and_limited_too() -> None:
    stalled = wd.Observation(
        links=(GATE_LINK,), robot_age_ms=-1, supervisor_service="unknown", router_health="unhealthy"
    )
    verdicts = _steps([stalled] * 720)
    actions = [index * 5 for index, verdict in enumerate(verdicts) if verdict.action == wd.ACTION_ROUTER]
    assert actions == [60, 360, 660]
    assert not any(verdict.action == wd.ACTION_GATE for verdict in verdicts)


def test_unknown_router_health_does_not_block_the_gate_logic() -> None:
    unknown = wd.Observation(
        links=(GATE_LINK,),
        robot_age_ms=-1,
        supervisor_service="unknown",
        router_error="контейнер zenoh-site-router: none",
    )
    verdicts = _steps([unknown] * 13)
    assert verdicts[12].action == wd.ACTION_GATE
    assert "состояние роутера неизвестно (контейнер zenoh-site-router: none)" in verdicts[0].lines[0]


# --- контейнеры через Docker Engine API ---


class FakeResponse:
    def __init__(self, status: int, body: bytes = b"") -> None:
        self.status = status
        self._body = body

    def read(self) -> bytes:
        return self._body


class FakeConnection:
    def __init__(self, journal: list, status: int, body: bytes = b"") -> None:
        self._journal = journal
        self._response = FakeResponse(status, body)

    def request(self, method: str, path: str) -> None:
        self._journal.append((method, path))

    def getresponse(self) -> FakeResponse:
        return self._response

    def close(self) -> None:
        self._journal.append("close")


def _container(name: str, status: int, body: bytes = b"") -> tuple:
    journal: list = []
    return wd.DockerContainer(name, connect=lambda: FakeConnection(journal, status, body)), journal


def test_container_commands_go_to_the_named_container_only() -> None:
    gate, journal = _container("zenoh-site-gate", 204)
    gate.stop()
    gate.start()
    gate.restart()
    assert [entry for entry in journal if entry != "close"] == [
        ("POST", f"/containers/zenoh-site-gate/stop?t={wd.STOP_WAIT_S}"),
        ("POST", "/containers/zenoh-site-gate/start"),
        ("POST", f"/containers/zenoh-site-gate/restart?t={wd.STOP_WAIT_S}"),
    ]
    assert journal.count("close") == 3, "соединение с Docker закрывается после каждого вызова"


@pytest.mark.parametrize(
    "state,health",
    [
        ({"Running": True, "Health": {"Status": "unhealthy"}}, "unhealthy"),
        ({"Running": True, "Health": {"Status": "healthy"}}, "healthy"),
        ({"Running": True}, "none"),
        ({"Running": False, "Health": {"Status": "unhealthy"}}, "stopped"),
    ],
)
def test_container_health_comes_from_its_state(state: dict, health: str) -> None:
    router, _ = _container("zenoh-site-router", 200, json.dumps({"State": state}).encode())
    assert router.health() == health


def test_already_stopped_or_started_is_fine() -> None:
    gate, _ = _container("zenoh-site-gate", 304)
    gate.stop()
    gate.start()


@pytest.mark.parametrize("status", [404, 409, 500])
def test_docker_refusal_is_an_error(status: int) -> None:
    gate, journal = _container("zenoh-site-gate", status, b'{"message":"No such container"}')
    with pytest.raises(wd.GateError, match=str(status)):
        gate.stop()
    assert journal[-1] == "close"


class FakeGate:
    container = "zenoh-site-gate"

    def __init__(self, stop_fails: bool = False, start_failures: int = 0, restart_fails: bool = False) -> None:
        self.calls: list[str] = []
        self._stop_fails = stop_fails
        self._start_failures = start_failures
        self._restart_fails = restart_fails

    def stop(self) -> None:
        self.calls.append("stop")
        if self._stop_fails:
            raise wd.GateError("POST /containers/zenoh-site-gate/stop: HTTP 500")

    def start(self) -> None:
        self.calls.append("start")
        if self._start_failures:
            self._start_failures -= 1
            raise ConnectionRefusedError("docker.sock")

    def restart(self) -> None:
        self.calls.append("restart")
        if self._restart_fails:
            raise wd.GateError("HTTP 500")


def test_gate_restart_is_stop_pause_start() -> None:
    gate, sleeps, lines = FakeGate(), [], []
    assert wd.restart_gate(gate, 4.0, lines.append, sleep=sleeps.append, clock=iter([0.0, 0.8]).__next__)
    assert gate.calls == ["stop", "start"]
    assert sleeps == [4.0]
    assert lines == ["ворота zenoh-site-gate перезапущены: остановлены за 0.8 с, пауза 4 с, запущены"]


def test_failed_gate_start_is_retried_and_then_called_out_loudly() -> None:
    gate, lines = FakeGate(start_failures=99), []
    assert not wd.restart_gate(gate, 4.0, lines.append, sleep=lambda _: None, clock=iter([0.0, 1.0]).__next__)
    assert gate.calls == ["stop", "start", "start", "start"]
    assert "docker start zenoh-site-gate" in lines[-1] and "НЕ ЗАПУЩЕНЫ" in lines[-1]


def test_gate_that_did_not_stop_is_not_started_again() -> None:
    gate, lines = FakeGate(stop_fails=True), []
    assert not wd.restart_gate(gate, 4.0, lines.append, sleep=lambda _: None, clock=iter([0.0]).__next__)
    assert gate.calls == ["stop"]
    assert "не остановились" in lines[0]


def test_router_restart_says_what_happened() -> None:
    router, lines = FakeGate(), []
    assert wd.restart_router(router, lines.append)
    failing, failed_lines = FakeGate(restart_fails=True), []
    assert not wd.restart_router(failing, failed_lines.append)
    assert lines[-1].endswith("перезапущен") and "docker restart" in failed_lines[-1]


# --- цикл ---


class StopAfter:
    """threading.Event, который «срабатывает» после n шагов цикла."""

    def __init__(self, steps: int) -> None:
        self._left = steps

    def is_set(self) -> bool:
        return self._left <= 0

    def wait(self, _timeout: float) -> None:
        self._left -= 1


@pytest.mark.parametrize("mode", ["restart", "log"])
def test_loop_acts_only_in_restart_mode(mode: str, tmp_path: Path) -> None:
    config = wd.Config(
        mode=mode, heartbeat=str(tmp_path / "alive"), settings=wd.Settings(session_min_s=5, silence_s=10)
    )
    times = iter(float(now) for now in range(0, 1000, 5))
    stuck = wd.Observation(links=(GATE_LINK,), robot_age_ms=-1, supervisor_service="unknown", router_health="healthy")
    gate, router, lines = FakeGate(), FakeGate(), []
    wd.run(
        config,
        gate,
        router,
        StopAfter(4),
        log=lines.append,
        look=lambda: stuck,
        clock=times.__next__,
        do=lambda action: wd.act(
            config, action, gate, router, lines.append, restart_gate_fn=lambda g, h, log: g.calls.append(f"gate {h:g}")
        ),
    )
    assert gate.calls == (["gate 4"] if mode == "restart" else [])
    assert router.calls == []
    assert any("перезапускаю ворота (попытка 1 из 3)" in line for line in lines)
    assert any("режим log" in line for line in lines) == (mode == "log")
    assert (tmp_path / "alive").is_file(), "по этому файлу healthcheck видит, что цикл жив"


def test_router_action_goes_to_the_router() -> None:
    gate, router, lines = FakeGate(), FakeGate(), []
    wd.act(wd.Config(), wd.ACTION_ROUTER, gate, router, lines.append)
    assert router.calls == ["restart"] and gate.calls == []


# --- окружение и стек ---


def _services() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]


def _environment(service: dict) -> dict[str, str]:
    return dict(str(item).partition("=")[::2] for item in service["environment"])


def test_defaults_point_where_the_site_stack_is() -> None:
    config = wd.Config.from_env({})
    router_config = ROUTER_CONFIG.read_text(encoding="utf-8")
    assert f'"ws/127.0.0.1:{config.link_port}"' in router_config, "соединения шлюзов — на ws-порту роутера"
    services = _services()
    assert config.gate == services["zenoh-site-gate"]["container_name"]
    assert config.router == services["zenoh-site-router"]["container_name"]
    quest_ws_port = re.fullmatch(r"\$\{QUEST_WS_PORT:-(\d+)\}", _environment(services["quest"])["WS_PORT"])
    assert quest_ws_port and config.console_health == f"http://127.0.0.1:{quest_ws_port.group(1)}/healthz"
    assert (config.mode, config.poll_s, config.hold_s) == ("restart", 5.0, 4.0)
    assert config.settings == wd.Settings()


@pytest.mark.parametrize(
    "environment,variable",
    [
        ({"SITE_WATCHDOG_MODE": "dry"}, "SITE_WATCHDOG_MODE"),
        ({"SITE_CONSOLE_HEALTH_URL": "http://192.168.2.122:8766/healthz"}, "SITE_CONSOLE_HEALTH_URL"),
        ({"SITE_GATE_LINK_PORT": "70000"}, "SITE_GATE_LINK_PORT"),
        ({"SITE_GATE_LINK_PORT": "74.5"}, "SITE_GATE_LINK_PORT"),
        ({"SITE_WATCHDOG_SILENCE_S": "минута"}, "SITE_WATCHDOG_SILENCE_S"),
        ({"SITE_WATCHDOG_HIL_GRACE_S": "две минуты"}, "SITE_WATCHDOG_HIL_GRACE_S"),
        ({"SITE_WATCHDOG_COOLDOWN_S": "0"}, "SITE_WATCHDOG_COOLDOWN_S"),
        ({"SITE_WATCHDOG_MAX_ATTEMPTS": "2.5"}, "SITE_WATCHDOG_MAX_ATTEMPTS"),
    ],
)
def test_bad_environment_is_refused_by_name(environment: dict[str, str], variable: str) -> None:
    with pytest.raises(ValueError, match=variable):
        wd.Config.from_env(environment)


def test_main_refuses_to_start_with_a_bad_mode(monkeypatch: pytest.MonkeyPatch, capsys) -> None:
    monkeypatch.setenv("SITE_WATCHDOG_MODE", "dry")
    assert wd.main() == 2
    assert "SITE_WATCHDOG_MODE" in capsys.readouterr().err


@pytest.mark.skipif(not hasattr(socket, "AF_UNIX"), reason="нет unix-сокетов")
def test_main_stops_when_docker_is_out_of_reach(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, capsys) -> None:
    monkeypatch.delenv("SITE_WATCHDOG_MODE", raising=False)
    monkeypatch.setenv("DOCKER_SOCKET", str(tmp_path / "нет.sock"))
    assert wd.main() == 1
    assert "нет доступа к Docker" in capsys.readouterr().err


def test_watchdog_never_asks_the_router_admin_space() -> None:
    """Опрос таблиц zenohd 1.10 во время объявлений вешает роутер (eclipse-zenoh/zenoh#2581): 15.12.2026 первая
    версия сторожа опрашивала `@/*/router/queryable/**`, и роутер площадки простоял 19 минут."""
    source = SCRIPT.read_text(encoding="utf-8")
    tree = ast.parse(source)
    module_docstring = tree.body[0].value if isinstance(tree.body[0], ast.Expr) else None
    strings = [
        node.value
        for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, str) and node is not module_docstring
    ]
    assert not [value for value in strings if "@/" in value], "сторож не опрашивает админку роутера"
    code = "\n".join(line for line in source.splitlines() if not line.lstrip().startswith("#"))
    assert ":8002" not in code, "REST роутера сторожу не нужен"


def test_console_healthz_carries_what_the_watchdog_reads() -> None:
    """Поле robot в /healthz консоли — из StatusAggregator.link_health (#5847)."""
    node = (QUEST / "quest_node.py").read_text(encoding="utf-8")
    assert "build_app(self.ws_server, robot_health=self._status.link_health, hil_health=self._hil_state.health)" in node
    status = (QUEST / "streams" / "status.py").read_text(encoding="utf-8")
    # Два поля, которые читает сторож; рядом с ними консоль вправе отдавать и другие (сторож лишних не замечает).
    link_health = status[status.index("def link_health(") :].split("\n    def ", 1)[0]
    assert '"age_ms": self.robot_age_ms(now_monotonic)' in link_health
    assert '"supervisor_service": self.supervisor_service' in link_health
    server = (QUEST / "server" / "ws_server.py").read_text(encoding="utf-8")
    assert 'body["robot"] = robot_health()' in server
    # Стенд HIL (#6565): поле hil — из HilStateRelay.health; сторож читает только hil.on.
    assert 'body["hil"] = hil_health()' in server
    hil_source = (QUEST / "core" / "hil_state.py").read_text(encoding="utf-8")
    assert 'return {"on": on, "world": self._world if on else None, "since": self._since if on else None}' in hil_source
    assert wd.parse_console_health({"robot": {"age_ms": -1, "supervisor_service": "unknown"}}) == (-1, "unknown")
    with_more = {"robot": {"age_ms": 40, "supervisor_service": "ok", "type_mismatch": ["/teleop_heartbeat"]}}
    assert wd.parse_console_health(with_more) == (40, "ok"), "поле, которого сторож не знает, ему не мешает"


def _service() -> dict:
    return _services()["zenoh-site-watchdog"]


def test_watchdog_service_sits_next_to_the_gate() -> None:
    service = _service()
    assert re.fullmatch(r"python:3\.\d+-alpine", service["image"]), service["image"]
    assert service["container_name"] == "zenoh-site-watchdog"
    assert service["network_mode"] == "host", "консоль и соединения ворот — на петлевом адресе этой машины"
    assert service["init"] is True
    assert service["restart"] == "unless-stopped"
    assert service["command"] == ["python3", "/scripts/" + SCRIPT.name]
    assert "./scripts:/scripts:ro" in service["volumes"]
    assert "/var/run/docker.sock:/var/run/docker.sock" in service["volumes"], "ворота и роутер — через Docker"
    assert service["depends_on"]["zenoh-site-router"]["condition"] == "service_healthy"
    assert set(service["logging"]["options"]) == {"max-size", "max-file"}


def test_watchdog_environment() -> None:
    environment = _environment(_service())
    assert environment["SITE_WATCHDOG_MODE"] == "${SITE_WATCHDOG_MODE:-restart}"
    assert environment["SITE_CONSOLE_HEALTH_URL"] == "http://127.0.0.1:${QUEST_WS_PORT:-8766}/healthz"
    assert "ROBOT_ID" not in environment, "какого робота смотреть, знает консоль"


def test_watchdog_is_given_time_to_finish_a_restart_on_stop() -> None:
    """docker stop сторожа посреди перезапуска ворот не должен оставить ворота остановленными."""
    grace = re.fullmatch(r"(\d+)s", _service()["stop_grace_period"])
    assert grace and int(grace.group(1)) >= wd.STOP_WAIT_S + 4 + 2 * wd.START_TRIES + 5


def test_watchdog_healthcheck_reads_the_loop_heartbeat() -> None:
    health = " ".join(_service()["healthcheck"]["test"])
    assert wd.DEFAULT_HEARTBEAT in health and "getmtime" in health


def test_script_needs_only_the_standard_library() -> None:
    """Образ — голый python:alpine: стороннего модуля в нём нет, и сторож упал бы на старте."""
    if not hasattr(sys, "stdlib_module_names"):
        pytest.skip("нужен Python 3.10+")
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
    imported = {
        alias.name.split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.Import) for alias in node.names
    }
    imported |= {
        node.module.split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.ImportFrom) and node.module
    }
    assert imported - {"__future__"} <= set(sys.stdlib_module_names), imported - set(sys.stdlib_module_names)

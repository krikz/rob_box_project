"""Сторож ворот площадки (#5847): docker/site/scripts/site_gate_watchdog.py и его сервис в compose.site.yaml.

Беда, которую он лечит: сеанс шлюза робота у роутера площадки есть, темы идут, а служб робота у площадки нет — руль и
цель с мостика не работают, и само это не проходит (15.12.2026, 06:08–06:42Z). Ошибиться сторожу можно в две стороны:
промолчать, когда площадка осталась без служб, и дёргать ворота, когда беда не в связи (робот выключен, шлюз завис,
сеть дребезжит) — каждый перезапуск ворот рвёт линк робота на секунды. Тесты держат обе стороны, частоту, предел
попыток, строки журнала и то, что сервис в стеке смотрит туда же, куда настроены роутер и ворота.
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

SITE_ZID = "cbb59ec7348f0243e7ce6d5ea273f881"
GATEWAY_ZID = "6530b8110e7f47cb2a77558835906a1a"
OTHER_GATEWAY_ZID = "1f2e3d4c5b6a79881f2e3d4c5b6a7988"
CONSOLE_ZID = "75e92fc53635ddb7ea28ca553cc731b0"
MAIN_ZID = "e5e2f81de628bc3d351a3e7b0137916"
SOUND_ZID = "bec0009ab962b4cf8a363c38a36839b9"

ROBOT = "RBXU100001"
EXECUTE = (
    f"robots/{ROBOT}/0/supervisor/execute/rob_box_supervisor_msgs::srv::dds_::ExecuteCommand_/TypeHashNotSupported"
)
ARBITER = f"robots/{ROBOT}/0/avatar_arbiter/acquire_floor/rob_box_supervisor_msgs::srv::dds_::AcquireFloor_/TypeHashNotSupported"
CONSOLE_PARAMETERS = [
    f"robots/{ROBOT}/0/quest_node/{name}/rcl_interfaces::srv::dds_::{kind}_/TypeHashNotSupported"
    for name, kind in (
        ("describe_parameters", "DescribeParameters"),
        ("get_parameter_types", "GetParameterTypes"),
        ("get_parameters", "GetParameters"),
        ("list_parameters", "ListParameters"),
        ("set_parameters", "SetParameters"),
        ("set_parameters_atomically", "SetParametersAtomically"),
    )
]


def _load():
    spec = importlib.util.spec_from_file_location("site_gate_watchdog", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


wd = _load()


# --- ответы REST роутера площадки: как их отдаёт zenohd 1.10.2 (сняты на katana 15.12.2026) ---


def _router_answer(*gateway_ports: int, gateway: str = GATEWAY_ZID, as_text: bool = False) -> list:
    sessions = [
        {
            "links": [{"dst": "tcp/127.0.0.1:49098", "src": "tcp/127.0.0.1:7447"}],
            "peer": CONSOLE_ZID,
            "region": "south:0:peer",
            "shm": False,
            "weight": None,
            "whatami": "peer",
        }
    ]
    for port in gateway_ports:
        sessions.append(
            {
                "links": [{"dst": f"ws/127.0.0.1:{port}", "src": "ws/127.0.0.1:7450"}],
                "peer": gateway,
                "region": "north",
                "shm": False,
                "weight": {"actual_weight": 100, "dst_weight": None, "src_weight": None},
                "whatami": "router",
            }
        )
    value = {
        "locators": ["tcp/127.0.0.1:7447"],
        "metadata": None,
        "sessions": sessions,
        "version": "v1.10.2",
        "zid": SITE_ZID,
    }
    return [
        {
            "key": f"@/{SITE_ZID}/router",
            "value": json.dumps(value) if as_text else value,
            "encoding": "application/json",
            "timestamp": None,
        }
    ]


def _table(entries: dict[str, list[str]]) -> list:
    return [
        {
            "key": f"@/{SITE_ZID}/router/queryable/{key}",
            "value": {"clients": [], "peers": [CONSOLE_ZID] if routers == [SITE_ZID] else [], "routers": routers},
            "encoding": "application/json",
            "timestamp": None,
        }
        for key, routers in entries.items()
    ]


def _console_only() -> dict[str, list[str]]:
    return {key: [SITE_ZID] for key in CONSOLE_PARAMETERS}


# --- разбор ответов ---


def test_router_answer_gives_the_site_zid_and_the_gateway_session() -> None:
    site_zid, gateways = wd.parse_router(_router_answer(50640), wd.DEFAULT_LINK)
    assert site_zid == SITE_ZID
    assert gateways == (f"{GATEWAY_ZID}@ws/127.0.0.1:50640",), "сеанс консоли (peer по tcp) — не шлюз"


def test_router_value_may_come_as_json_text() -> None:
    assert wd.parse_router(_router_answer(50640, as_text=True), wd.DEFAULT_LINK)[1] == (
        f"{GATEWAY_ZID}@ws/127.0.0.1:50640",
    )


def test_router_without_gateways_has_no_sessions_on_the_gate_link() -> None:
    assert wd.parse_router(_router_answer(), wd.DEFAULT_LINK) == (SITE_ZID, ())
    assert wd.parse_router(_router_answer(50640), "ws/127.0.0.1:17450") == (SITE_ZID, ())


@pytest.mark.parametrize(
    "payload",
    [[], [{}, {}], "router", [{"key": "@/x/router", "value": {"zid": SITE_ZID}}], [{"value": "не json"}]],
    ids=["пусто", "две записи", "строка", "нет sessions", "битый текст"],
)
def test_router_answer_out_of_shape_is_an_error(payload: object) -> None:
    with pytest.raises(ValueError):
        wd.parse_router(payload, wd.DEFAULT_LINK)


def test_robot_services_are_the_ones_from_robot_routers() -> None:
    table = _table({EXECUTE: [SOUND_ZID], ARBITER: [SOUND_ZID], **_console_only()})
    assert wd.parse_queryables(table, SITE_ZID, ROBOT, wd.DEFAULT_SERVICE) == (2, True)


def test_site_with_only_its_own_services_sees_no_robot() -> None:
    """Случай 15.12.2026, 06:08–06:42Z: у площадки 6 служб из 467 — служба параметров узла консоли, и всё."""
    assert wd.parse_queryables(_table(_console_only()), SITE_ZID, ROBOT, wd.DEFAULT_SERVICE) == (0, False)
    assert wd.parse_queryables([], SITE_ZID, ROBOT, wd.DEFAULT_SERVICE) == (0, False)


def test_service_declared_by_the_robot_and_the_site_is_still_the_robots() -> None:
    table = _table({EXECUTE: [SITE_ZID, MAIN_ZID]})
    assert wd.parse_queryables(table, SITE_ZID, ROBOT, wd.DEFAULT_SERVICE) == (1, True)


@pytest.mark.parametrize(
    "key",
    [
        f"robots/{ROBOT}/0/supervisor/execute_batch/T/H",
        f"robots/{ROBOT}/0/other/supervisor/execute/T/H",
        f"robots/{ROBOT}/0/supervisor/T/H",
        "robots/RBXU100002/0/supervisor/execute/T/H",
    ],
    ids=["другая служба", "другой узел", "узел без службы", "другой робот"],
)
def test_service_match_is_exact(key: str) -> None:
    count, visible = wd.parse_queryables(_table({key: [SOUND_ZID]}), SITE_ZID, ROBOT, wd.DEFAULT_SERVICE)
    assert (count, visible) == (1, False)


@pytest.mark.parametrize(
    "payload",
    [{}, "[]", [{"key": "robots/x"}], [{"key": f"@/{SITE_ZID}/router/subscriber/robots/x"}], [None]],
    ids=["объект", "строка", "ключ без админки", "подписка вместо службы", "None"],
)
def test_table_out_of_shape_is_an_error_not_an_empty_table(payload: object) -> None:
    with pytest.raises(ValueError):
        wd.parse_queryables(payload, SITE_ZID, ROBOT, wd.DEFAULT_SERVICE)


def test_observe_asks_the_router_about_this_robot_only() -> None:
    asked = []

    def fetch(url: str, timeout: float) -> object:
        asked.append((url, timeout))
        return _router_answer(50640) if url.endswith("/@/local/router") else _table({EXECUTE: [SOUND_ZID]})

    seen = wd.observe("http://127.0.0.1:8002", ROBOT, wd.DEFAULT_SERVICE, wd.DEFAULT_LINK, fetch=fetch)
    assert seen == wd.Observation(
        gateways=(f"{GATEWAY_ZID}@ws/127.0.0.1:50640",), robot_services=1, service_visible=True
    )
    assert [url for url, _ in asked] == [
        "http://127.0.0.1:8002/@/local/router",
        f"http://127.0.0.1:8002/@/*/router/queryable/robots/{ROBOT}/**",
    ]
    assert all(timeout <= 10 for _, timeout in asked), "опрос не должен висеть дольше шага сторожа"


@pytest.mark.parametrize(
    "failure",
    [ConnectionRefusedError("refused"), TimeoutError("timed out"), ValueError("Expecting value")],
    ids=["отказ", "таймаут", "не JSON"],
)
def test_observe_turns_failures_into_an_error(failure: Exception) -> None:
    def fetch(url: str, timeout: float) -> object:
        raise failure

    seen = wd.observe("http://127.0.0.1:8002", ROBOT, wd.DEFAULT_SERVICE, wd.DEFAULT_LINK, fetch=fetch)
    assert seen.error is not None and type(failure).__name__ in seen.error
    assert not seen.gateways and not seen.service_visible


# --- решение сторожа: мир «связь есть, служб нет» с опросом раз в 5 с ---


class World:
    """Роутер площадки глазами сторожа. Перезапуск ворот: 10 с без сеанса, потом новый сеанс (новый порт).

    heal_on=k — после k-го перезапуска служба робота возвращается через 25 с; visible — промежутки времени, когда
    служба видна сама (робот здоров или его вылечил человек).
    """

    def __init__(self, heal_on: int | None = None, visible: tuple[tuple[float, float], ...] = (), gateway_from=0.0):
        self.port = 50000
        self.down_until = -1.0
        self.restarts: list[float] = []
        self.heal_on = heal_on
        self.healed_at: float | None = None
        self.visible = visible
        self.gateway_from = gateway_from

    def look(self, now: float) -> object:
        if now < self.down_until or now < self.gateway_from:
            return wd.Observation()
        visible = (self.healed_at is not None and now >= self.healed_at) or any(a <= now < b for a, b in self.visible)
        return wd.Observation(
            gateways=(f"{GATEWAY_ZID}@ws/127.0.0.1:{self.port}",),
            robot_services=446 if visible else 0,
            service_visible=visible,
        )

    def restart(self, now: float) -> None:
        self.restarts.append(now)
        self.port += 1
        self.down_until = now + 10
        if self.heal_on == len(self.restarts):
            self.healed_at = now + 25


def _drive(world: World, until: float, settings: object | None = None, poll: float = 5.0) -> list[tuple[float, str]]:
    watchdog = wd.Watchdog(settings or wd.Settings(), wd.DEFAULT_SERVICE)
    lines = []
    now = 0.0
    while now <= until:
        verdict = watchdog.step(now, world.look(now))
        lines.extend((now, line) for line in verdict.lines)
        if verdict.restart:
            world.restart(now)
        now += poll
    return lines


def test_healthy_link_is_never_touched_and_reported_every_ten_minutes() -> None:
    world = World(visible=((0.0, 1e9),))
    lines = _drive(world, 3600)
    assert world.restarts == []
    assert [at for at, _ in lines] == [0, 600, 1200, 1800, 2400, 3000, 3600]
    assert "служба supervisor/execute робота видна: служб робота у площадки 446" in lines[0][1]
    assert "виден 600 с" in lines[1][1]


def test_stuck_link_gets_the_gate_restarted_after_a_minute_and_heals() -> None:
    """Случай 15.12.2026: сеанс шлюза есть, служб робота нет. Перезапуск — через 60 с, а не через 34 минуты."""
    world = World(heal_on=1)
    lines = _drive(world, 900)
    assert world.restarts == [60]
    restart_line = next(line for at, line in lines if at == 60)
    assert "перезапускаю ворота (попытка 1 из 3)" in restart_line
    assert "нет у площадки 60 с, сеанс шлюза виден 60 с (служб робота у площадки 0)" in restart_line
    healed = [line for at, line in lines if "снова видна" in line]
    assert healed == [
        "служба supervisor/execute робота снова видна через 25 с после перезапуска ворот (попытка 1);"
        " служб робота у площадки 446"
    ]


def test_normal_reconnect_is_not_a_stuck_link() -> None:
    """Связь открылась, объявления дошли за 15 с (стенд: все поднимались за ≤ 15 с) — сторож молчит."""
    world = World(visible=((15.0, 1e9),))
    lines = _drive(world, 600)
    assert world.restarts == []
    assert "жду" in lines[0][1] and "видна" in lines[1][1]


def test_flapping_gateway_is_never_restarted() -> None:
    """Сеанс шлюза живёт по 20 с (Wi-Fi рвётся): ворота тут ни при чём, перезапуск только добавит обрывов."""

    class Flapping(World):
        def look(self, now: float) -> object:
            self.port = 50000 + int(now // 20)
            return super().look(now)

    world = Flapping()
    lines = _drive(world, 1800)
    assert world.restarts == []
    assert len(lines) <= 4, lines


def test_without_a_gateway_session_only_the_journal_speaks() -> None:
    """Робот выключен или шлюз завис (как 09:46–11:09Z 15.12): ворота не трогаем, пишем причину и как лечить."""
    world = World(gateway_from=1e9)
    lines = _drive(world, 3600)
    assert world.restarts == []
    assert [at for at, _ in lines] == [0, 600, 1200, 1800, 2400, 3000, 3600]
    assert "нет сеанса шлюза робота" in lines[0][1] and "docker restart zenoh-site-gateway" in lines[0][1]


def test_silence_is_counted_only_while_the_gateway_session_lives() -> None:
    """Робот включился через 5 минут: его службам даётся минута от появления сеанса, а не от старта сторожа."""
    world = World(gateway_from=300.0)
    _drive(world, 400)
    assert world.restarts == [360]


def test_restarts_are_spaced_limited_and_then_a_human_is_called() -> None:
    world = World()
    lines = _drive(world, 3600)
    assert world.restarts == [60, 360, 660], "не чаще раза в 5 минут и не больше трёх раз на одну беду"
    gave_up = [at for at, line in lines if "нужен человек" in line]
    assert gave_up == [730, 1330, 1930, 2530, 3130]
    assert "3 перезапуска ворот её не вернули" in next(line for at, line in lines if at == 730)
    cooldown = [line for _, line in lines if "не раньше чем через" in line]
    assert cooldown and all("служб робота у площадки 0" in line for line in cooldown)


def test_new_trouble_after_recovery_gets_fresh_attempts() -> None:
    """Беда кончилась (человек перезапустил шлюз, служба видна) — следующая беда снова получает три попытки."""
    world = World(visible=((1000.0, 2000.0),))
    _drive(world, 3600)
    assert world.restarts == [60, 360, 660, 2060, 2360, 2660]


def test_several_gateways_are_never_cut_together() -> None:
    watchdog = wd.Watchdog(wd.Settings(), wd.DEFAULT_SERVICE)
    two = wd.Observation(gateways=(f"{GATEWAY_ZID}@ws/127.0.0.1:1", f"{OTHER_GATEWAY_ZID}@ws/127.0.0.1:2"))
    verdicts = [watchdog.step(float(now), two) for now in range(0, 900, 5)]
    assert not any(verdict.restart for verdict in verdicts)
    lines = [line for verdict in verdicts for line in verdict.lines]
    assert lines[0] == "шлюзов у роутера площадки 2: перезапуск ворот оборвал бы все — только журнал"


def test_router_that_does_not_answer_is_not_a_reason_to_touch_the_gate() -> None:
    watchdog = wd.Watchdog(wd.Settings(), wd.DEFAULT_SERVICE)
    broken = wd.Observation(error="ConnectionRefusedError: refused")
    verdicts = [watchdog.step(float(now), broken) for now in range(0, 900, 5)]
    assert not any(verdict.restart for verdict in verdicts)
    lines = [line for verdict in verdicts for line in verdict.lines]
    assert len(lines) == 2 and "REST роутера площадки не ответил (ConnectionRefusedError: refused)" in lines[0]


# --- ворота через Docker Engine API ---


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


def _gate(status: int, body: bytes = b"") -> tuple[object, list]:
    journal: list = []
    return wd.DockerGate("zenoh-site-gate", connect=lambda: FakeConnection(journal, status, body)), journal


def test_gate_commands_go_to_the_named_container_only() -> None:
    gate, journal = _gate(204)
    gate.stop()
    gate.start()
    assert journal == [
        ("POST", f"/containers/zenoh-site-gate/stop?t={wd.STOP_WAIT_S}"),
        "close",
        ("POST", "/containers/zenoh-site-gate/start"),
        "close",
    ]
    running, _ = _gate(200, json.dumps({"State": {"Running": True}}).encode())
    assert running.running() is True


def test_gate_already_stopped_or_started_is_fine() -> None:
    gate, _ = _gate(304)
    gate.stop()
    gate.start()


@pytest.mark.parametrize("status", [404, 409, 500])
def test_docker_refusal_is_an_error(status: int) -> None:
    gate, journal = _gate(status, b'{"message":"No such container: zenoh-site-gate"}')
    with pytest.raises(wd.GateError, match=str(status)):
        gate.stop()
    assert journal[-1] == "close", "соединение с Docker закрывается и после отказа"


class FakeGate:
    container = "zenoh-site-gate"

    def __init__(self, stop_fails: bool = False, start_failures: int = 0) -> None:
        self.calls: list[str] = []
        self._stop_fails = stop_fails
        self._start_failures = start_failures

    def stop(self) -> None:
        self.calls.append("stop")
        if self._stop_fails:
            raise wd.GateError("POST /containers/zenoh-site-gate/stop: HTTP 500")

    def start(self) -> None:
        self.calls.append("start")
        if self._start_failures:
            self._start_failures -= 1
            raise ConnectionRefusedError("docker.sock")


def test_restart_is_stop_pause_start() -> None:
    gate, sleeps, lines = FakeGate(), [], []
    assert wd.restart_gate(gate, 4.0, lines.append, sleep=sleeps.append, clock=iter([0.0, 0.8]).__next__)
    assert gate.calls == ["stop", "start"]
    assert sleeps == [4.0]
    assert lines == ["ворота zenoh-site-gate перезапущены: остановлены за 0.8 с, пауза 4 с, запущены"]


def test_failed_start_is_retried_and_then_called_out_loudly() -> None:
    gate, sleeps, lines = FakeGate(start_failures=99), [], []
    assert not wd.restart_gate(gate, 4.0, lines.append, sleep=sleeps.append, clock=iter([0.0, 1.0]).__next__)
    assert gate.calls == ["stop", "start", "start", "start"]
    assert "docker start zenoh-site-gate" in lines[-1] and "НЕ ЗАПУЩЕНЫ" in lines[-1]


def test_start_that_fails_once_is_recovered() -> None:
    gate, lines = FakeGate(start_failures=1), []
    assert wd.restart_gate(gate, 4.0, lines.append, sleep=lambda _: None, clock=iter([0.0, 1.0]).__next__)
    assert gate.calls == ["stop", "start", "start"]
    assert "перезапущены" in lines[-1]


def test_gate_that_did_not_stop_is_not_started_again() -> None:
    gate, lines = FakeGate(stop_fails=True), []
    assert not wd.restart_gate(gate, 4.0, lines.append, sleep=lambda _: None, clock=iter([0.0]).__next__)
    assert gate.calls == ["stop"]
    assert "не остановились" in lines[0]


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
def test_loop_restarts_only_in_restart_mode(mode: str, tmp_path: Path) -> None:
    config = wd.Config(
        robot_id=ROBOT,
        mode=mode,
        heartbeat=str(tmp_path / "alive"),
        settings=wd.Settings(session_min_s=5, silence_s=10),
    )
    times = iter(float(now) for now in range(0, 1000, 5))
    stuck = wd.Observation(gateways=(f"{GATEWAY_ZID}@ws/127.0.0.1:50640",))
    restarts, lines = [], []
    wd.run(
        config,
        gate=None,
        stop=StopAfter(4),
        log=lines.append,
        look=lambda: stuck,
        clock=times.__next__,
        restart=lambda gate, hold, log: restarts.append(hold) or True,
    )
    assert restarts == ([4.0] if mode == "restart" else [])
    assert any("перезапускаю ворота (попытка 1 из 3)" in line for line in lines)
    assert any("режим log" in line for line in lines) == (mode == "log")
    assert (tmp_path / "alive").is_file(), "по этому файлу healthcheck видит, что цикл жив"


# --- окружение и стек ---


def test_defaults_point_where_the_site_stack_is() -> None:
    config = wd.Config.from_env({"ROBOT_ID": ROBOT})
    router = ROUTER_CONFIG.read_text(encoding="utf-8")
    assert f'"{config.link}"' in router, "сеансы шлюзов роботов — на линке ворот роутера площадки"
    assert config.rest == "http://" + re.search(r'rest: \{ http_port: "([0-9.:]+)" \}', router).group(1)
    services = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]
    assert config.gate == services["zenoh-site-gate"]["container_name"]
    assert (config.mode, config.service, config.poll_s, config.hold_s) == ("restart", "supervisor/execute", 5.0, 4.0)
    assert config.settings == wd.Settings(session_min_s=30, silence_s=60, cooldown_s=300, max_attempts=3)


@pytest.mark.parametrize(
    "environment,variable",
    [
        ({}, "ROBOT_ID"),
        ({"ROBOT_ID": "RBX U1"}, "ROBOT_ID"),
        ({"ROBOT_ID": ROBOT, "SITE_WATCHDOG_MODE": "dry"}, "SITE_WATCHDOG_MODE"),
        ({"ROBOT_ID": ROBOT, "SITE_WATCHDOG_SERVICE": "supervisor/execute/**"}, "SITE_WATCHDOG_SERVICE"),
        ({"ROBOT_ID": ROBOT, "SITE_WATCHDOG_SILENCE_S": "минута"}, "SITE_WATCHDOG_SILENCE_S"),
        ({"ROBOT_ID": ROBOT, "SITE_WATCHDOG_COOLDOWN_S": "0"}, "SITE_WATCHDOG_COOLDOWN_S"),
        ({"ROBOT_ID": ROBOT, "SITE_WATCHDOG_MAX_ATTEMPTS": "2.5"}, "SITE_WATCHDOG_MAX_ATTEMPTS"),
    ],
)
def test_bad_environment_is_refused_by_name(environment: dict[str, str], variable: str) -> None:
    with pytest.raises(ValueError, match=variable):
        wd.Config.from_env(environment)


def test_main_refuses_to_start_without_robot_id(monkeypatch: pytest.MonkeyPatch, capsys) -> None:
    monkeypatch.delenv("ROBOT_ID", raising=False)
    assert wd.main() == 2
    assert "ROBOT_ID" in capsys.readouterr().err


@pytest.mark.skipif(not hasattr(socket, "AF_UNIX"), reason="нет unix-сокетов")
def test_main_stops_when_docker_is_out_of_reach(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, capsys) -> None:
    monkeypatch.setenv("ROBOT_ID", ROBOT)
    monkeypatch.setenv("DOCKER_SOCKET", str(tmp_path / "нет.sock"))
    assert wd.main() == 1
    assert "нет доступа к Docker" in capsys.readouterr().err


def _service() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["zenoh-site-watchdog"]


def _environment(service: dict) -> dict[str, str]:
    return dict(str(item).partition("=")[::2] for item in service["environment"])


def test_watchdog_service_sits_next_to_the_gate() -> None:
    service = _service()
    assert re.fullmatch(r"python:3\.\d+-alpine", service["image"]), service["image"]
    assert service["container_name"] == "zenoh-site-watchdog"
    assert service["network_mode"] == "host", "REST роутера площадки слушает 127.0.0.1"
    assert service["init"] is True
    assert service["restart"] == "unless-stopped"
    assert service["command"] == ["python3", "/scripts/" + SCRIPT.name]
    assert "./scripts:/scripts:ro" in service["volumes"]
    assert "/var/run/docker.sock:/var/run/docker.sock" in service["volumes"], "ворота он перезапускает через Docker"
    assert service["depends_on"]["zenoh-site-router"]["condition"] == "service_healthy"
    assert set(service["logging"]["options"]) == {"max-size", "max-file"}


def test_watchdog_environment_has_no_robot_default_and_restarts_by_default() -> None:
    environment = _environment(_service())
    assert re.fullmatch(r"\$\{ROBOT_ID:\?[^}]+\}", environment["ROBOT_ID"]), environment["ROBOT_ID"]
    assert environment["SITE_WATCHDOG_MODE"] == "${SITE_WATCHDOG_MODE:-restart}"


def test_watchdog_is_given_time_to_finish_a_gate_restart_on_stop() -> None:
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

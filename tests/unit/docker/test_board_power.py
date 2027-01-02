"""Чистое выключение робота (#5396): агент здоровья передаёт просьбу платам, хост каждой гасит её юнитом.

Три «платы» — три настоящих HTTP-сервера агента на 127.0.0.1. Часы подменены: сроки копятся в списке, и тест сам
решает, когда они вышли. Плату никто не гасит — проверяется файл-просьба, которого на хосте ждёт юнит.
"""

from __future__ import annotations

import json
import sys
import threading
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
HEALTH_DIR = REPO / "docker" / "common" / "scripts" / "health"
UNITS = REPO / "host" / "common" / "power"

sys.path.insert(0, str(HEALTH_DIR))
import board_power  # noqa: E402
import container_agent as agent  # noqa: E402

sys.path.insert(0, str(REPO / "src" / "rob_box_perception"))
from rob_box_perception import power_cut  # noqa: E402

DEAD_URL = "http://127.0.0.1:1"


class Board:
    """Плата с агентом: файл-просьба, замок HIL, отложенные дела и журнал — на виду у теста."""

    def __init__(self, name: str, folder: Path) -> None:
        self.name = name
        self.request = folder / name / "power-off"
        self.request.parent.mkdir()
        self.hil_lock = folder / f"{name}.hil.lock"
        self.timers: list = []
        self.lines: list[str] = []
        self.boards: dict[str, str] = {}
        self.power = board_power.PowerOff(
            name, str(self.request), self.boards, str(self.hil_lock), later=self._later, log=self.lines.append
        )
        handler = agent.make_handler(name, name, "", get=lambda path: [], board=dict, power=self.power)
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def _later(self, seconds, action) -> None:
        self.timers.append((seconds, action))

    def know(self, boards: dict[str, str]) -> None:
        """Соседи: серверы поднимаются по одному, их адреса известны только после старта всех."""
        self.power._others = {name: url for name, url in boards.items() if name != self.name}

    def run_timer(self) -> float:
        """Срок вышел: выполнить следующее отложенное дело, вернуть его срок."""
        seconds, action = self.timers.pop(0)
        action()
        return seconds

    def stop(self) -> None:
        self.server.shutdown()
        self.server.server_close()


class Bridge:
    """Мост платы датчиков: помнит, через сколько секунд просили снять питание, и отвечает, что велят."""

    def __init__(self) -> None:
        self.answer: dict = {"cut": True}
        self.asked: list[float] = []
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self) -> None:  # noqa: N802 — имя задаёт http.server
                bridge.asked.append(json.loads(self.rfile.read(int(self.headers["Content-Length"])))["after_s"])
                body = json.dumps(bridge.answer).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *_args) -> None:
                return None

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}/power_cut"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def stop(self) -> None:
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def robot(tmp_path):
    boards = {name: Board(name, tmp_path) for name in ("main", "vision", "sound")}
    urls = {name: board.url for name, board in boards.items()}
    for board in boards.values():
        board.know(urls)
    yield boards
    for board in boards.values():
        board.stop()


@pytest.fixture
def bridge(robot):
    """Робот с платой питания: просьбу ей передаёт мост на плате с голосом."""
    bridge = Bridge()
    robot["sound"].power._cut_url = bridge.url
    yield bridge
    bridge.stop()


def post(url: str, ask) -> tuple[int, dict]:
    """``POST`` с JSON или готовыми байтами: код и тело ответа."""
    body = ask if isinstance(ask, bytes) else json.dumps(ask).encode("utf-8")
    try:
        with urllib.request.urlopen(urllib.request.Request(url, data=body), timeout=10) as response:
            return response.status, json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read().decode("utf-8"))


def terms(robot) -> dict[str, list[float]]:
    return {name: [seconds for seconds, _ in board.timers] for name, board in robot.items()}


def test_one_request_switches_off_all_three_boards_and_the_voice_goes_last(robot):
    """«Робот, выключайся»: тул на Sound Pi просит агента своей платы, остальные две получают просьбу от него."""
    status, answer = post(f"{robot['sound'].url}/power_off", {"reason": "попросил человек", "after_s": 12})

    everyone = {"off": ["main", "sound", "vision"], "silent": [], "after_s": 12.0, "cut": False}
    assert (status, answer) == (200, everyone)
    assert terms(robot) == {"main": [12.0], "vision": [12.0], "sound": [12.0 + board_power.VOICE_EXTRA_S]}
    assert not any(board.request.exists() for board in robot.values()), "до срока платы не трогают: робот договаривает"

    for board in robot.values():
        board.run_timer()
        assert board.request.read_text(encoding="utf-8") == "попросил человек\n", "причина уйдёт в журнал платы"
        assert [path.name for path in board.request.parent.iterdir()] == ["power-off"], "недописанного файла не видно"


def test_battery_on_main_uses_the_same_request(robot):
    """Батарею сторожит узел на Main Pi: просьба идёт через агента Main, голос всё равно гаснет последним."""
    status, answer = post(f"{robot['main'].url}/power_off", {"reason": "батарея 37,1 В", "after_s": 1})

    assert status == 200 and answer["off"] == ["main", "sound", "vision"]
    assert terms(robot) == {"main": [1.0], "vision": [1.0], "sound": [1.0 + board_power.VOICE_EXTRA_S]}


def test_silent_board_is_named_and_the_rest_go_off(robot):
    """Плата не отвечает — остальные гаснут чисто, а человеку скажут, какая осталась включённой."""
    robot["sound"].power._others["vision"] = DEAD_URL

    status, answer = post(f"{robot['sound'].url}/power_off", {"reason": "попросил человек"})

    assert status == 200
    assert answer["off"] == ["main", "sound"] and answer["silent"] == ["vision"]
    assert answer["after_s"] == board_power.DEFAULT_AFTER_S
    assert terms(robot)["vision"] == [] and terms(robot)["main"] == [board_power.DEFAULT_AFTER_S]
    assert any("не ответили vision" in line for line in robot["sound"].lines)


def test_hil_lock_on_one_board_keeps_the_whole_robot_on(robot):
    """Под стендом рядом с роботом никого, а включить его можно только кнопкой: не гаснет ни одна плата."""
    robot["main"].hil_lock.write_text("стенд\n", encoding="utf-8")

    assert post(f"{robot['sound'].url}/power_off", {"reason": "сцена стенда"}) == (409, {"refuse": "hil"})
    assert post(f"{robot['main'].url}/power_off", {"reason": "батарея"}) == (409, {"refuse": "hil"})
    assert post(f"{robot['main'].url}/power_off_board", {"reason": "в обход"}) == (409, {"refuse": "hil"})
    assert terms(robot) == {"main": [], "vision": [], "sound": []}


def test_only_the_boards_of_the_robot_can_switch_it_off(tmp_path):
    """Порт агента открыт в сети робота: чужой ноутбук или страница в его браузере плату погасить не должны."""
    lines, timers = [], []
    boards = {"main": "http://10.1.1.10:9108", "sound": "http://10.1.1.12:9108"}
    power = board_power.PowerOff(
        "main", str(tmp_path / "power-off"), boards, later=lambda *timer: timers.append(timer), log=lines.append
    )
    ask = b'{"reason": "x", "after_s": 5}'

    assert power.post(board_power.BOARD_PATH, ask, "10.1.1.50")[0] == 403
    assert power.post(board_power.ROBOT_PATH, ask, "10.1.1.50")[0] == 403
    assert power.post(board_power.ROBOT_PATH, ask, "10.1.1.12")[0] == 403, "весь робот - по просьбе со своей платы"
    assert timers == [] and "чужого адреса 10.1.1.50" in lines[0]

    answer = {"host": "main", "after_s": 5.0, "cut": False}
    assert power.post(board_power.BOARD_PATH, ask, "10.1.1.12") == (200, answer)
    assert len(timers) == 1


def test_second_request_does_not_move_the_deadline(robot):
    post(f"{robot['sound'].url}/power_off", {"after_s": 12})
    status, _ = post(f"{robot['sound'].url}/power_off", {"after_s": 1})
    assert status == 200
    assert terms(robot) == {"main": [12.0], "vision": [12.0], "sound": [12.0 + board_power.VOICE_EXTRA_S]}


def test_request_the_host_did_not_take_is_removed_and_can_be_repeated(robot):
    """Юнита на плате нет: файл остался бы лежать и погасил плату в день, когда юнит запустят."""
    main = robot["main"]
    post(f"{main.url}/power_off_board", {"after_s": 0})
    main.run_timer()
    assert main.request.exists()
    assert main.run_timer() == board_power.PICKUP_S
    assert not main.request.exists()
    assert "хост просьбу не забрал" in main.lines[-1]

    post(f"{main.url}/power_off_board", {"after_s": 0})
    main.run_timer()
    main.request.unlink()  # хост забрал
    main.run_timer()
    assert "хост просьбу не забрал" not in main.lines[-1]


def test_unwritable_request_is_said_in_the_log_and_the_board_stays_on(robot):
    main = robot["main"]
    main.request.parent.rmdir()
    post(f"{main.url}/power_off_board", {"after_s": 0})
    main.run_timer()
    assert "просьба хосту не записана" in main.lines[-1] and main.timers == []


@pytest.mark.parametrize("body", [b"[1]", b"{", b"\xff", b'{"after_s": "soon"}'])
def test_broken_request_is_refused(robot, body):
    status, _ = post(f"{robot['main'].url}/power_off", body)
    assert status == 400 and terms(robot)["main"] == []


def test_term_and_reason_are_kept_within_bounds(robot):
    ask = json.dumps({"after_s": 9e9, "reason": "а\nб " * 200}).encode()
    robot["main"].power.post(board_power.BOARD_PATH, ask, board_power.OWN_ADDRESS)
    assert terms(robot)["main"] == [board_power.MAX_AFTER_S]
    line = robot["main"].lines[-1]
    assert "\n" not in line and len(line) < board_power.REASON_MAX + 60


def test_agent_without_the_request_file_has_no_switch():
    """Площадка на katana: тот же агент, выключать нечего."""
    assert board_power.from_env("site", "", {}) is None
    handler = agent.make_handler("site", "site", "", get=lambda path: [], board=dict)
    server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        url = f"http://127.0.0.1:{server.server_address[1]}"
        assert post(f"{url}/power_off", {})[0] == 404
        assert post(f"{url}/power_off_board", {})[0] == 404
        assert board_power.call_json(f"{url}/power_off") is None, "для соседа такая плата молчит"
    finally:
        server.shutdown()
        server.server_close()


def test_settings_name_the_boards_by_wire_and_can_be_overridden():
    power = board_power.from_env("sound", "", {"HEALTH_AGENT_POWER_FILE": "/run/robbox/power-off"})
    assert power._others == {"main": "http://10.1.1.10:9108", "vision": "http://10.1.1.11:9108"}
    env = {"HEALTH_AGENT_POWER_FILE": "/x", "HEALTH_AGENT_BOARDS": "main=http://a:1, sound=http://b:2"}
    assert board_power.from_env("sound", "", env)._others == {"main": "http://a:1"}


# --- питание после плат ------------------------------------------------------------------------------------------


@pytest.mark.parametrize("asked", ["sound", "main"])
def test_the_power_is_cut_a_minute_after_the_last_board(robot, bridge, asked):
    """Просит голос на Sound Pi или батарея на Main Pi - питание снимут один раз и после того, как погаснут все."""
    status, answer = post(f"{robot[asked].url}/power_off", {"after_s": 12})

    assert status == 200 and answer["cut"] is True and answer["silent"] == []
    last_board = 12 + board_power.VOICE_EXTRA_S
    assert bridge.asked == [last_board + board_power.CUT_AFTER_S]
    assert board_power.CUT_AFTER_S >= 60, "платы гаснут за 5-13 с, запас - на застрявшую"
    assert board_power.MAX_AFTER_S + board_power.VOICE_EXTRA_S + board_power.CUT_AFTER_S <= power_cut.MAX_SECONDS

    assert post(f"{robot[asked].url}/power_off", {"after_s": 1})[1]["cut"] is True, "повтор просьбы - тот же ответ"
    assert len(bridge.asked) == 1, "срок повтор не двигает"


@pytest.mark.parametrize("asked", ["sound", "main"])
def test_the_power_stays_while_a_board_is_silent(robot, bridge, asked):
    """Молчащая плата может сейчас писать на карту: питание с неё снимет человек, если решит."""
    robot[asked].power._others["vision"] = DEAD_URL

    _, answer = post(f"{robot[asked].url}/power_off", {})

    assert answer["silent"] == ["vision"] and answer["cut"] is False
    assert bridge.asked == []


@pytest.mark.parametrize("answer, words", [({"cut": False, "why": "no_power_board"}, "no_power_board"), (None, "мост")])
def test_without_the_power_board_the_robot_waits_for_the_button(robot, bridge, answer, words):
    """Платы питания нет, прошивка старая или мост не запущен: платы гаснут как раньше."""
    if answer is None:
        robot["sound"].power._cut_url = DEAD_URL
    else:
        bridge.answer = answer

    status, answer = post(f"{robot['sound'].url}/power_off", {"after_s": 12})

    assert status == 200 and answer["off"] == ["main", "sound", "vision"] and answer["cut"] is False
    assert terms(robot)["sound"] == [12.0 + board_power.VOICE_EXTRA_S]
    assert any("питание снимет кнопка" in line and words in line for line in robot["sound"].lines)


def test_a_board_that_did_not_go_off_keeps_its_power(robot, bridge):
    """Хост просьбу не забрал: плата работает, и питание с неё снимать нельзя."""
    sound = robot["sound"]
    post(f"{sound.url}/power_off", {"after_s": 0})
    sound.run_timer()
    sound.run_timer()
    assert "хост просьбу не забрал" in sound.lines[-1]
    assert bridge.asked == [board_power.VOICE_EXTRA_S + board_power.CUT_AFTER_S, 0]

    post(f"{sound.url}/power_off", {"after_s": 0})
    assert len(bridge.asked) == 3, "новая просьба снова просит и питание"
    sound.run_timer()
    sound.request.unlink()  # хост забрал
    sound.run_timer()
    assert len(bridge.asked) == 3, "плата гаснет: отменять нечего"


def test_the_voice_board_asks_its_own_sensor_bridge_for_the_power():
    """Адрес и порт записаны в двух службах compose: сойтись они обязаны."""
    cut_urls = {}
    for pi in ("main", "vision", "sound"):
        compose = yaml.safe_load((REPO / "docker" / pi / "docker-compose.yaml").read_text(encoding="utf-8"))
        environment = dict(item.split("=", 1) for item in compose["services"]["health-agent"]["environment"])
        cut_urls[pi] = environment.get("HEALTH_AGENT_POWER_CUT_URL", "")
        assert board_power.from_env(pi, "", environment)._cut_url == cut_urls[pi]
    bridge_service = compose["services"]["sensor-bridge"]
    ports = [str(item) for item in bridge_service["environment"] if str(item).startswith("POWER_CUT_PORT=")]
    port = ports[0].partition("=")[2]
    assert cut_urls == {"main": "", "vision": "", "sound": f"http://{power_cut.ADDRESS}:{port}{power_cut.PATH}"}
    assert board_power.CUT_TIMEOUT_S > power_cut.ANSWER_TIMEOUT_S, "мост успевает ответить и о молчащей плате"
    assert board_power.CUT_TIMEOUT_S < board_power.PEER_TIMEOUT_S, "соседняя плата ждёт этот ответ"


# --- compose и юниты хоста: просьба доходит до того, кто гасит ----------------------------------------------------


def settings(unit: str, key: str) -> list[str]:
    """Значения ключа ``key`` из файла юнита по порядку."""
    lines = (UNITS / unit).read_text(encoding="utf-8").splitlines()
    return [line.partition("=")[2] for line in lines if line.startswith(f"{key}=")]


@pytest.mark.parametrize("pi", ["main", "vision", "sound"])
def test_every_board_hands_the_request_to_its_host(pi):
    compose = yaml.safe_load((REPO / "docker" / pi / "docker-compose.yaml").read_text(encoding="utf-8"))
    service = compose["services"]["health-agent"]
    environment = dict(item.split("=", 1) for item in service["environment"])
    request = Path(environment["HEALTH_AGENT_POWER_FILE"])
    # /run — в памяти: просьба не переживает выключение, плата не гаснет по кругу.
    assert request.as_posix().startswith("/run/")
    assert f"{request.parent.as_posix()}:{request.parent.as_posix()}" in service["volumes"]
    assert settings("robbox-power-off.path", "PathExists") == [request.as_posix()]


def test_host_unit_removes_the_request_before_the_board_goes_off():
    (request,) = settings("robbox-power-off.path", "PathExists")
    assert settings("robbox-power-off.service", "ExecStart") == [
        f"-/usr/bin/cat {request}",
        f"-/usr/bin/rm -f {request}",
        "/usr/bin/systemctl --no-block poweroff",
    ]


def test_site_agent_cannot_switch_anything_off():
    compose = yaml.safe_load((REPO / "docker" / "site" / "compose.site-logs.yaml").read_text(encoding="utf-8"))
    environment = compose["services"]["health-agent-site"]["environment"]
    assert not any(item.startswith("HEALTH_AGENT_POWER_FILE") for item in environment)

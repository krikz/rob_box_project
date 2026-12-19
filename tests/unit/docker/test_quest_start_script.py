"""start_quest.sh следит за обоими процессами консоли: Caddy и quest_node (#5408).

12.12.2026 на katana Caddy в контейнере консоли упал, а скрипт ждал только quest_node: вход https пропал,
контейнер остался работать. Теперь смерть любого из двух процессов завершает скрипт с кодом 1, и compose
поднимает контейнер заново (`restart: unless-stopped`).

Скрипт запускается настоящим bash; `caddy`, `ros2`, `wget` — подставные программы в PATH. Строку
`source /opt/ros/...` глушит функция `source` из файла BASH_ENV: ROS в окружении теста нет.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
START_QUEST = REPO / "docker" / "sound" / "scripts" / "quest" / "start_quest.sh"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or os.name == "nt", reason="нужен bash в Linux")


def _stub(path: Path, body: str) -> None:
    path.write_text("#!/bin/bash\n" + body, encoding="utf-8", newline="\n")
    path.chmod(0o755)


@pytest.fixture()
def stage(tmp_path: Path) -> dict[str, str]:
    """Каталог с подставными программами и окружение запуска скрипта."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    certs = tmp_path / "certs"
    certs.mkdir()
    (certs / "selfsigned.crt").write_text("cert", encoding="utf-8")
    (certs / "selfsigned.key").write_text("key", encoding="utf-8")
    marks = tmp_path / "marks"
    marks.mkdir()

    # Подставной процесс: пишет, что получил TERM, и живёт FAKE_<ИМЯ>_LIFE_S секунд, затем выходит с FAKE_<ИМЯ>_EXIT.
    process = """
name="$(basename "$0")"
upper="$(echo "$name" | tr a-z A-Z)"
life_var="FAKE_${upper}_LIFE_S"; exit_var="FAKE_${upper}_EXIT"; say_var="FAKE_${upper}_SAYS"
sleep_pid=""
trap 'kill "$sleep_pid" 2>/dev/null; echo terminated > "$MARKS/$name.terminated"; exit 0' TERM
echo "$name $*" > "$MARKS/$name.started"
[ -n "${!say_var}" ] && echo "${!say_var}"
sleep "${!life_var:-30}" &
sleep_pid=$!
wait "$sleep_pid"
exit "${!exit_var:-0}"
"""
    _stub(bin_dir / "caddy", process)
    _stub(bin_dir / "ros2", process)
    _stub(bin_dir / "wget", "exit 0\n")
    prelude = tmp_path / "prelude.sh"
    prelude.write_text("source() { :; }\n", encoding="utf-8", newline="\n")
    return {
        "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '')}",
        "BASH_ENV": str(prelude),
        "CERT_DIR": str(certs),
        "CADDY_LOG": str(tmp_path / "caddy.log"),
        "MARKS": str(marks),
        "QUEST_STOP_GRACE_S": "0.3",
        "ZENOH_ROUTER_CHECK_ATTEMPTS": "1",
    }


def _run(environment: dict[str, str], timeout: float = 20.0) -> subprocess.CompletedProcess:
    return subprocess.run(
        [BASH, str(START_QUEST)],
        env=environment,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=timeout,
        check=False,
    )


def test_dead_caddy_stops_the_console_with_an_error(stage: dict[str, str]) -> None:
    """Caddy упал — скрипт выходит с кодом 1, гасит quest_node и печатает причину из журнала Caddy."""
    result = _run(
        {
            **stage,
            "FAKE_CADDY_LIFE_S": "0.5",
            "FAKE_CADDY_EXIT": "2",
            "FAKE_CADDY_SAYS": "fatal error: fault",
        }
    )
    assert result.returncode == 1, result.stdout + result.stderr
    assert "Caddy завершился с кодом 2" in result.stdout
    assert "fatal error: fault" in result.stdout, "причина падения должна попасть в журнал контейнера"
    marks = Path(stage["MARKS"])
    assert (marks / "ros2.started").is_file()
    assert (marks / "ros2.terminated").is_file(), "quest_node не должен остаться без входа https"


def test_dead_quest_node_stops_the_console_with_an_error(stage: dict[str, str]) -> None:
    result = _run({**stage, "FAKE_ROS2_LIFE_S": "0.5", "FAKE_ROS2_EXIT": "4"})
    assert result.returncode == 1, result.stdout + result.stderr
    assert "quest_node завершился с кодом 4" in result.stdout
    assert (Path(stage["MARKS"]) / "caddy.terminated").is_file(), "Caddy не должен остаться без узла"


def test_docker_stop_is_a_clean_exit(stage: dict[str, str]) -> None:
    """SIGTERM от `docker stop` — штатная остановка: код 0, оба процесса погашены."""
    process = subprocess.Popen(
        [BASH, str(START_QUEST)], env=stage, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8"
    )
    marks = Path(stage["MARKS"])
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and not (marks / "ros2.started").is_file():
        time.sleep(0.05)
    assert (marks / "ros2.started").is_file(), "скрипт не дошёл до запуска quest_node"
    process.send_signal(signal.SIGTERM)
    output, _ = process.communicate(timeout=20)
    assert process.returncode == 0, output
    assert (marks / "caddy.terminated").is_file() and (marks / "ros2.terminated").is_file(), output


def test_waits_for_the_router_rest_given_by_the_environment(stage: dict[str, str], tmp_path: Path) -> None:
    """Адрес REST роутера берётся из ZENOH_ROUTER_REST_URL: у площадки он не тот, что у платы."""
    seen = tmp_path / "wget.args"
    (Path(stage["PATH"].split(os.pathsep)[0]) / "wget").write_text(
        f"#!/bin/bash\necho \"$*\" >> {seen}\nexit 0\n", encoding="utf-8", newline="\n"
    )
    result = _run(
        {
            **stage,
            "ZENOH_ROUTER_REST_URL": "http://127.0.0.1:8002/@/local/router",
            "FAKE_ROS2_LIFE_S": "0.3",
        }
    )
    assert "http://127.0.0.1:8002/@/local/router" in seen.read_text(encoding="utf-8")
    assert "Zenoh router доступен" in result.stdout


def test_quest_node_listens_on_all_addresses_by_default(stage: dict[str, str]) -> None:
    """Без WS_HOST — как на плате было всегда: WebSocket узла слушает все адреса."""
    _run({**stage, "FAKE_ROS2_LIFE_S": "0.3"})
    started = (Path(stage["MARKS"]) / "ros2.started").read_text(encoding="utf-8")
    assert "-p ws_host:=0.0.0.0" in started, started
    assert "-p ws_port:=8766" in started, started


def test_quest_node_listens_where_the_stack_says(stage: dict[str, str]) -> None:
    """Площадка задаёт WS_HOST=127.0.0.1: вход без TLS не должен быть открыт сети площадки (#5408)."""
    _run({**stage, "WS_HOST": "127.0.0.1", "FAKE_ROS2_LIFE_S": "0.3"})
    started = (Path(stage["MARKS"]) / "ros2.started").read_text(encoding="utf-8")
    assert "-p ws_host:=127.0.0.1" in started, started


def test_arbiter_snapshot_age_is_unlimited_by_default(stage: dict[str, str]) -> None:
    """Без QUEST_ARBITER_STATE_MAX_AGE_S — как на роботе: срока свежести снимка арбитра нет (#5621)."""
    _run({**stage, "FAKE_ROS2_LIFE_S": "0.3"})
    started = (Path(stage["MARKS"]) / "ros2.started").read_text(encoding="utf-8")
    assert "arbiter_state_max_age_s:=0" in started.split(), started


def test_arbiter_snapshot_age_limit_reaches_the_node(stage: dict[str, str]) -> None:
    """Площадка задаёт срок: узел без свежего снимка арбитра руль не выдаёт (#5621)."""
    _run({**stage, "QUEST_ARBITER_STATE_MAX_AGE_S": "3.5", "FAKE_ROS2_LIFE_S": "0.3"})
    started = (Path(stage["MARKS"]) / "ros2.started").read_text(encoding="utf-8")
    assert "arbiter_state_max_age_s:=3.5" in started.split(), started


@pytest.mark.parametrize("unset_as", [None, ""])
def test_wifi_source_is_the_board_by_default(stage: dict[str, str], unset_as: str | None) -> None:
    """Без QUEST_WIFI_IFACE (или с пустой, как в compose робота) параметр узлу не передаётся: умолчание узла (#5768)."""
    extra = {} if unset_as is None else {"QUEST_WIFI_IFACE": unset_as}
    _run({**stage, **extra, "FAKE_ROS2_LIFE_S": "0.3"})
    started = (Path(stage["MARKS"]) / "ros2.started").read_text(encoding="utf-8")
    assert "wifi_iface" not in started, started
    # Остальные параметры на месте: пустой хвост списка не съел строку запуска.
    assert "arbiter_state_max_age_s:=0" in started.split(), started


def test_site_switches_the_wifi_source_off(stage: dict[str, str]) -> None:
    """Площадка задаёт QUEST_WIFI_IFACE=none: сигнал машины площадки за сигнал робота не выдаётся (#5768)."""
    _run({**stage, "QUEST_WIFI_IFACE": "none", "FAKE_ROS2_LIFE_S": "0.3"})
    started = (Path(stage["MARKS"]) / "ros2.started").read_text(encoding="utf-8")
    assert "wifi_iface:=none" in started.split(), started
    assert "arbiter_state_max_age_s:=0" in started.split(), started

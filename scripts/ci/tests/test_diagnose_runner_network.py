"""Диагностика сети раннера проверяет те цели, которыми ходит деплой, и сеть не меняет (#5411).

С 10.12.2026 раннеры стоят в сети площадки, платы робота — за роутером робота (#4375). Прежний workflow
`L-Diagnose Runner Network` подключал раннер к Wi-Fi робота и пинговал адреса 10.1.1.x. Новый зовёт
`scripts/ci/diagnose_runner_network.sh`: соединения TCP и запросы GET по адресам из переменных раннера.

Скрипт идёт через bash; платы, реестр и REST zenoh — серверы на 127.0.0.1 в этом же процессе. Без сети.
"""

from __future__ import annotations

import http.server
import os
import re
import shutil
import socket
import socketserver
import subprocess
import threading
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "ci" / "diagnose_runner_network.sh"
WORKFLOW = REPO / ".github" / "workflows" / "L-Diagnose Runner Network.yml"
DEPLOY = REPO / ".github" / "workflows" / "L-Deploy and Verify.yml"
UPDATE = REPO / ".github" / "workflows" / "F-Update-Robot.yml"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")


class _Greeter(socketserver.BaseRequestHandler):
    """Сервер, который первым шлёт строку: так ведёт себя sshd."""

    greeting = b"SSH-2.0-OpenSSH_9.6p1 Ubuntu-3ubuntu13.14\r\n"

    def handle(self) -> None:
        if self.greeting:
            self.request.sendall(self.greeting)
        try:
            self.request.settimeout(3)
            self.request.recv(64)
        except OSError:
            pass


class _Ftp(_Greeter):
    greeting = b"220 not an ssh server\r\n"


class _Silent(_Greeter):
    greeting = b""


class _Http(http.server.BaseHTTPRequestHandler):
    status = 200

    def do_GET(self) -> None:  # noqa: N802 — имя задаёт http.server
        self.send_response(self.status)
        self.send_header("Content-Length", "2")
        self.end_headers()
        self.wfile.write(b"{}")

    def log_message(self, *_args) -> None:
        return


class _HttpNotFound(_Http):
    status = 404


class _Threaded(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True


@pytest.fixture
def listen():
    """Запускает сервер на свободном порту 127.0.0.1 и возвращает номер порта."""
    servers = []

    def start(handler) -> int:
        server = _Threaded(("127.0.0.1", 0), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        servers.append(server)
        return server.server_address[1]

    yield start
    for server in servers:
        server.shutdown()
        server.server_close()


def _closed_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _run(tmp_path: Path, **env_extra: str) -> tuple[subprocess.CompletedProcess, str]:
    summary = tmp_path / "summary.md"
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "DIAGNOSE_TIMEOUT": "2",
        "GITHUB_STEP_SUMMARY": str(summary),
        "ROBBOX_MAIN_HOST": "127.0.0.1",
        "ROBBOX_VISION_HOST": "127.0.0.1",
        "ROBBOX_SOUND_HOST": "127.0.0.1",
        "E2E_HOST": "127.0.0.1",
        "MONITORING_HOST": "127.0.0.1",
        **env_extra,
    }
    result = subprocess.run(
        ["bash", str(SCRIPT)], env=env, capture_output=True, text=True, encoding="utf-8", timeout=90
    )
    return result, summary.read_text(encoding="utf-8") if summary.exists() else ""


def _healthy(listen) -> dict[str, str]:
    """Три платы за пробросами портов, REST zenoh и реестр — как у раннера на katana."""
    http_port = listen(_Http)
    return {
        "ROBBOX_MAIN_SSH_PORT": str(listen(_Greeter)),
        "ROBBOX_VISION_SSH_PORT": str(listen(_Greeter)),
        "ROBBOX_SOUND_SSH_PORT": str(listen(_Greeter)),
        "DIAGNOSE_ZENOH_REST_PORT": str(http_port),
        "ROBBOX_REGISTRY_HOST": f"127.0.0.1:{http_port}",
    }


def _row(output: str, target: str) -> str:
    rows = [line for line in output.splitlines() if f"| {target} |" in line]
    assert len(rows) == 1, f"строк про «{target}»: {len(rows)}\n{output}"
    return rows[0]


def test_all_required_targets_answer(tmp_path, listen):
    env = _healthy(listen)

    result, summary = _run(tmp_path, **env)

    assert result.returncode == 0, result.stdout + result.stderr
    for board, variable in (("Main Pi", "ROBBOX_MAIN_SSH_PORT"), ("Vision Pi", "ROBBOX_VISION_SSH_PORT")):
        row = _row(result.stdout, f"{board}, ssh")
        assert row.startswith("| ✅ |") and f"127.0.0.1:{env[variable]}" in row and "SSH-2.0-OpenSSH" in row
    assert "HTTP 200" in _row(result.stdout, "Main Pi, REST zenoh")
    assert "HTTP 200" in _row(result.stdout, "реестр образов")
    assert "Все обязательные цели отвечают" in result.stdout
    assert summary == result.stdout, "сводка запуска должна повторять таблицу шага"


def test_closed_board_port_makes_the_run_red_and_says_what_to_check(tmp_path, listen):
    env = _healthy(listen) | {"ROBBOX_VISION_SSH_PORT": str(_closed_port())}

    result, _ = _run(tmp_path, **env)

    assert result.returncode == 1, result.stdout + result.stderr
    row = _row(result.stdout, "Vision Pi, ssh")
    assert row.startswith("| ❌ |") and "нет соединения" in row
    assert "проброс порта на роутере робота" in row and "katana-address-move.md" in row
    assert _row(result.stdout, "Main Pi, ssh").startswith("| ✅ |")
    assert "Обязательных целей не отвечает: 1" in result.stdout


def test_open_port_that_is_not_ssh_is_not_taken_for_a_board(tmp_path, listen):
    """Проброс может вести не туда: порт открыт, а за ним не sshd."""
    env = _healthy(listen)
    env["ROBBOX_SOUND_SSH_PORT"] = str(listen(_Silent))
    env["ROBBOX_VISION_SSH_PORT"] = str(listen(_Ftp))

    result, _ = _run(tmp_path, **env)

    assert result.returncode == 1, result.stdout + result.stderr
    assert "порт открыт, но ssh не представился" in _row(result.stdout, "Sound Pi, ssh")
    assert "на порту не ssh: `220 not an ssh server`" in _row(result.stdout, "Vision Pi, ssh")
    assert "Обязательных целей не отвечает: 2" in result.stdout


def test_registry_that_answers_with_an_error_is_a_failure(tmp_path, listen):
    env = _healthy(listen) | {"ROBBOX_REGISTRY_HOST": f"127.0.0.1:{listen(_HttpNotFound)}"}

    result, _ = _run(tmp_path, **env)

    assert result.returncode == 1, result.stdout + result.stderr
    row = _row(result.stdout, "реестр образов")
    assert row.startswith("| ❌ |") and "HTTP 404" in row


def test_optional_targets_do_not_make_the_run_red(tmp_path, listen):
    """Loki, Prometheus и ssh katana для e2e — предупреждение, а не отказ."""
    result, _ = _run(tmp_path, **_healthy(listen), MONITORING_HOST="127.0.0.2")

    assert result.returncode == 0, result.stdout + result.stderr
    assert _row(result.stdout, "Loki").startswith("| ⚠️ |")
    assert _row(result.stdout, "Prometheus").startswith("| ⚠️ |")


@pytest.mark.parametrize(
    ("variable", "value", "message"),
    [
        ("ROBBOX_MAIN_SSH_PORT", "22;id", "порт в ROBBOX_MAIN_SSH_PORT неверный"),
        ("ROBBOX_SOUND_SSH_PORT", "70000", "порт в ROBBOX_SOUND_SSH_PORT неверный"),
        ("ROBBOX_VISION_HOST", "10.1.1.11 && id", "адрес в ROBBOX_VISION_HOST неверный"),
        ("ROBBOX_REGISTRY_HOST", "http://katana:5000", "адрес в ROBBOX_REGISTRY_HOST неверный"),
        ("DIAGNOSE_TIMEOUT", "0", "DIAGNOSE_TIMEOUT неверный"),
    ],
)
def test_bad_variable_stops_the_script_before_any_connection(tmp_path, listen, variable, value, message):
    result, summary = _run(tmp_path, **(_healthy(listen) | {variable: value}))

    assert result.returncode == 2, result.stdout + result.stderr
    assert message in result.stderr
    assert summary == ""


def test_defaults_are_the_ones_the_deploy_uses():
    """Без переменных раннера скрипт смотрит туда же, куда деплой и обновление робота."""
    script = SCRIPT.read_text(encoding="utf-8")
    deploy = DEPLOY.read_text(encoding="utf-8")
    update = UPDATE.read_text(encoding="utf-8")

    for variable in ("ROBBOX_MAIN_HOST", "ROBBOX_VISION_HOST", "ROBBOX_SOUND_HOST", "ROBBOX_REGISTRY_HOST"):
        defaults = set(re.findall(r"\$\{" + variable + r":-([^}]+)\}", deploy + update))
        assert len(defaults) == 1, f"{variable}: в workflow умолчаний не одно: {defaults}"
        assert f"${{{variable}:-{defaults.pop()}}}" in script, f"умолчание {variable} в скрипте другое"
    assert 'main_port="${ROBBOX_MAIN_SSH_PORT:-22}"' in script
    assert ":8000" in update and 'zenoh_rest_port="${DIAGNOSE_ZENOH_REST_PORT:-8000}"' in script


def test_workflow_reads_the_network_and_never_changes_it():
    """Прежний workflow делал `nmcli connection up ROS2`: на katana это отрезало бы её от площадки."""
    workflow = WORKFLOW.read_text(encoding="utf-8")
    commands = "\n".join(line for line in workflow.splitlines() if not line.lstrip().startswith("#"))

    assert "bash scripts/ci/diagnose_runner_network.sh" in commands
    for forbidden in ("nmcli", "connection up", "ip link set", "ip route add", "ping "):
        assert forbidden not in commands, f"в workflow осталась команда «{forbidden}»"
    script_commands = "\n".join(
        line for line in SCRIPT.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")
    )
    for forbidden in (r"\bnmcli\b", r"\bsudo\b", r"\bsshpass\b", r"\bssh -", r"\bip (link|route|addr)\b"):
        assert not re.search(forbidden, script_commands), f"скрипт диагностики зовёт «{forbidden}»"

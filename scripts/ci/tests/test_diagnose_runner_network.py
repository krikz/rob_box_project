"""Диагностика сети раннера проверяет те цели, которыми ходит деплой, и сеть не меняет (#5411).

С 10.12.2026 раннеры стоят в сети площадки, платы робота — за роутером робота (#4375). Прежний workflow
`L-Diagnose Runner Network` подключал раннер к Wi-Fi робота и пинговал адреса 10.1.1.x. Новый зовёт
`scripts/ci/diagnose_runner_network.sh`: соединения TCP и запросы GET по адресам из переменных раннера.

Скрипт идёт через bash; платы, реестр и REST zenoh — серверы на 127.0.0.1 в этом же процессе. Без сети.

Метки TOS (11.12.2026). Сеансы ssh с раннера замирали сразу после входа: до машины раннера не доходили пакеты
с метками 0x08 и 0x10, которые ставит sshd плат. Порт был открыт, баннер приходил, и диагностика была зелёной.
Теперь скрипт шлёт эхо-запросы с метками (`scripts/ci/icmp_tos_probe.py`). В тестах пробу заменяет подставная
программа: ICMP в CI недоступен.
"""

from __future__ import annotations

import http.server
import os
import re
import shutil
import socket
import socketserver
import stat
import struct
import subprocess
import sys
import threading
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "ci" / "diagnose_runner_network.sh"
PROBE = REPO / "scripts" / "ci" / "icmp_tos_probe.py"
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


FAKE_TOS_PROBE = """#!/usr/bin/env bash
# Подставная проба меток TOS: <адрес> <метка> <срок>. Пишет вызов в журнал.
# FAKE_TOS_PLAIN_CODE — код для запроса без метки; FAKE_TOS_LOST — метки через пробел, на которые ответа нет.
echo "$1 $2 $3" >>"$FAKE_TOS_LOG"
if [ "$2" = 0 ]; then
    exit "${FAKE_TOS_PLAIN_CODE:-0}"
fi
case " ${FAKE_TOS_LOST:-} " in
    *" $2 "*) exit 1 ;;
esac
exit 0
"""


def _fake_tos_probe(tmp_path: Path) -> dict[str, str]:
    probe = tmp_path / "fake_tos_probe.sh"
    probe.write_text(FAKE_TOS_PROBE, encoding="utf-8")
    probe.chmod(probe.stat().st_mode | stat.S_IXUSR)
    return {"DIAGNOSE_TOS_PROBE": str(probe), "FAKE_TOS_LOG": str(tmp_path / "tos_probe.log")}


def _tos_calls(tmp_path: Path) -> list[str]:
    log = tmp_path / "tos_probe.log"
    return log.read_text(encoding="utf-8").splitlines() if log.exists() else []


def _run(tmp_path: Path, **env_extra: str) -> tuple[subprocess.CompletedProcess, str]:
    summary = tmp_path / "summary.md"
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "DIAGNOSE_TIMEOUT": "2",
        "GITHUB_STEP_SUMMARY": str(summary),
        **_fake_tos_probe(tmp_path),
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


TOS_ROW = "путь до плат, метки TOS"


def test_tos_marks_are_probed_once_per_board_address(tmp_path, listen):
    """За пробросом портов у трёх плат один адрес: три запроса, а не девять."""
    result, _ = _run(tmp_path, **_healthy(listen))

    assert result.returncode == 0, result.stdout + result.stderr
    row = _row(result.stdout, TOS_ROW)
    assert row.startswith("| ✅ |") and "`127.0.0.1`" in row and "с метками 0x10 и 0x08 приходят" in row
    assert _tos_calls(tmp_path) == ["127.0.0.1 0 2", "127.0.0.1 0x10 2", "127.0.0.1 0x08 2"]


def test_lost_marked_replies_make_the_run_red_while_ssh_ports_look_fine(tmp_path, listen):
    """Отказ 11.12.2026: порт открыт, баннер ssh приходит, а пакеты с меткой до раннера не доходят."""
    result, _ = _run(tmp_path, **_healthy(listen), FAKE_TOS_LOST="0x08")

    assert result.returncode == 1, result.stdout + result.stderr
    row = _row(result.stdout, TOS_ROW)
    assert row.startswith("| ❌ |") and "без метки приходит, с меткой 0x08 — нет" in row
    assert "Сеанс ssh замрёт сразу после входа" in row and "katana-address-move.md, §9.6" in row
    for board in ("Main Pi", "Vision Pi", "Sound Pi"):
        assert _row(result.stdout, f"{board}, ssh").startswith("| ✅ |")
    assert "Обязательных целей не отвечает: 1" in result.stdout


def test_both_lost_marks_are_named(tmp_path, listen):
    result, _ = _run(tmp_path, **_healthy(listen), FAKE_TOS_LOST="0x08 0x10")

    assert result.returncode == 1, result.stdout + result.stderr
    assert "с меткой 0x10 0x08 — нет" in _row(result.stdout, TOS_ROW)


@pytest.mark.parametrize(
    ("plain_code", "message"),
    [
        ("1", "на эхо-запрос без метки ответа нет за 2 с: метки TOS не проверены"),
        ("3", "проба ICMP недоступна (нет python3 или прав на сокет): метки TOS не проверены"),
    ],
)
def test_tos_check_that_cannot_run_is_a_warning_not_a_verdict(tmp_path, listen, plain_code, message):
    """Нет ответа и без метки либо нет прав на ICMP — про метки сказать нечего: предупреждение, код 0."""
    result, _ = _run(tmp_path, **_healthy(listen), FAKE_TOS_PLAIN_CODE=plain_code, FAKE_TOS_LOST="0x08 0x10")

    assert result.returncode == 0, result.stdout + result.stderr
    row = _row(result.stdout, TOS_ROW)
    assert row.startswith("| ⚠️ |") and message in row
    assert _tos_calls(tmp_path) == ["127.0.0.1 0 2"], "после негодной пробы без метки запросы с метками не нужны"


def test_each_distinct_board_address_gets_its_own_tos_row(tmp_path, listen):
    """Раннер в сети робота: у плат три адреса, у каждого свой путь."""
    env = _healthy(listen) | {"ROBBOX_VISION_HOST": "127.0.0.2", "ROBBOX_SOUND_HOST": "127.0.0.3"}

    result, _ = _run(tmp_path, **env)

    rows = [line for line in result.stdout.splitlines() if f"| {TOS_ROW} |" in line]
    assert [re.search(r"`(127\.0\.0\.\d)`", row).group(1) for row in rows] == ["127.0.0.1", "127.0.0.2", "127.0.0.3"]
    assert len(_tos_calls(tmp_path)) == 9


def test_real_probe_is_the_python_file_next_to_the_script():
    script = SCRIPT.read_text(encoding="utf-8")

    assert 'python3 "$script_dir/icmp_tos_probe.py" "$1" "$2" "$timeout_s"' in script
    assert PROBE.is_file()


def _load_probe():
    sys.path.insert(0, str(PROBE.parent))
    try:
        import icmp_tos_probe
    finally:
        sys.path.pop(0)
    return icmp_tos_probe


def test_probe_builds_a_valid_echo_request():
    probe = _load_probe()

    packet = probe.echo_request(0x1234, 7, b"token-of-12b")

    kind, code, _checksum, identifier, sequence = struct.unpack("!BBHHH", packet[:8])
    assert (kind, code, identifier, sequence) == (8, 0, 0x1234, 7)
    assert packet[8:] == b"token-of-12b"
    assert probe.checksum(packet) == 0, "сумма пакета вместе с полем контрольной суммы должна дать ноль"
    assert probe.checksum(b"\x00\x01\xf2\x03\xf4\xf5\xf6\xf7") == 0x220D, "пример из RFC 1071"


def test_probe_recognises_only_the_reply_to_its_own_request():
    probe = _load_probe()
    token = b"token-of-12b"
    reply = struct.pack("!BBHHH", 0, 0, 0, 0x1234, 7) + token
    ip_header = bytes([0x45]) + bytes(19)

    assert probe.is_reply(reply, False, token)
    assert probe.is_reply(ip_header + reply, True, token)
    assert probe.is_reply(bytes([0x46]) + bytes(23) + reply, True, token), "заголовок IP с опциями длиннее 20 байт"
    assert not probe.is_reply(reply, False, b"another-12-b")
    assert not probe.is_reply(struct.pack("!BBHHH", 8, 0, 0, 0x1234, 7) + token, False, token), "это запрос, не ответ"
    assert not probe.is_reply(ip_header + reply, False, token), "без разбора заголовка IP ответ не узнаётся"
    assert not probe.is_reply(b"", True, token)


@pytest.mark.parametrize(
    "arguments",
    [
        [],
        ["192.168.2.121"],
        ["192.168.2.121", "0x08"],
        ["192.168.2.121", "метка", "3"],
        ["192.168.2.121", "256", "3"],
        ["192.168.2.121", "0x08", "0"],
        ["192.168.2.121", "0x08", "3", "лишнее"],
    ],
)
def test_probe_rejects_bad_arguments(arguments, capsys):
    probe = _load_probe()

    assert probe.main(arguments) == 2
    assert "icmp_tos_probe.py <адрес> <метка TOS> <срок, с>" in capsys.readouterr().err


def test_probe_reports_an_unparsable_address_as_impossible():
    """Имя с пустой частью отвергается до запроса DNS: тест сети не трогает."""
    assert _load_probe().main(["узел..без-части", "0x08", "1"]) == 3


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

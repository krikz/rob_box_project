#!/usr/bin/env python3
"""Проба хода диалога изнутри контейнера голоса (``docker/sound/compose.turn-trial.yaml``, #6302).

Запускает ``run.sh`` через ``docker compose exec``. Порядок:

1. пробный корень TLS и сертификат подставных облаков (``openssl``), сами облака (``fake_services.py``);
2. отметка ``ready`` — её ждут соседние контейнеры (супервизор, арбитр, бот Telegram);
3. ожидание роутера zenoh (соседний контейнер в той же сети);
4. штатный вход контейнера голоса: ``ros_with_namespace.sh`` → ``start_voice_assistant.sh`` → файл запуска;
5. узел пробы ``turn_driver.py`` с планом реплик;
6. отметка ``plan_done``; ждём отметку ``sides_stopped`` — ``run.sh`` останавливает соседние контейнеры раньше
   подставных облаков, иначе бот Telegram встретил бы остановку опроса ошибками сети;
7. SIGINT штатному входу (как ``docker stop`` с ``stop_signal: SIGINT``), код возврата и время остановки;
8. итог шагов — ``summary.json``.

Всё, что проба пишет, лежит в ``/out``: журналы, события, тела запросов к модели, отметки (``/out/marks``) и TLS
(``/out/tls``). Только стандартная библиотека.

Запуск: ``orchestrate.py [план.json]``
"""

from __future__ import annotations

import json
import os
import shutil
import signal
import socket
import ssl
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any, Dict, List

OUT = Path("/out")
TLS = OUT / "tls"
MARKS = OUT / "marks"
TRIAL = Path("/trial")
ROS_SHELL = "source /opt/ros/${ROS_DISTRO}/setup.bash; source /ws/install/setup.bash; "
#: Штатный вход контейнера голоса — команда службы voice-assistant в docker-compose.yaml (сверяет тест пробы).
VOICE_ENTRY = ["/ros_scripts/ros_with_namespace.sh", "/bin/bash", "/scripts/start_voice_assistant.sh"]
WRAPPER = VOICE_ENTRY[0]
#: Имена, которые подставные облака обслуживают: они же в ``extra_hosts`` контейнера голоса.
CLOUD_HOSTS = ("api.deepseek.com", "api.minimax.io", "api.telegram.org")
ROUTER_PORT = 7447
ROUTER_REST = "http://localhost:8000/@/local/router"
#: Сколько ждать, пока ``run.sh`` остановит соседние контейнеры.
SIDES_STOP_WAIT_S = 120.0
#: Сколько ждать выхода штатного входа после SIGINT.
VOICE_STOP_WAIT_S = 60.0
#: Запас сверх плана на работу узла пробы.
DRIVER_SLACK_S = 30.0
OPENSSL_CA = """[req]
distinguished_name = dn
x509_extensions = v3_ca
prompt = no
[dn]
CN = rob_box turn trial CA
[v3_ca]
basicConstraints = critical,CA:TRUE
keyUsage = critical,keyCertSign,cRLSign
subjectKeyIdentifier = hash
"""
OPENSSL_LEAF = """basicConstraints = critical,CA:FALSE
keyUsage = critical,digitalSignature,keyEncipherment
extendedKeyUsage = serverAuth
subjectAltName = {names},DNS:localhost,IP:127.0.0.1
subjectKeyIdentifier = hash
authorityKeyIdentifier = keyid:always
"""

summary: Dict[str, Any] = {"steps": []}
_started = time.monotonic()


def step(name: str, **details: Any) -> None:
    record = {"t": round(time.monotonic() - _started, 1), "step": name, **details}
    summary["steps"].append(record)
    print(json.dumps(record, ensure_ascii=False), flush=True)


def default_sigint() -> None:
    """Дочерний процесс реагирует на SIGINT как обычно: фоновый запуск из оболочки сигнал глушит."""
    signal.signal(signal.SIGINT, signal.SIG_DFL)


def clean_out() -> None:
    """Убрать следы прошлого прогона: проба пишет в каталог, который человек мог дать повторно."""
    for name in ("tls", "marks"):
        shutil.rmtree(OUT / name, ignore_errors=True)
    for pattern in ("*.log", "*.jsonl", "llm_request_*.json", "summary.json", "plan.json", "sides.json"):
        for stale in OUT.glob(pattern):
            stale.unlink()
    TLS.mkdir(parents=True)
    MARKS.mkdir(parents=True)


def make_tls() -> None:
    """Пробный корень и сертификат подставных облаков: строгую проверку X.509 Python 3.13+ они проходят."""
    (TLS / "ca.cnf").write_text(OPENSSL_CA, encoding="utf-8")
    names = ",".join(f"DNS:{host}" for host in CLOUD_HOSTS)
    (TLS / "leaf.ext").write_text(OPENSSL_LEAF.format(names=names), encoding="utf-8")
    commands = [
        ["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "2", "-config", str(TLS / "ca.cnf"),
         "-keyout", str(TLS / "ca.key"), "-out", str(TLS / "ca.pem")],
        ["openssl", "req", "-newkey", "rsa:2048", "-nodes", "-subj", f"/CN={CLOUD_HOSTS[0]}",
         "-keyout", str(TLS / "server.key"), "-out", str(TLS / "server.csr")],
        ["openssl", "x509", "-req", "-in", str(TLS / "server.csr"), "-CA", str(TLS / "ca.pem"),
         "-CAkey", str(TLS / "ca.key"), "-CAcreateserial", "-days", "2", "-extfile", str(TLS / "leaf.ext"),
         "-out", str(TLS / "server.pem")],
    ]
    for command in commands:
        result = subprocess.run(command, capture_output=True, text=True)
        if result.returncode != 0:
            step("tls_failed", command=command[:3], stderr=result.stderr[-400:])
            sys.exit(2)


def wait_port(port: int, seconds: float) -> bool:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=1.0):
                return True
        except OSError:
            time.sleep(0.5)
    return False


def wait_mark(name: str, seconds: float) -> bool:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if (MARKS / name).exists():
            return True
        time.sleep(0.5)
    return False


def start_clouds() -> subprocess.Popen:
    clouds = subprocess.Popen(
        [sys.executable, str(TRIAL / "fake_services.py"), str(TLS / "server.pem"), str(TLS / "server.key"),
         str(OUT), str(MARKS)],
        stdout=open(OUT / "fake_services.log", "w"), stderr=subprocess.STDOUT)
    step("clouds_port", up=wait_port(443, 15))
    context = ssl.create_default_context(cafile=str(TLS / "ca.pem"))
    with urllib.request.urlopen(f"https://{CLOUD_HOSTS[0]}/user/balance", context=context, timeout=5) as response:
        step("clouds_tls", status=response.status, strict=bool(context.verify_flags & ssl.VERIFY_X509_STRICT))
    return clouds


def wait_router() -> None:
    step("router_port", up=wait_port(ROUTER_PORT, 60))
    try:
        with urllib.request.urlopen(ROUTER_REST, timeout=5) as response:
            step("router_rest", status=response.status)
    except OSError as error:
        step("router_rest", error=repr(error))


def run_driver(plan_path: Path, plan: Dict[str, Any], env: Dict[str, str]) -> Any:
    command = ROS_SHELL + (f"exec python3 {TRIAL / 'turn_driver.py'} {OUT / 'turn_events.jsonl'} {plan_path} {MARKS}")
    driver = subprocess.Popen([WRAPPER, "/bin/bash", "-c", command], stdout=open(OUT / "driver.log", "w"),
                              stderr=subprocess.STDOUT, env=env)
    last_at = plan["steps"][-1]["at_s"] if plan["steps"] else 0.0
    budget = plan["wait_dialog_s"] + plan["settle_s"] + last_at + plan["tail_s"] + DRIVER_SLACK_S
    try:
        return driver.wait(timeout=budget)
    except subprocess.TimeoutExpired:
        driver.kill()
        return "timeout"


def stop_voice(voice: subprocess.Popen) -> None:
    alive = voice.poll() is None
    stopped_at = time.monotonic()
    if alive:
        voice.send_signal(signal.SIGINT)
    try:
        code: Any = voice.wait(timeout=VOICE_STOP_WAIT_S)
    except subprocess.TimeoutExpired:
        voice.kill()
        code = "killed"
    step("voice_stopped", alive_before=alive, rc=code, seconds=round(time.monotonic() - stopped_at, 1))


def main(argv: List[str]) -> None:
    plan_path = Path(argv[1]) if len(argv) > 1 else TRIAL / "plan.json"
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    clean_out()
    shutil.copyfile(plan_path, OUT / "plan.json")
    make_tls()
    step("tls_ready")
    env = dict(os.environ, SSL_CERT_FILE=str(TLS / "ca.pem"))
    clouds = start_clouds()
    (MARKS / "ready").write_text("ok", encoding="utf-8")
    wait_router()

    voice = subprocess.Popen(VOICE_ENTRY, stdout=open(OUT / "voice.log", "w"), stderr=subprocess.STDOUT, env=env,
                             preexec_fn=default_sigint)
    step("voice_started", pid=voice.pid)
    step("driver_finished", rc=run_driver(plan_path, plan, env), voice_alive=voice.poll() is None)

    (MARKS / "plan_done").write_text("ok", encoding="utf-8")
    step("sides_stopped", seen=wait_mark("sides_stopped", SIDES_STOP_WAIT_S))
    stop_voice(voice)
    clouds.terminate()
    (OUT / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main(sys.argv)

#!/usr/bin/env python3
"""Проверки консоли площадки после выкатки — строки 1–7 раздела 4.4 docs/runbooks/lyrical-first-trial.md (#6302).

Одна команда вместо семи: после каждого набора консоль проверял один человек по таблице руками. Теперь это может
сделать любой, у кого есть ssh на машину площадки и на Main Pi.

    python scripts/quest/site_trial_checks.py --site-ssh ros2@<площадка> --gateway-ssh ros2@<Main Pi>
    python scripts/quest/site_trial_checks.py ... --tables      # и строка 7: сверка таблиц шлюза и площадки
    python3 scripts/quest/site_trial_checks.py --site-local --gateway-ssh <Main Pi> --ssh-config <файл>  # на katana
    SSHPASS=… python3 scripts/quest/site_trial_checks.py --site-local --gateway-ssh <Main Pi> --ssh-password-env SSHPASS
        # шаг выкатки: у раннера ключа на платах нет, вход по паролю через sshpass (строка 7 — только по ключу)

Строки: 1 — образ и здоровье консоли; 2 — одна версия rmw_zenoh у консоли и платы; 3 — шлюз на Main Pi взял правила
Lyrical (ключи `_buf_cpu`), здоров, соседей-роутеров два; 4 — `/healthz`: робот слышен, служба руля есть, версии
сообщений совпали; 5 — в журнале консоли нет трасс и «разных версий сообщений»; 6 — данные идут через шлюз: лидар,
цветная и потолочная камеры; 7 (с `--tables`) — scripts/quest/site_tables_check.py.

Код выхода: 0 — все строки PASS; 1 — есть FAIL; 2 — машина не ответила по ssh. WARN (например, потолочная камера
идёт 15 кадров/с — не сработало прореживание шлюза) — записать, не откат.

Только чтение: docker inspect/exec, curl к /healthz и REST шлюза, `ros2 topic hz`. Строку 7 скрипт сам не запускает
(WARN «не запускал»), пока любой контейнер Main Pi или стека площадки моложе 10 минут: zenohd под запросом таблиц во
время объявлений встаёт (zenoh#2581; 22.12.2026 так повис шлюз через 7 минут после выкатки). Перезапуски Vision и
Sound отсюда не видны — после их выкатки тоже выждать.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

CONSOLE = "rob-box-quest-site"
GATEWAY = "zenoh-site-gateway"
# Контейнер Main Pi с rmw_zenoh того же дистрибутива, что у узлов робота.
MAIN_RMW_CONTAINER = "lslidar"
# /healthz консоли — curl внутри её же контейнера (сеть хоста, curl в образе есть — им ходит healthcheck): у раннера
# выкатки своего curl может не быть.
HEALTHZ = "http://127.0.0.1:8766/healthz"
GATEWAY_REST = "http://127.0.0.1:8001/@/local/router"
SSH_OPTIONS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=15"]
# Перед ssh: ["sshpass", "-e"] с паролем из окружения (`--ssh-password-env`). У раннера выкатки ключа на платах нет —
# шаги плат ходят по паролю; 22.12.2026 (набор №9) шаг §4.4 без этого упал на «Permission denied».
SSH_PREFIX: list[str] = []
# Машина площадки — эта же (`--site-local`): команды идут через bash без ssh. Так скрипт идёт на самой katana и в
# шаге выкатки: раннер работает на ней с сокетом docker хоста.
LOCAL = "local"
# Образ консоли площадки: quest-<дистрибутив>-dev-<коммит>-<архитектура> (scripts/ci/build_site_image.py).
IMAGE_TAG = re.compile(r":quest-(?P<distro>[a-z]+)-dev-(?P<commit>[0-9a-f]{7})-(?P<arch>amd64|arm64)$")
# Темы строки 6: (тема, наименьшая и наибольшая частота нормы, Гц). Потолочная камера на роботе — 15 Гц, шлюз
# прореживает её до 5 (docker/main/config/site_gateway, правило site-ceiling-camera).
RATE_TOPICS = (
    ("/scan", 9.0, 11.0),
    ("/camera/camera/color/image_raw/compressed", 4.0, 6.0),
    ("/ceiling_camera/image_raw/compressed", 4.0, 6.0),
)
CEILING_TOPIC = RATE_TOPICS[2][0]
ROBOT_AGE_MAX_MS = 500
# Строка 7 опрашивает таблицы роутеров. zenohd 1.10 под таким запросом во время объявлений встаёт навсегда
# (zenoh#2581): 22.12.2026 02:03Z сверка через 7 минут после пересоздания шлюза выкаткой повесила шлюз на Main Pi.
# Поэтому строку 7 скрипт сам не запускает, пока любой контейнер Main Pi или стека площадки моложе этого срока.
QUIET_MIN_S = 600
# Возраст контейнеров: «<имя> <секунд с запуска>» на строку; время считает сама машина (часы ПК не нужны).
SITE_CONTAINERS = "--filter name=zenoh-site --filter name=rob-box-quest-site"


def ages_command(filters: str = "") -> str:
    """Команда для машины: «<контейнер> <секунд с запуска>» по работающим контейнерам (фильтр docker ps)."""
    return (
        f"now=$(date +%s); for c in $(docker ps --format '{{{{.Names}}}}' {filters}); do "
        's=$(docker inspect -f \'{{.State.StartedAt}}\' "$c"); echo "$c $((now - $(date -d "$s" +%s)))"; done'
    )


@dataclass(frozen=True)
class Row:
    number: str
    name: str
    verdict: str  # PASS | WARN | FAIL
    detail: str

    def line(self) -> str:
        return f"[{self.number}] {self.name}: {self.verdict} — {self.detail}"


class SshError(RuntimeError):
    """Машина не ответила по ssh."""


# --- суждения по сырому выводу (без сети) -----------------------------------------------------------------------


def judge_console(inspect: str) -> Row:
    """Строка 1: `docker inspect … '{{.Config.Image}} {{.State.Health.Status}} {{.RestartCount}}'`."""
    parts = inspect.split()
    if len(parts) != 3:
        return Row("1", "консоль", "FAIL", f"контейнера {CONSOLE} нет или ответ не по форме: {inspect.strip()[:120]!r}")
    image, health, restarts = parts
    match = IMAGE_TAG.search(image)
    problems = []
    if health != "healthy":
        problems.append(f"здоровье {health}")
    if restarts != "0":
        problems.append(f"перезапусков {restarts}")
    if match is None:
        problems.append("тег образа не вида quest-<дистрибутив>-dev-<коммит>-<архитектура>")
    detail = f"{image.rsplit('/', 1)[-1]}, {health}, перезапусков {restarts}"
    return Row(
        "1", "консоль", "FAIL" if problems else "PASS", detail + (f" ({'; '.join(problems)})" if problems else "")
    )


def upstream_version(dpkg_version: str) -> str:
    """`0.10.9-1resolute.20261211.113911` → `0.10.9`: версия автора без хвоста сборки пакета."""
    return dpkg_version.strip().split("-", 1)[0]


def judge_rmw(console_version: str, main_version: str) -> Row:
    """Строка 2: версия автора rmw_zenoh у консоли и у платы одна (хвост синхронизации может отличаться)."""
    console, main = upstream_version(console_version), upstream_version(main_version)
    detail = f"консоль {console_version.strip() or '—'}, Main {main_version.strip() or '—'}"
    if not console or not main:
        return Row("2", "rmw_zenoh", "FAIL", detail + " (версия не прочитана)")
    return Row("2", "rmw_zenoh", "PASS" if console == main else "FAIL", detail)


def judge_gateway(buf_cpu_rules: str, health: str, router_rest: str) -> Row:
    """Строка 3: правила Lyrical (ключи `_buf_cpu`) в конфиге шлюза, шлюз здоров, соседей-роутеров два."""
    try:
        rules = int(buf_cpu_rules.strip())
    except ValueError:
        rules = -1
    routers = len(re.findall(r'"whatami":\s?"router"', router_rest))
    problems = []
    if rules <= 0:
        problems.append("нет правил _buf_cpu — шлюз на правилах Humble, камер и звука на площадке не будет")
    if health.strip() != "healthy":
        problems.append(f"здоровье {health.strip() or '—'}")
    if routers < 2:
        problems.append(f"соседей-роутеров {routers}: нет линка к роутеру платы или к площадке")
    detail = f"правил _buf_cpu {rules}, {health.strip() or '—'}, роутеров в REST {routers}"
    return Row(
        "3", "шлюз Main Pi", "FAIL" if problems else "PASS", detail + (f" ({'; '.join(problems)})" if problems else "")
    )


def judge_healthz(text: str) -> Row:
    """Строка 4: `/healthz` консоли — робот слышен, служба руля есть, версии сообщений совпали."""
    try:
        health = json.loads(text)
        robot = health["robot"]
    except (ValueError, KeyError, TypeError):
        return Row("4", "/healthz", "FAIL", f"ответ не JSON консоли: {text.strip()[:120]!r}")
    age = robot.get("age_ms")
    supervisor = robot.get("supervisor_service")
    mismatch = robot.get("type_mismatch")
    problems = []
    if not isinstance(age, (int, float)) or age < 0 or age > ROBOT_AGE_MAX_MS:
        problems.append(f"робот не слышен (age_ms {age})")
    if supervisor != "ok":
        problems.append(f"служба руля {supervisor}")
    if mismatch is None:
        problems.append("поля type_mismatch нет — образ старше #6464")
    elif mismatch:
        problems.append(f"разные версии сообщений: {', '.join(map(str, mismatch))[:200]}")
    hil = health.get("hil") or {}
    detail = (
        f"status {health.get('status')}, age_ms {age}, supervisor_service {supervisor}, "
        f"dock_service {robot.get('dock_service')}, type_mismatch {mismatch}, сеансов {health.get('sessions_active')}"
        + (f", стенд HIL: {hil.get('world')}" if hil.get("on") else "")
    )
    return Row(
        "4", "/healthz", "FAIL" if problems else "PASS", detail + (f" ({'; '.join(problems)})" if problems else "")
    )


def judge_journal(count: str) -> Row:
    """Строка 5: число строк журнала консоли с трассой или «разные версии сообщений»."""
    try:
        bad = int(count.strip().splitlines()[0]) if count.strip() else 0
    except ValueError:
        return Row("5", "журнал консоли", "FAIL", f"счёт не прочитан: {count.strip()[:80]!r}")
    return Row("5", "журнал консоли", "PASS" if bad == 0 else "FAIL", f"трасс и «разных версий сообщений» {bad}")


def average_rate(hz_output: str) -> float | None:
    """Последняя строка `average rate: X` вывода `ros2 topic hz`."""
    rates = re.findall(r"average rate:\s*([0-9.]+)", hz_output)
    return float(rates[-1]) if rates else None


def judge_rates(outputs: dict[str, str]) -> Row:
    """Строка 6: частоты тем на консоли. Потолочная 15 Гц — WARN (прореживание шлюза не сработало), не откат."""
    parts, failed, warned = [], False, False
    for topic, low, high in RATE_TOPICS:
        rate = average_rate(outputs.get(topic, ""))
        if rate is None:
            parts.append(f"{topic} нет данных")
            failed = True
            continue
        parts.append(f"{topic} {rate:.2f}")
        if low <= rate <= high:
            continue
        if topic == CEILING_TOPIC and rate > high:
            warned = True
            parts[-1] += " (прореживание шлюза не сработало — записать)"
        else:
            failed = True
            parts[-1] += f" (норма {low:g}–{high:g})"
    verdict = "FAIL" if failed else "WARN" if warned else "PASS"
    return Row("6", "данные через шлюз", verdict, ", ".join(parts) + " Гц")


# --- сбор с машин -----------------------------------------------------------------------------------------------


def run_remote(host: str, command: str, timeout: float = 60.0) -> str:
    argv = ["bash", "-c", command] if host == LOCAL else [*SSH_PREFIX, "ssh", *SSH_OPTIONS, host, command]
    try:
        completed = subprocess.run(  # noqa: S603 — команда собрана из констант скрипта
            argv,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout,
        )
    except subprocess.TimeoutExpired as error:
        raise SshError(f"{host}: нет ответа за {timeout:g} с") from error
    if completed.returncode == 255 and host != LOCAL:
        raise SshError(f"{host}: ssh — {completed.stderr.strip()[-200:]}")
    return completed.stdout


def collect(site: str, gateway: str) -> list[Row]:
    rmw = "bash -c 'dpkg-query -W -f=\\${Version} \"ros-${ROS_DISTRO}-rmw-zenoh-cpp\"'"
    rows = [
        judge_console(
            run_remote(
                site,
                f"docker inspect {CONSOLE} --format " "'{{.Config.Image}} {{.State.Health.Status}} {{.RestartCount}}'",
            )
        )
    ]
    rows.append(
        judge_rmw(
            run_remote(site, f"docker exec {CONSOLE} {rmw}"),
            run_remote(gateway, f"docker exec {MAIN_RMW_CONTAINER} {rmw}"),
        )
    )
    rows.append(
        judge_gateway(
            run_remote(gateway, f"docker exec {GATEWAY} grep -c _buf_cpu /tmp/zenoh_site_gateway.json5"),
            run_remote(gateway, f"docker inspect {GATEWAY} --format '{{{{.State.Health.Status}}}}'"),
            run_remote(gateway, f"curl -s --max-time 5 {GATEWAY_REST}"),
        )
    )
    rows.append(judge_healthz(run_remote(site, f"docker exec {CONSOLE} curl -s --max-time 5 {HEALTHZ}")))
    rows.append(
        judge_journal(
            run_remote(
                site, f"docker logs {CONSOLE} 2>&1 | grep -v PIN | grep -c -E 'Traceback|разные версии сообщений'"
            )
        )
    )
    rates = {
        topic: run_remote(
            site, f"docker exec {CONSOLE} /ros_scripts/ros_tool.sh -t 9 ros2 topic hz {topic} 2>&1", timeout=90.0
        )
        for topic, _low, _high in RATE_TOPICS
    }
    rows.append(judge_rates(rates))
    return rows


def parse_ages(text: str) -> dict[str, int]:
    """Вывод :func:`ages_command` → контейнер → секунд с запуска. Строку не по форме пропускает."""
    ages: dict[str, int] = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 2 and re.fullmatch(r"-?\d+", parts[1]):
            ages[parts[0]] = int(parts[1])
    return ages


def judge_quiet(ages: dict[str, int]) -> Row | None:
    """Можно ли опрашивать таблицы: ``None`` — можно; иначе строка 7 WARN «не запускал» с самым молодым контейнером.

    Пустой возраст — тоже «нельзя»: не прочитали — не знаем, кончились ли перезапуски.
    """
    if not ages:
        return Row("7", "службы и подписки робота у площадки", "WARN", "не запускал: возраст контейнеров не прочитан")
    name, age = min(ages.items(), key=lambda item: item[1])
    if age >= QUIET_MIN_S:
        return None
    return Row(
        "7",
        "службы и подписки робота у площадки",
        "WARN",
        f"не запускал: {name} поднят {age} с назад (меньше {QUIET_MIN_S} с) — объявления могут ещё идти, а запрос "
        f"таблиц в это время вешает zenohd (zenoh#2581); повторить через {QUIET_MIN_S - age} с",
    )


def tables_row(site: str, gateway: str) -> Row:
    """Строка 7: сверка таблиц шлюза и роутера площадки (scripts/quest/site_tables_check.py)."""
    script = Path(__file__).with_name("site_tables_check.py")
    site_args = [] if site == LOCAL else ["--site-ssh", site]
    completed = subprocess.run(  # noqa: S603
        [sys.executable, str(script), "--gateway-ssh", gateway, *site_args],
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=300,
    )
    last = (completed.stdout.strip().splitlines() or [completed.stderr.strip()[-200:]])[-1]
    verdict = {0: "PASS", 1: "FAIL"}.get(completed.returncode, "FAIL")
    return Row("7", "службы и подписки робота у площадки", verdict, f"код {completed.returncode}: {last}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    site = parser.add_mutually_exclusive_group(required=True)
    site.add_argument("--site-ssh", help="ssh-адрес машины площадки (консоль)")
    site.add_argument("--site-local", action="store_true", help="скрипт идёт на самой машине площадки: без ssh")
    parser.add_argument("--gateway-ssh", required=True, help="ssh-адрес Main Pi (шлюз)")
    parser.add_argument("--ssh-config", help="файл настроек ssh (ssh -F), например у раннера выкатки")
    parser.add_argument("--ssh-options", help="ключи ssh одной строкой (у раннера выкатки — $SSH_OPTS)")
    parser.add_argument(
        "--ssh-password-env",
        # dest без «password»: CodeQL по имени считал ИМЯ переменной паролем и красил печать ниже (#6881, clear-text logging)
        dest="sshpass_env",
        metavar="ИМЯ",
        help="пароль ssh — из этой переменной окружения, через sshpass -e (в строке команды его нет); у раннера выкатки",
    )
    parser.add_argument(
        "--tables",
        action="store_true",
        help=f"и строка 7; не идёт, пока контейнер Main Pi или стека площадки моложе {QUIET_MIN_S} с (zenoh#2581)",
    )
    args = parser.parse_args(argv)
    if args.ssh_options:
        SSH_OPTIONS[:0] = shlex.split(args.ssh_options)
    if args.ssh_config:
        SSH_OPTIONS[:0] = ["-F", args.ssh_config]
    if args.sshpass_env:
        password = os.environ.get(args.sshpass_env, "")
        if not password:
            print(f"site_trial_checks: переменная {args.sshpass_env} пуста — пароля ssh нет", file=sys.stderr)
            return 2
        os.environ["SSHPASS"] = password
        SSH_PREFIX[:] = ["sshpass", "-e"]
        # ssh берёт первое значение ключа: BatchMode=no раньше умолчания — иначе пароль не спрашивается вовсе.
        SSH_OPTIONS[:0] = ["-o", "BatchMode=no"]
    site_host = LOCAL if args.site_local else args.site_ssh
    try:
        rows = collect(site_host, args.gateway_ssh)
    except SshError as error:
        print(f"site_trial_checks: {error}", file=sys.stderr)
        return 2
    if args.tables:
        try:
            ages = parse_ages(run_remote(args.gateway_ssh, ages_command()))
            ages.update(parse_ages(run_remote(site_host, ages_command(SITE_CONTAINERS))))
        except SshError as error:
            print(f"site_trial_checks: {error}", file=sys.stderr)
            return 2
        rows.append(judge_quiet(ages) or tables_row(site_host, args.gateway_ssh))
    for row in rows:
        print(row.line())
    failed = [row.number for row in rows if row.verdict == "FAIL"]
    warned = [row.number for row in rows if row.verdict == "WARN"]
    print(
        f"ИТОГ: FAIL {len(failed)}"
        + (f" (строки {', '.join(failed)})" if failed else "")
        + (f", WARN {len(warned)} (строки {', '.join(warned)})" if warned else "")
    )
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

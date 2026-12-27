#!/usr/bin/env python3
"""Проверка логов контейнеров одного Pi (шаг «[<Pi>] Check Container Logs»).

Раньше этот шаг был ~110 строк bash, продублированных в L-Deploy and Verify.yml
для каждого Pi (Vision, Main); с ADR-0159 Pi три, и копировать шаг в третий раз
значило держать три реализации одной логики (с неиспользуемыми EXCLUDE_*-
переменными в придачу). Здесь она одна, параметризована окружением — как
check_container_status.sh.

Что делает (поведение прежнего шага сохранено):
  * `docker compose ps --format json` на Pi → имена контейнеров;
  * граница текущего запуска: `docker inspect` → StartedAt и RestartCount
    (issue #5135). Логи читаются окном `--since StartedAt`: ошибка прежнего
    запуска, уже отработанная рестартом, не красит деплой;
  * внутри окна — первые 50 строк из `--tail 10000` (инициализация) и последние
    150 строк; склейка через разделитель;
  * строки старше StartedAt при RestartCount > 0 не прячутся: отдельный блок
    отчёта RECOVERED BEFORE START, без поднятия счётчиков;
  * `deployment_issue_dedup.extract_relevant_log_line` — critical и warning с
    исключениями по scope; разбор идёт после чтения дампов всех контейнеров Pi:
    каждому передаются дампы соседей (`sibling_logs`) — эхо health_monitor о
    слепоте proximity_guard сверяется со строкой самой ноды в контейнере
    proximity-guard;
  * текстовый отчёт (LOGS_FILE), outputs critical_count / warning_count в
    GITHUB_OUTPUT.

Отличия от bash-версии (осознанные, ADR-0018):
  * нет находок — LOGS_FILE пустой. Раньше он создавался через `echo ""`
    (1 байт), `[ -s ]` было истинно всегда, и диагностика пустого файла уходила
    в deploy-issue.
  * сбой SSH при чтении логов одного контейнера не валит шаг и не молчит:
    ::warning:: с именем контейнера и кодом (раньше `set -e` обрывал весь шаг
    на первом `No such container`);
  * код 255 — это сам ssh: связь с платой оборвалась. Ждём и повторяем команду, как
    board_ssh.sh; плата промолчала всё ожидание — одна critical-находка «журналы не
    проверены», а не «ошибок нет» (карточка #7176).

Контейнеры, которых выкатка не пересоздавала (restart_scope=changed, #6110, #6130):
  * их StartedAt раньше начала выкатки (DEPLOY_STARTED_AT). Окно журнала — с начала
    выкатки: раньше такие контейнеры пересоздавались всегда, и их журнал до выкатки
    не проверялся вовсе;
  * строки «Нода упала: /…» в этом окне — переход, не critical: ноду пересоздала эта
    выкатка в соседнем контейнере (17.12.2026: health_monitor в `perception` на Main Pi
    увидел, как `stt_node` на Sound Pi пропал на минуту). Настоящее падение ноды видно в
    журнале и статусе её собственного контейнера. В отчёте — блок DEPLOY TRANSIENT;
  * ошибки TF «extrapolation into the past» — туда же, если эта выкатка пересоздала того, кто держит дерево TF
    (TF_SOURCES), и с его старта прошло не больше TF_RESTART_WINDOW_SEC. Выкатка №33 (27.12.2026): сменилось описание
    робота, `nav2` остался и 10 секунд писал ERROR. Позже окна или без пересоздания — TF пропал сам: critical;
  * сводка health_monitor («--- Recent Errors ---») каждый период печатает последние ошибки
    заново, с возрастом «(Ns ago)». Возраст больше окна выкатки — событие было до выкатки:
    блок BEFORE DEPLOY, без счётчиков (17.12.2026, выкатка №47: «proximity_guard (1369s ago):
    нет свежих скана…» — с конца стенда HIL, за 19 минут до выкатки).

Окружение: PI_HOST, PI_USER, PI_COMPOSE_DIR, PI_SSH_OPTS (в них же ключ входа), SCOPE
(main|vision|sound), LOGS_FILE (по умолчанию <SCOPE>_logs.txt), GITHUB_OUTPUT
(опционально), DEPLOY_STARTED_AT (опционально, UTC вида 2026-12-17T13:56:41Z —
начало выкатки), BOARD_SILENT_WAIT_S и BOARD_SILENT_POLL_S (опционально — сколько
секунд ждать замолчавшую плату и с каким шагом).
"""

from __future__ import annotations

import importlib.util
import json
import os
import re
import shlex
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

SEPARATOR = "---[...SKIPPED MIDDLE LOGS...]---"
SSH_CALL_TIMEOUT_SEC = 120
SSH_SILENT = 255  # код самого ssh: до платы не дошли или связь оборвалась
# Обрывы Wi-Fi в мастерской длятся 60–115 с, перезагрузка платы — около двух минут.
BOARD_SILENT_WAIT_SEC = 180.0
BOARD_SILENT_POLL_SEC = 5.0
# Сколько отработанных рестартом строк показать в сводке. Больше — шум
# карточки; сам факт рестарта в заголовке блока виден и без списка.
RECOVERED_LINES_LIMIT = 5
# Строка «Initial conf: {...» zenohd — весь JSON-конфиг роутера в одну строку
# (десятки КБ). Она попадает в первые 50 строк и целиком уезжает в комментарий
# карточки деплоя как INITIALIZATION CONTEXT (issue #5124). В отчёте режем;
# сам лог и сырой текст finding не трогаем.
REPORT_LINE_LIMIT = 500
REPORT_LINE_MARK = " …[обрезано, {n} символов]"
# Нода пропала из графа: собственная строка context_aggregator и эхо health_monitor.
# У не пересозданного выкаткой контейнера в окне выкатки это переход (#6130).
NODE_DOWN_RE = re.compile(r"нода упала: /", re.IGNORECASE)
DEPLOY_TRANSIENT_LINES_LIMIT = 5
# Контейнеры Main Pi, которые держат дерево TF: описание робота и колёсная одометрия.
TF_SOURCES = ("robot-state-publisher", "ros2-control")
TF_PAST_RE = re.compile(r"\[(\d{9,}\.\d+)\] \[transformPoseInTargetFrame\]: Extrapolation Error .*into the past")
TF_RESTART_WINDOW_SEC = 30.0
# Возраст события в сводке health_monitor: «[ERROR] proximity_guard (1369s ago): …».
AGE_RE = re.compile(r"\((\d+)s ago\)")
# Запас к окну, секунды: сводку печатают раз в период, возраст в ней округлён.
AGE_MARGIN_SEC = 30
BEFORE_DEPLOY_LINES_LIMIT = 5

_DEDUP_PATH = Path(__file__).resolve().parent / "deployment_issue_dedup.py"
_spec = importlib.util.spec_from_file_location("deployment_issue_dedup", _DEDUP_PATH)
assert _spec is not None and _spec.loader is not None
dedup = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(dedup)

# (команда на Pi) -> (код возврата, stdout)
RemoteRunner = Callable[[str], "tuple[int, str]"]


class BoardSilent(Exception):
    """Плата молчала по ssh всё отведённое ожидание: журналы не прочитаны."""

    def __init__(self, spent_s: float) -> None:
        super().__init__(f"плата не ответила по ssh за {spent_s:.0f} с: журналы не проверены")


def make_ssh_runner(
    host: str,
    user: str,
    ssh_opts: str,
    *,
    silent_wait_s: float = BOARD_SILENT_WAIT_SEC,
    silent_poll_s: float = BOARD_SILENT_POLL_SEC,
) -> RemoteRunner:
    """Команды на плате по ssh; обрыв связи пережидаем и спрашиваем снова — все они только читают.

    Ожидание одно на все команды. Кончилось — ``BoardSilent``.
    """
    spent = 0.0

    def run(command: str) -> tuple[int, str]:
        nonlocal spent
        while True:
            started = time.monotonic()
            rc, out = run_once(command)
            if rc != SSH_SILENT:
                return rc, out
            if spent >= silent_wait_s:
                raise BoardSilent(spent)
            print(
                f"📡 плата не отвечает по ssh (молчит {spent:.0f} с из {silent_wait_s:.0f});"
                f" повтор через {silent_poll_s:.0f} с"
            )
            time.sleep(silent_poll_s)
            # Не меньше секунды за проход: при нулевой паузе цикл иначе не кончится.
            spent += max(time.monotonic() - started, 1.0)

    def run_once(command: str) -> tuple[int, str]:
        argv = ["ssh", *shlex.split(ssh_opts), f"{user}@{host}", command]
        try:
            proc = subprocess.run(
                argv,
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                errors="replace",
                timeout=SSH_CALL_TIMEOUT_SEC,
                check=False,
            )
        except subprocess.TimeoutExpired:
            return 124, ""
        # stderr не печатаем: журнал открытый, а compose может процитировать в нём .env.secrets.
        return proc.returncode, proc.stdout

    return run


def list_containers(run: RemoteRunner, compose_dir: str) -> list[str]:
    rc, out = run(f"cd {compose_dir} && docker compose ps --format json")
    if rc != 0:
        print(f"::warning::docker compose ps в {compose_dir} завершился с кодом {rc} — логи не проверены")
    names = []
    for line in out.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        # `compose ps --format json` — либо JSON-lines, либо один массив.
        for item in obj if isinstance(obj, list) else [obj]:
            if isinstance(item, dict) and item.get("Name"):
                names.append(item["Name"])
    return names


def inspect_start(run: RemoteRunner, container: str) -> tuple[str, int] | None:
    """(StartedAt, RestartCount) текущего запуска. None — inspect не сработал.

    Не молчим: без границы окна честный красный лучше тихого пропуска
    (issue #5135, ADR-0018).
    """
    rc, out = run(f"docker inspect -f '{{{{.State.StartedAt}}}} {{{{.RestartCount}}}}' {container}")
    parts = out.split()
    if rc != 0 or len(parts) != 2 or not parts[1].isdigit():
        detail = out.strip() or f"код {rc}"
        print(f"::warning title=Logs window unavailable::{container}: {detail}")
        return None
    return parts[0], int(parts[1])


def fetch_logs(run: RemoteRunner, container: str, *, since: str | None = None) -> tuple[str, str]:
    """(начало: первые 50 строк из tail 10000, хвост: последние 150).

    ``since`` — граница текущего запуска (StartedAt). Окно режет строки
    прежнего запуска того же контейнера (issue #5135). Без границы читаем
    полный лог — прежнее поведение.
    """
    window = f"--since {shlex.quote(since)} " if since else ""
    rc_start, start = run(f"docker logs {window}--tail 10000 {container} 2>&1 | head -50")
    rc_end, end = run(f"docker logs {window}--tail 150 {container} 2>&1")
    if rc_start not in (0, 141) or rc_end != 0:  # 141 = SIGPIPE от head
        print(f"::warning title=Logs unavailable::{container}: чтение логов вернуло коды {rc_start}/{rc_end}")
    return start.rstrip("\n"), end.rstrip("\n")


def recovered_lines(
    full_text: str, window_text: str, *, scope: str, container: str = "", since: str | None = None
) -> list[str]:
    """Critical-строки полного лога, которых нет в окне текущего запуска.

    Дедуп ищет первую подходящую строку, поэтому обходим по одной: так в
    сводку попадают все отработанные рестартом, а не только первая.
    ``container`` нужен окну старта роутера (issue #5124): без имени та же
    строка транзиента осталась бы critical. Транзиент текущего запуска (его
    старт не раньше ``since``) в RECOVERED не кладём — его уже видит warning.
    """
    seen = {line.strip() for line in window_text.splitlines()}
    since_at = _parse_started_at(since) if since else None
    found: list[str] = []
    for line in full_text.splitlines():
        stripped = line.strip()
        if not stripped or stripped in seen or stripped in found:
            continue
        if not dedup.extract_relevant_log_line(stripped, scope=scope, severity="critical", container=container):
            continue
        if _router_transient_of_this_start(stripped, full_text, container, since_at):
            continue
        found.append(stripped)
    return found


def _parse_started_at(started_at: str):
    """Метка ``docker inspect`` StartedAt. Наносекунды режем: fromisoformat их не ест.

    Не ``_iso_z_timestamp``: тот ищет метку в строке лога и берёт только то, что
    уже прошло TIMESTAMP_RE. Здесь метка голая, с долями до 9 знаков.
    """
    text = started_at.strip().replace("Z", "+00:00").replace("z", "+00:00")
    if "." in text:
        head, rest = text.split(".", 1)
        digits = []
        for ch in rest:
            if not ch.isdigit():
                break
            digits.append(ch)
        # До 6 знаков и дополнить нулями: fromisoformat в Python 3.10 берёт только 3 или 6 знаков.
        text = f"{head}.{''.join(digits[:6]).ljust(6, '0')}{rest[len(digits):]}"
    try:
        return datetime.fromisoformat(text)
    except ValueError:
        return None


def _router_transient_of_this_start(line: str, log_text: str, container: str, since_at) -> bool:
    """Транзиент роутера, чей старт не старше границы текущего запуска."""
    if since_at is None or not dedup._zenoh_router_startup_transient(line, log_text, container):
        return False
    start_at, _error_at = dedup._zenoh_router_start_and_error(line, log_text)
    return start_at is not None and start_at >= since_at


def _clip_report_line(line: str) -> str:
    """Обрезать гигантскую строку в тексте отчёта. Сырой лог не меняется."""
    if len(line) <= REPORT_LINE_LIMIT:
        return line
    mark = REPORT_LINE_MARK.format(n=len(line))
    return line[: REPORT_LINE_LIMIT - len(mark)] + mark


def _clip_report(lines: list[str]) -> list[str]:
    return [_clip_report_line(line) for line in lines]


def kept_by_deploy(started_at: str | None, deploy_started_at: str | None) -> bool:
    """Контейнер работает с прежней выкатки: эта его не пересоздавала (restart_scope=changed)."""
    if not started_at or not deploy_started_at:
        return False
    started = _parse_started_at(started_at)
    deploy = _parse_started_at(deploy_started_at)
    return started is not None and deploy is not None and started < deploy


def split_deploy_transients(logs: str) -> tuple[str, list[str]]:
    """Строки «Нода упала» — отдельно: у не пересозданного контейнера это переход (#6130)."""
    kept: list[str] = []
    transient: list[str] = []
    for line in logs.splitlines():
        (transient if NODE_DOWN_RE.search(line) else kept).append(line)
    return "\n".join(kept), transient


def tf_restart_times(starts: dict[str, str], deploy_started_at: str | None) -> list[float]:
    """Когда эта выкатка пересоздала держателей дерева TF; `starts` — контейнер → StartedAt."""
    sources = [starts[name] for name in TF_SOURCES if name in starts]
    fresh = [_parse_started_at(at) for at in sources if not kept_by_deploy(at, deploy_started_at)]
    return [at.timestamp() for at in fresh if at is not None]


def split_tf_restart(logs: str, restarted_at: list[float]) -> tuple[str, list[str]]:
    """Ошибки TF, пока дерево пересобиралось под работающим узлом, — отдельно. Позже окна TF пропал сам: это поломка."""
    kept: list[str] = []
    transient: list[str] = []
    for line in logs.splitlines():
        match = TF_PAST_RE.search(line)
        ages = [float(match.group(1)) - at for at in restarted_at] if match else []
        (transient if any(0.0 <= age <= TF_RESTART_WINDOW_SEC for age in ages) else kept).append(line)
    return "\n".join(kept), transient


def split_before_window(logs: str, window_seconds: float) -> tuple[str, list[str]]:
    """Строки сводки о событиях старше окна — отдельно: у не пересозданного контейнера это до выкатки (#6130)."""
    kept: list[str] = []
    before: list[str] = []
    for line in logs.splitlines():
        match = AGE_RE.search(line)
        (before if match and int(match.group(1)) > window_seconds else kept).append(line)
    return "\n".join(kept), before


def check_logs(
    run: RemoteRunner,
    *,
    scope: str,
    compose_dir: str,
    deploy_started_at: str | None = None,
    now: Callable[[], datetime] | None = None,
) -> dict:
    """Чистая часть: возвращает {critical, warning, report, findings}.

    ``findings`` — (контейнер, серьёзность, строка журнала); счётчики — их число по серьёзности.
    ``now`` — часы раннера (тесты подставляют свои); по ним же записан DEPLOY_STARTED_AT.
    """
    clock = now or (lambda: datetime.now(timezone.utc))
    report: list[str] = []
    findings: list[tuple[str, str, str]] = []

    # Сначала дампы всех контейнеров Pi, потом разбор: одному правилу нужен сосед.
    # Эхо health_monitor (контейнер perception) о слепоте proximity_guard — дубль
    # собственной строки ноды, а она лежит в дампе контейнера proximity-guard.
    dumps = []
    transients: dict[str, list[str]] = {}
    before_deploy: dict[str, list[str]] = {}
    for container in list_containers(run, compose_dir):
        start = inspect_start(run, container)
        since = start[0] if start else None
        kept = kept_by_deploy(since, deploy_started_at)
        if kept:
            # Окно с начала выкатки: до неё такие контейнеры раньше не проверялись вовсе (#6130).
            since = deploy_started_at
        logs_start, logs_end = fetch_logs(run, container, since=since)
        logs = f"{logs_start}\n{SEPARATOR}\n{logs_end}"
        if kept:
            # Строка напечатана до чтения журнала: возраст больше «сейчас − начало выкатки» — событие до выкатки.
            window_start = _parse_started_at(since)
            window = (clock() - window_start).total_seconds() + AGE_MARGIN_SEC if window_start else float("inf")
            logs, before_deploy[container] = split_before_window(logs, window)
            logs_start, _ = split_before_window(logs_start, window)
            logs, transients[container] = split_deploy_transients(logs)
            logs_start, _ = split_deploy_transients(logs_start)
        dumps.append((container, start, since, logs_start, logs))

    tf_restarts = tf_restart_times({name: start[0] for name, start, *_ in dumps if start}, deploy_started_at)
    for container, start, since, logs_start, logs in dumps:
        print(f"Checking logs for: {container}")
        if container in transients:
            logs, late_tf = split_tf_restart(logs, tf_restarts)
            logs_start, _ = split_tf_restart(logs_start, tf_restarts)
            transients[container] += late_tf
        siblings = "\n".join(other_logs for other, _start, _since, _head, other_logs in dumps if other != container)
        before = list(dict.fromkeys(line.strip() for line in before_deploy.get(container, []) if line.strip()))
        if before:
            print(f"  ⏮ {container}: не пересоздавался; в сводке health_monitor события до выкатки ({len(before)})")
            report.append(
                f"=== {container} BEFORE DEPLOY (не пересоздавался; событие старше окна выкатки, since {since}) ==="
            )
            report.extend(_clip_report(before[:BEFORE_DEPLOY_LINES_LIMIT]))
            if len(before) > BEFORE_DEPLOY_LINES_LIMIT:
                report.append(f"... ещё {len(before) - BEFORE_DEPLOY_LINES_LIMIT} строк")
            report.append("")
        transient = list(dict.fromkeys(line.strip() for line in transients.get(container, []) if line.strip()))
        if transient:
            print(f"  ↻ {container}: не пересоздавался; ошибки, пока выкатка пересоздавала соседей ({len(transient)})")
            report.append(
                f"=== {container} DEPLOY TRANSIENT (не пересоздавался; ноды пересоздала эта выкатка, since {since}) ==="
            )
            report.extend(transient[:DEPLOY_TRANSIENT_LINES_LIMIT])
            if len(transient) > DEPLOY_TRANSIENT_LINES_LIMIT:
                report.append(f"... ещё {len(transient) - DEPLOY_TRANSIENT_LINES_LIMIT} строк")
            report.append("")

        critical = dedup.extract_relevant_log_line(
            logs, scope=scope, severity="critical", container=container, sibling_logs=siblings
        )
        if critical:
            print(f"  ❌ CRITICAL errors found in {container}")
            report += [f"=== {container} CRITICAL ERRORS ===", critical, ""]
            findings.append((container, "critical", critical))

        warning = dedup.extract_relevant_log_line(
            logs, scope=scope, severity="warning", container=container, sibling_logs=siblings
        )
        if warning:
            print(f"  ⚠️  Warnings found in {container}")
            # Стартовый транзиент роутера не молчит: в сводке видно, что это окно
            # старта, а не глухая ошибка (issue #5124). Прочие warning без пометки.
            if dedup.is_zenoh_router_container(container) and dedup.ZENOH_ROUTER_PROPAGATION_RE.search(warning):
                report.append(f"=== {container} {dedup.ZENOH_ROUTER_STARTUP_SUMMARY} ===")
            report += [f"=== {container} WARNINGS ===", warning, ""]
            findings.append((container, "warning", warning))

        if critical:
            report.append(f"=== {container} INITIALIZATION CONTEXT ===")
            report.extend(logs_start.splitlines())
            report.append("")

        # Отработанный рестарт виден в сводке, но не красит деплой: счётчики
        # выше считаются только по окну текущего запуска (issue #5135).
        if start and start[1] > 0:
            full_start, full_end = fetch_logs(run, container)
            before = recovered_lines(f"{full_start}\n{full_end}", logs, scope=scope, container=container, since=since)
            shown, rest = before[:RECOVERED_LINES_LIMIT], before[RECOVERED_LINES_LIMIT:]
            if shown:
                report.append(
                    f"=== {container} RECOVERED BEFORE START (RestartCount={start[1]}, StartedAt={start[0]}) ==="
                )
                report.extend(shown)
                if rest:
                    report.append(f"... ещё {len(rest)} строк старше StartedAt")
                report.append("")

    severities = [severity for _container, severity, _line in findings]
    return {
        "critical": severities.count("critical"),
        "warning": severities.count("warning"),
        "report": _clip_report(report),
        "findings": findings,
    }


def unread_result(reason: str) -> dict:
    """Итог замолчавшей платы: прочитанное до обрыва — не весь журнал, «ошибок нет» сказать нельзя."""
    return {
        "critical": 1,
        "warning": 0,
        "report": ["=== ssh ===", reason, ""],
        "findings": [("ssh", "critical", reason)],
    }


def main() -> int:
    env = os.environ
    scope = env["SCOPE"]
    run = make_ssh_runner(
        env["PI_HOST"],
        env["PI_USER"],
        env["PI_SSH_OPTS"],
        silent_wait_s=float(env.get("BOARD_SILENT_WAIT_S") or BOARD_SILENT_WAIT_SEC),
        silent_poll_s=float(env.get("BOARD_SILENT_POLL_S") or BOARD_SILENT_POLL_SEC),
    )
    try:
        result = check_logs(
            run,
            scope=scope,
            compose_dir=env["PI_COMPOSE_DIR"],
            deploy_started_at=env.get("DEPLOY_STARTED_AT") or None,
        )
    except BoardSilent as silent:
        result = unread_result(str(silent))

    logs_file = Path(env.get("LOGS_FILE") or f"{scope}_logs.txt")
    text = "\n".join(result["report"])
    logs_file.write_text(text + "\n" if text else "", encoding="utf-8")

    if env.get("GITHUB_OUTPUT"):
        with open(env["GITHUB_OUTPUT"], "a", encoding="utf-8") as fh:
            fh.write(f"critical_count={result['critical']}\nwarning_count={result['warning']}\n")

    if result["findings"]:
        print(text)
    else:
        print("✅ No critical errors or warnings found")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

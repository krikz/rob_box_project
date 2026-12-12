"""Lifecycle трёх узлов nav2 для healthcheck контейнера (#5150, #5242).

Три режима одного файла:

* ``--watch`` — сторож. Один узел ``rclpy`` на всю жизнь контейнера раз в
  ``WATCH_PERIOD_S`` спрашивает три сервиса ``/<node>/get_state`` под общим
  дедлайном короче bond-ориентира 4 с и пишет итог в файл состояния.
* ``--check`` — healthcheck. Читает файл и отдаёт его итог кодом выхода. ROS не
  импортирует и узлов не создаёт: запись старше ``STATE_STALE_AFTER_S`` или
  отсутствующая — красный, а не «последнее известное».
* ``--supervise`` — обвязка. Держит процесс сторожа живым: упал — поднимает
  снова через ``WATCH_RESPAWN_PAUSE_S``. Сама ROS не импортирует.

Без флага — разовая проба (``probe_states``) для ручной диагностики. Она
создаёт узел на каждый запуск, поэтому в healthcheck и в циклах ей не место:
каждый такой узел оставляет в роутерах zenoh 70–130 КиБ (замеры — в
``healthcheck_budget``).

Решение о коде выхода — чистые функции. ``rclpy`` импортируется только там,
где нужен: юнит гоняет вердикт и чтение файла без ROS.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from typing import Callable, Mapping, Optional, Sequence

from healthcheck_budget import (
    PROBE_DEADLINE_S,
    STATE_PATH,
    STATE_STALE_AFTER_S,
    WATCH_PERIOD_S,
    WATCH_RESPAWN_PAUSE_S,
    WATCH_SILENT_RESET_MAX_S,
    WATCH_SILENT_RESET_S,
)

NODES = ("controller_server", "planner_server", "bt_navigator")

ACTIVE = "active"

#: Имя узла сторожа в графе ROS: один на контейнер nav2.
WATCH_NODE = "nav2_health_watch"
#: Переменная окружения с путём файла состояния: её задаёт только тест.
STATE_PATH_ENV = "NAV2_HEALTH_STATE"
#: Сколько опросов сделать и выйти: только тест. На роботе не задана — цикл вечный.
WATCH_CYCLES_ENV = "NAV2_HEALTH_WATCH_CYCLES"


def _service_name(node: str) -> str:
    name = node if node.startswith("/") else f"/{node}"
    return f"{name}/get_state"


def verdict(states: Mapping[str, Optional[str]], nodes: Sequence[str] = NODES) -> tuple[int, str]:
    """0, если каждый узел ответил ``active``. Иначе 1 и причина по сбоям.

    ``None`` и пустая строка — нет ответа за дедлайн (недоступен или завис).
    Любое другое состояние — не active. Причина пишется в одну строку на узел,
    чтобы docker Health.Log показывал, кто именно красный.
    """
    lines = []
    for node in nodes:
        state = states.get(node)
        if state == ACTIVE:
            continue
        if not state:
            lines.append(f"nav2 healthcheck: /{node.lstrip('/')} no answer within {PROBE_DEADLINE_S:g}s")
        else:
            lines.append(f"nav2 healthcheck: /{node.lstrip('/')} is '{state}', want active")
    if lines:
        return 1, "\n".join(lines)
    return 0, ""


def collect_states(
    nodes: Sequence[str],
    deadline_s: float,
    now: Callable[[], float],
    spin_once: Callable[[float], None],
    service_ready: Callable[[str], bool],
    call_state: Callable[[str, float], Optional[str]],
) -> dict[str, Optional[str]]:
    """Собрать состояния до общего дедлайна. Не ответивший узел — ``None``.

    Сначала ждём, пока сервисы станут видны (одна сессия, общий spin), затем
    спрашиваем готовые. Остаток дедлайна делится между ещё не спрошенными:
    зависший первый вызов не съедает бюджет остальных и не выходит за дедлайн.
    """
    end = now() + deadline_s
    states: dict[str, Optional[str]] = {node: None for node in nodes}
    pending = list(nodes)
    while pending and now() < end:
        spin_once(min(0.05, end - now()))
        ready = [node for node in pending if service_ready(node)]
        if not ready:
            continue
        for node in ready:
            pending.remove(node)
            left = end - now()
            if left <= 0:
                break
            share = left / max(1, len(pending) + 1)
            states[node] = call_state(node, min(share, left))
    return states


# --- файл состояния: сторож пишет, healthcheck читает ------------------------


def state_path() -> str:
    return os.environ.get(STATE_PATH_ENV) or STATE_PATH


def write_state(path: str, code: int, reason: str, now: float) -> None:
    """Итог одного опроса — в файл, целиком или никак (``os.replace`` атомарен)."""
    record = {"monotonic": now, "code": int(code), "reason": reason}
    tmp = f"{path}.tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(record, handle, ensure_ascii=False)
    os.replace(tmp, path)


def read_state(path: str) -> Optional[dict]:
    """Запись сторожа или ``None``: файла нет, он пуст или записан не сторожем."""
    try:
        with open(path, encoding="utf-8") as handle:
            record = json.load(handle)
    except (OSError, ValueError):
        return None
    if not isinstance(record, dict):
        return None
    if not isinstance(record.get("monotonic"), (int, float)) or isinstance(record.get("monotonic"), bool):
        return None
    if not isinstance(record.get("code"), int) or isinstance(record.get("code"), bool):
        return None
    return record


def check_state(
    record: Optional[dict],
    now: float,
    stale_after_s: float = STATE_STALE_AFTER_S,
    path: str = STATE_PATH,
) -> tuple[int, str]:
    """Код выхода healthcheck по записи сторожа.

    Нет записи или она устарела — 1: сторож не работает, а отдать зелёный по
    старой записи значило бы соврать. Часы — ``time.monotonic`` обоих процессов:
    это одни часы ядра, перевод системного времени запись не старит и не молодит.
    Запись «из будущего» бывает только от чужого файла — тоже красный.
    """
    if record is None:
        return 1, (
            f"nav2 healthcheck: no lifecycle watch state at {path} — "
            "the watcher is not running (restart the nav2 container)"
        )
    age = now - float(record["monotonic"])
    if age > stale_after_s or age < -1.0:
        return 1, (
            f"nav2 healthcheck: lifecycle watch state is {age:.0f}s old, limit {stale_after_s:g}s — "
            "the watcher is stuck or dead"
        )
    code = 0 if record["code"] == 0 else 1
    reason = str(record.get("reason") or "")
    if code and not reason:
        reason = "nav2 healthcheck: watcher reported failure without a reason"
    return code, reason


# --- сторож -------------------------------------------------------------------


def silent(states: Mapping[str, Optional[str]]) -> bool:
    """Не ответил никто. Так выглядит и лежащий nav2, и оборванная сессия сторожа."""
    return all(not state for state in states.values())


def next_reset_pause(pause_s: float) -> float:
    """Пауза до следующей новой сессии: удвоение до потолка."""
    return min(pause_s * 2.0, WATCH_SILENT_RESET_MAX_S)


class _Session:
    """Одна сессия rclpy сторожа: узел и три клиента ``get_state``."""

    def __init__(self, nodes: Sequence[str]) -> None:
        import rclpy
        from lifecycle_msgs.srv import GetState

        self._rclpy = rclpy
        self._request = GetState.Request
        rclpy.init()
        try:
            self.node = rclpy.create_node(WATCH_NODE)
            self.clients = {name: self.node.create_client(GetState, _service_name(name)) for name in nodes}
        except Exception:
            # Контекст уже открыт: без shutdown следующая попытка упала бы на повторном init.
            rclpy.shutdown()
            raise

    def spin_once(self, timeout_s: float) -> None:
        self._rclpy.spin_once(self.node, timeout_sec=max(0.0, timeout_s))

    def service_ready(self, name: str) -> bool:
        return self.clients[name].service_is_ready()

    def call_state(self, name: str, timeout_s: float) -> Optional[str]:
        client = self.clients[name]
        future = client.call_async(self._request())
        self._rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_s)
        if not future.done():
            # Сервер завис: без этого каждый опрос оставлял бы в клиенте ещё один ждущий запрос.
            forget = getattr(client, "remove_pending_request", None)
            if forget is not None:
                forget(future)
            return None
        result = future.result()
        if result is None:
            return None
        return result.current_state.label

    def close(self) -> None:
        try:
            self.node.destroy_node()
        finally:
            self._rclpy.shutdown()


def watch(
    path: str,
    nodes: Sequence[str] = NODES,
    period_s: float = WATCH_PERIOD_S,
    deadline_s: float = PROBE_DEADLINE_S,
    silent_reset_s: float = WATCH_SILENT_RESET_S,
    now: Callable[[], float] = time.monotonic,
    open_session: Callable[[Sequence[str]], "_Session"] = _Session,
    cycles: Optional[int] = None,
    log: Callable[[str], None] = lambda line: print(line, file=sys.stderr, flush=True),
) -> int:
    """Опрашивать узлы раз в ``period_s`` и писать итог в ``path``.

    ``cycles`` ограничивает число опросов только в тесте; на роботе цикл вечный.
    Все узлы молчат дольше ``silent_reset_s`` — сессия открывается заново
    (следующая пауза вдвое длиннее, до потолка); ответил хоть один — пауза
    возвращается к исходной.
    """
    session: Optional[_Session] = open_session(nodes)
    reset_pause_s = silent_reset_s
    silent_since: Optional[float] = None
    done = 0
    try:
        while cycles is None or done < cycles:
            started = now()
            states = collect_states(
                nodes, deadline_s, now, session.spin_once, session.service_ready, session.call_state
            )
            code, reason = verdict(states, nodes)
            write_state(path, code, reason, now())
            done += 1
            if silent(states):
                silent_since = started if silent_since is None else silent_since
                if now() - silent_since >= reset_pause_s:
                    log(
                        f"nav2 lifecycle watch: no node answered for {now() - silent_since:.0f}s — "
                        "opening a new zenoh session"
                    )
                    closing, session = session, None
                    closing.close()
                    session = open_session(nodes)
                    silent_since = None
                    reset_pause_s = next_reset_pause(reset_pause_s)
            else:
                silent_since = None
                reset_pause_s = silent_reset_s
            while (cycles is None or done < cycles) and now() - started < period_s:
                session.spin_once(min(0.2, period_s - (now() - started)))
    finally:
        if session is not None:
            session.close()
    return 0


def supervise(
    command: Sequence[str],
    pause_s: float = WATCH_RESPAWN_PAUSE_S,
    run: Callable[[Sequence[str]], int] = lambda command: subprocess.call(list(command)),
    sleep: Callable[[float], None] = time.sleep,
    rounds: Optional[int] = None,
    log: Callable[[str], None] = lambda line: print(line, file=sys.stderr, flush=True),
) -> int:
    """Держать сторожа живым. Сторож сам не завершается: любой выход — сбой.

    ``rounds`` ограничивает число запусков только в тесте.
    """
    started = 0
    code = 0
    while rounds is None or started < rounds:
        code = run(command)
        started += 1
        log(f"nav2 lifecycle watch: watcher exited rc={code}, restart in {pause_s:g}s")
        sleep(pause_s)
    return code


# --- разовая проба: только руками ---------------------------------------------


def probe_states(nodes: Sequence[str] = NODES, deadline_s: float = PROBE_DEADLINE_S) -> dict[str, Optional[str]]:
    """Спросить ``get_state`` всех узлов одним процессом rclpy. Создаёт узел: не для циклов."""
    session = _Session(nodes)
    try:
        return collect_states(
            nodes, deadline_s, time.monotonic, session.spin_once, session.service_ready, session.call_state
        )
    finally:
        session.close()


def _main_check() -> int:
    path = state_path()
    code, reason = check_state(read_state(path), time.monotonic(), path=path)
    if reason:
        print(reason, file=sys.stderr)
    return code


def _main_watch() -> int:
    raw_cycles = os.environ.get(WATCH_CYCLES_ENV)
    try:
        return watch(state_path(), cycles=int(raw_cycles) if raw_cycles else None)
    except Exception as exc:  # noqa: BLE001 — причина в лог контейнера, перезапуск — дело обвязки
        print(f"nav2 lifecycle watch: failed: {exc!r}", file=sys.stderr, flush=True)
        return 1


def _main_once(nodes: Sequence[str]) -> int:
    try:
        states = probe_states(nodes)
    except Exception as exc:  # noqa: BLE001 — проба обязана вернуть причину, не трейс
        print(f"nav2 healthcheck: probe failed: {exc}", file=sys.stderr)
        return 1
    code, reason = verdict(states, nodes)
    if reason:
        print(reason, file=sys.stderr)
    return code


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if args[:1] == ["--check"]:
        return _main_check()
    if args[:1] == ["--watch"]:
        return _main_watch()
    if args[:1] == ["--supervise"]:
        return supervise([sys.executable, os.path.abspath(__file__), "--watch"])
    return _main_once(tuple(args) if args else NODES)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

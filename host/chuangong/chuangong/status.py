"""Наблюдатель для workflow «F: Update Robot» (action: status): собрать состояния агентов трёх Pi через zenoh REST.

Только чтение: ни ssh, ни команд роботу. Сначала `get` (вернёт данные, только если в роутере есть узкое
хранилище), затем подписка SSE до `wait_s` — агенты публикуют состояние каждые 5 минут.
Итог строит код: таблица и вердикт; «всё хорошо» — только если отчитались все три узла без ошибок.

С `--registry` пульт сам читает указатель канала в реестре — тем же кодом, что и плата (подпись, схема), —
и сверяет с отчётами узлов. Так одна команда проверяет весь путь доставки: сборка → реестр → три платы →
пульт. Она же — приёмка «выхода из сети робота» (#4375): запустить с машины, которая в сети робота не стоит.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from . import state as st
from .zenoh_rest import ZenohError


def _node_of(key: str) -> str:
    return key.rstrip("/").rsplit("/", 1)[-1]


def collect(zenoh: Any, robot_id: str, wait_s: float, nodes: tuple[str, ...] = st.NODES) -> tuple[dict, list[str]]:
    """({узел: запись}, заметки о том, как собирали)."""
    selector = st.state_selector(robot_id)
    found: dict[str, dict[str, Any]] = {}
    notes: list[str] = []
    try:
        for key, val in zenoh.get(selector):
            if _node_of(key) in nodes and isinstance(val, dict):
                found[_node_of(key)] = val
        notes.append(f"GET {selector}: узлов {len(found)}")
    except ZenohError as exc:
        notes.append(f"GET {selector}: ошибка {exc}")
    if len(found) < len(nodes) and wait_s > 0:
        try:
            for key, val in zenoh.subscribe(selector, wait_s):
                if _node_of(key) in nodes and isinstance(val, dict):
                    found[_node_of(key)] = val
                if len(found) == len(nodes):
                    break
            notes.append(f"подписка {selector} до {int(wait_s)} с: узлов {len(found)}")
        except ZenohError as exc:
            notes.append(f"подписка {selector}: ошибка {exc}")
    return found, notes


def registry_pointer(registry: Any, channel: str, pubkey: Path) -> tuple[str | None, str | None]:
    """Что лежит в реестре под указателем канала: (имя релиза, None) или (None, причина)."""
    from .agent import FetchError, fetch_signed

    try:
        release = fetch_signed(registry, channel, pubkey)
    except FetchError as exc:
        return None, f"{exc.reason}: {exc.detail}"
    if release is None:
        return None, f"нет указателя канала {channel}"
    return release["release"], None


def verdict(
    found: dict[str, dict],
    release: str | None,
    nodes: tuple[str, ...] = st.NODES,
    pointer: str | None = None,
    pointer_error: str | None = None,
    expected_agent: str | None = None,
) -> tuple[bool, list[str]]:
    """(всё ли хорошо, проблемы). `pointer` / `pointer_error` — итог `registry_pointer`, если реестр сверяли.

    `expected_agent` — версия агента в коде пульта. Агент на плату ставит только install.sh (деплой его не
    обновляет): 09.12 на платах стоял 0.1.0 от 11.11 без единой команды фазы C, а пульт об этом молчал (#4375).
    """
    problems = [f"{n}: нет отчёта агента" for n in nodes if n not in found]
    if pointer_error:
        problems.append(f"реестр: {pointer_error}")
    for node, rec in sorted(found.items()):
        if rec.get("state") in {s.value for s in st.ERROR_STATES}:
            problems.append(f"{node}: {rec.get('state')} — {rec.get('reason')}")
        if expected_agent and rec.get("agent_version") != expected_agent:
            problems.append(
                f"{node}: агент {rec.get('agent_version')}, в репо {expected_agent} — "
                "переустановить (host/chuangong/install.sh)"
            )
        if release and release not in (rec.get("available"), rec.get("staged")):
            problems.append(f"{node}: релиз {release} не виден (available={rec.get('available')})")
        if pointer and pointer not in (rec.get("available"), rec.get("staged")):
            # Узел тикает раз в 5 минут: сразу после публикации релиза это отставание, а не поломка.
            problems.append(f"{node}: в реестре {pointer}, узел видит {rec.get('available')}")
    releases = {rec.get("available") for rec in found.values()}
    if len(releases) > 1:
        problems.append(f"узлы видят разные релизы: {sorted(map(str, releases))}")
    return not problems, problems


_COLUMNS = ("state", "available", "staged", "current", "mode", "hil_locked", "dirty", "ts", "reason", "agent_version")


def render(
    robot_id: str,
    found: dict[str, dict],
    ok: bool,
    problems: list[str],
    notes: list[str],
    registry_line: str = "",
) -> str:
    lines = [f"## chuangong: {robot_id}", ""]
    lines.append("| node | " + " | ".join(_COLUMNS) + " |")
    lines.append("|" + "---|" * (len(_COLUMNS) + 1))
    for node in st.NODES:
        rec = found.get(node)
        cells = [str(rec.get(c)) if rec else "—" for c in _COLUMNS]
        lines.append(f"| {node} | " + " | ".join(c.replace("|", "/") for c in cells) + " |")
    if registry_line:
        lines += ["", f"**Реестр:** {registry_line}"]
    lines += ["", "**Итог:** " + ("все узлы отчитались, ошибок нет" if ok else "есть проблемы"), ""]
    lines += [f"- {p}" for p in problems]
    lines += ["", "<details><summary>как собирали</summary>", ""] + [f"- {n}" for n in notes] + ["", "</details>"]
    return "\n".join(lines) + "\n"

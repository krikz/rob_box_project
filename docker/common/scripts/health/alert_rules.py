"""Правила сторожа контейнеров (#5261): когда сообщать владельцу, а когда молчать.

Чистый модуль: ни сети, ни часов, ни файлов. Вход — снимки агентов (``container_agent.py``) и время,
выход — что пора сказать. Состояние — словарь из JSON-типов: сторож кладёт его на диск как есть, и
перезапуск сторожа посреди случая второго сообщения не даёт.

Порядок работы на каждом такте сторожа:

1. :func:`observe` — обновить таймеры по свежим снимкам;
2. :func:`due` — что пора сообщить с учётом порогов и пауз между сообщениями;
3. :func:`render` — тексты;
4. :func:`acknowledge` — отметить сказанное. Только после удачной отправки: сообщение, которое не ушло,
   остаётся «пора сказать» и уйдёт на следующем такте.

Что считается красным:

* ``unhealthy`` по healthcheck docker;
* контейнер, который уже работал, а теперь не ``running`` (``exited``, ``restarting``, ``dead``) или пропал.
  Одноразовый контейнер (политика перезапуска ``no``), завершившийся с кодом 0, — не красный: он отработал.
  Убрали такой контейнер — он забыт молча: пропажа отработавшего не происшествие.

``starting`` — ни красный, ни зелёный: он не обнуляет ни тот, ни другой счётчик.
"""

from __future__ import annotations

from typing import Any, Dict, List, Mapping, Optional, Tuple

#: Сколько контейнер должен быть красным, чтобы о нём сказать (решение Шифу 07.12: пять минут).
ALERT_AFTER_S = 300.0
#: Сколько он должен быть зелёным, чтобы красная полоса считалась законченной. Короче — та же полоса:
#: «красный четыре минуты, зелёный десять секунд, снова красный» — это один красный случай.
RECOVER_AFTER_S = 120.0
#: Красные сообщения — не чаще раза в это время: что покраснело за паузу, уйдёт одним сообщением.
RED_MESSAGE_EVERY_S = 300.0
#: То же для сообщений о возврате.
GREEN_MESSAGE_EVERY_S = 120.0
#: Мигание: столько красных случаев одного контейнера за окно — последнее сообщение о нём и тишина.
FLAP_INCIDENTS = 3
FLAP_WINDOW_S = 3600.0
#: Сколько мигающий контейнер должен простоять зелёным, чтобы о нём снова говорили.
FLAP_QUIET_S = 1800.0
#: Перезапуск по кругу: столько стартов за окно.
RESTART_LOOP_COUNT = 3
RESTART_WINDOW_S = 600.0
#: Пропавший контейнер, о котором уже сказано, забывается через сутки (переименован, убран из compose).
FORGET_AFTER_S = 86400.0
#: Сколько строк в одном сообщении; остальное — «и ещё N».
MAX_LINES = 12

HOST_TITLES = {"main": "Main", "vision": "Vision", "sound": "Sound"}

GREEN, RED, PENDING = "green", "red", "pending"


def new_state() -> Dict[str, Any]:
    return {"version": 1, "hosts": {}, "containers": {}, "last_red_message": None, "last_green_message": None}


def key_of(host: str, name: str) -> str:
    return f"{host}/{name}"


def _title(key: str) -> str:
    host, _, name = key.partition("/")
    return f"{HOST_TITLES.get(host, host)} / {name}"


def _host_title(host: str) -> str:
    return f"{HOST_TITLES.get(host, host)} Pi"


def finished(container: Mapping[str, Any]) -> bool:
    """Одноразовый контейнер отработал: политика перезапуска ``no``, вышел сам с кодом 0."""
    return (
        str(container.get("restart_policy") or "") == "no"
        and str(container.get("state") or "") == "exited"
        and int(container.get("exit_code") or 0) == 0
    )


def classify(container: Mapping[str, Any], was_running: bool) -> Tuple[str, str]:
    """Цвет контейнера по снимку агента и причина красного."""
    state = str(container.get("state") or "")
    health = str(container.get("health") or "")
    if state != "running":
        if not was_running:
            return PENDING, ""  # ещё ни разу не работал: создан, но не запущен
        if finished(container):
            return GREEN, ""
        exit_code = int(container.get("exit_code") or 0)
        return RED, f"не работает: {state or 'нет состояния'}, код выхода {exit_code}"
    if health == "unhealthy":
        reason = " ".join(str(container.get("reason") or "").split())
        return RED, f"unhealthy: {reason}" if reason else "unhealthy"
    if health == "starting":
        return PENDING, ""
    return GREEN, ""


def _new_container(now: float) -> Dict[str, Any]:
    return {
        "first_seen": now,
        "last_seen": now,
        "present": True,
        "was_running": False,
        "finished": False,
        "red_since": None,
        "green_since": None,
        "reason": "",
        "alerted": False,
        "alerted_red_since": None,
        "incidents": [],
        "muted": False,
        "started_at": "",
        "restart_count": 0,
        "starts": [],
        "loop_alerted": False,
    }


def _apply_color(record: Dict[str, Any], color: str, reason: str, now: float) -> None:
    if color == RED:
        record["red_since"] = record["red_since"] if record["red_since"] is not None else now
        record["green_since"] = None
        record["reason"] = reason
    elif color == GREEN:
        record["green_since"] = record["green_since"] if record["green_since"] is not None else now
        # Красная полоса без сообщения кончается, только когда зелёный продержался: короткий зелёный её не рвёт.
        if not record["alerted"] and not record["muted"] and now - record["green_since"] >= RECOVER_AFTER_S:
            record["red_since"] = None
            record["reason"] = ""
    else:
        # starting: зелёным его считать рано, а красную полосу он не обрывает.
        record["green_since"] = None


def _note_start(record: Dict[str, Any], container: Mapping[str, Any], now: float) -> None:
    started_at = str(container.get("started_at") or "")
    restart_count = int(container.get("restart_count") or 0)
    known = bool(record["started_at"])
    if known and (started_at != record["started_at"] or restart_count > record["restart_count"]):
        record["starts"].append(now)
    record["started_at"], record["restart_count"] = started_at, restart_count
    record["starts"] = [moment for moment in record["starts"] if now - moment < RESTART_WINDOW_S]


def _silence_host(state: Dict[str, Any], host: str) -> None:
    """HIL: контейнеры гасят намеренно. Таймеры узла сбрасываются, начатые случаи забываются молча."""
    for key, record in state["containers"].items():
        if key.startswith(f"{host}/"):
            record.update(
                red_since=None,
                green_since=None,
                alerted=False,
                alerted_red_since=None,
                starts=[],
                loop_alerted=False,
                reason="",
            )


def observe(state: Dict[str, Any], snapshots: Mapping[str, Optional[Mapping[str, Any]]], now: float) -> None:
    """Обновить таймеры. ``snapshots[host] is None`` — агент узла не ответил.

    Замок HIL стоит на одном узле (Main), а контейнеры HIL гасит на всех: замок на любом узле — молчит весь робот.
    """
    robot_hil = any(snapshot is not None and snapshot.get("hil_locked") for snapshot in snapshots.values())
    for host, snapshot in snapshots.items():
        info = state["hosts"].setdefault(host, {"down_since": None, "down_alerted": False, "hil": False})
        if snapshot is None:
            info["down_since"] = info["down_since"] if info["down_since"] is not None else now
            continue  # контейнеры узла не трогаем: о них нечего знать, пока узел молчит
        info["down_since"] = None
        info["hil"] = robot_hil
        if info["hil"]:
            _silence_host(state, host)
            continue
        seen = set()
        for container in snapshot.get("containers") or ():
            name = str(container.get("name") or "")
            if not name:
                continue
            key = key_of(host, name)
            seen.add(key)
            record = state["containers"].setdefault(key, _new_container(now))
            record["last_seen"], record["present"] = now, True
            if container.get("state") == "running":
                record["was_running"] = True
            record["finished"] = finished(container)
            _note_start(record, container, now)
            color, reason = classify(container, record["was_running"])
            _apply_color(record, color, reason, now)
        for key in [key for key in state["containers"] if key.startswith(f"{host}/") and key not in seen]:
            record = state["containers"][key]
            record["present"] = False
            # Отработавший одноразовый контейнер убрали (docker rm, compose down): это не пропажа.
            if now - record["last_seen"] >= FORGET_AFTER_S or not record["was_running"] or record.get("finished"):
                del state["containers"][key]
                continue
            _apply_color(record, RED, "контейнер пропал", now)
            record["starts"] = [moment for moment in record["starts"] if now - moment < RESTART_WINDOW_S]


def _watched(state: Mapping[str, Any], key: str) -> bool:
    """Узел контейнера отвечает и не в HIL: только тогда о контейнере можно судить."""
    info = state["hosts"].get(key.partition("/")[0]) or {}
    return info.get("down_since") is None and not info.get("hil")


def _recent_incidents(record: Mapping[str, Any], now: float) -> int:
    return sum(1 for moment in record["incidents"] if now - moment < FLAP_WINDOW_S)


def due(state: Mapping[str, Any], now: float) -> Dict[str, List[str]]:
    """Что пора сообщить. Ключи — виды сообщений, значения — узлы или ключи ``узел/контейнер``."""
    batch: Dict[str, List[str]] = {
        "host_down": [],
        "red": [],
        "flapping": [],
        "loop": [],
        "host_up": [],
        "green": [],
        "stable": [],
        "loop_end": [],
    }
    last_red, last_green = state.get("last_red_message"), state.get("last_green_message")
    bad_allowed = last_red is None or now - last_red >= RED_MESSAGE_EVERY_S
    good_allowed = last_green is None or now - last_green >= GREEN_MESSAGE_EVERY_S

    for host, info in sorted(state["hosts"].items()):
        down_since = info.get("down_since")
        if (
            bad_allowed
            and down_since is not None
            and not info.get("down_alerted")
            and now - down_since >= ALERT_AFTER_S
        ):
            batch["host_down"].append(host)
        if good_allowed and down_since is None and info.get("down_alerted"):
            batch["host_up"].append(host)

    for key, record in sorted(state["containers"].items()):
        if not _watched(state, key):
            continue
        red_since, green_since = record["red_since"], record["green_since"]
        if record["muted"]:
            if good_allowed and green_since is not None and now - green_since >= FLAP_QUIET_S:
                batch["stable"].append(key)
        elif record["alerted"]:
            if good_allowed and green_since is not None and now - green_since >= RECOVER_AFTER_S:
                batch["green"].append(key)
        elif bad_allowed and red_since is not None and green_since is None and now - red_since >= ALERT_AFTER_S:
            flapping = _recent_incidents(record, now) >= FLAP_INCIDENTS - 1
            batch["flapping" if flapping else "red"].append(key)
        if bad_allowed and not record["loop_alerted"] and len(record["starts"]) >= RESTART_LOOP_COUNT:
            batch["loop"].append(key)
        if good_allowed and record["loop_alerted"] and not record["starts"]:
            batch["loop_end"].append(key)
    return batch


def _minutes(seconds: float) -> str:
    minutes = max(1, int(round(seconds / 60.0)))
    if minutes < 90:
        return f"{minutes} мин"
    return f"{minutes // 60} ч {minutes % 60} мин"


def _capped(lines: List[str]) -> List[str]:
    if len(lines) <= MAX_LINES:
        return lines
    return lines[:MAX_LINES] + [f"и ещё {len(lines) - MAX_LINES}"]


def render(state: Mapping[str, Any], batch: Mapping[str, List[str]], now: float) -> List[str]:
    """Тексты сообщений: плохие новости одним сообщением, хорошие — другим."""
    bad: List[str] = []
    for host in batch["host_down"]:
        since = state["hosts"][host]["down_since"]
        bad.append(f"{_host_title(host)} не отвечает {_minutes(now - since)}: агент здоровья недоступен")
    for key in batch["red"]:
        record = state["containers"][key]
        bad.append(
            f"{_title(key)} — красный {_minutes(now - record['red_since'])}: {record['reason'] or 'причина неизвестна'}"
        )
    for key in batch["flapping"]:
        record = state["containers"][key]
        bad.append(
            f"{_title(key)} — мигает, красный {FLAP_INCIDENTS}-й раз за час: {record['reason'] or 'причина неизвестна'}. "
            f"Молчу про него, пока не простоит зелёным {_minutes(FLAP_QUIET_S)}"
        )
    for key in batch["loop"]:
        record = state["containers"][key]
        bad.append(
            f"{_title(key)} — перезапускается по кругу: стартов {len(record['starts'])} за {_minutes(RESTART_WINDOW_S)}"
        )
    good: List[str] = []
    for host in batch["host_up"]:
        good.append(f"{_host_title(host)} снова отвечает")
    for key in batch["green"]:
        record = state["containers"][key]
        since = record["alerted_red_since"] if record["alerted_red_since"] is not None else record["red_since"]
        ended = record["green_since"] if record["green_since"] is not None else now
        was = f" — был красным {_minutes(ended - since)}" if since is not None else ""
        good.append(f"{_title(key)}{was}")
    for key in batch["stable"]:
        good.append(f"{_title(key)} — зелёный {_minutes(FLAP_QUIET_S)} подряд, снова слежу как обычно")
    for key in batch["loop_end"]:
        good.append(f"{_title(key)} — перестал перезапускаться")

    messages = []
    if bad:
        messages.append("\n".join(["🔴 Сторож: на роботе красное"] + _capped(bad)))
    if good:
        messages.append("\n".join(["🟢 Сторож: вернулось"] + _capped(good)))
    return messages


def acknowledge(state: Dict[str, Any], batch: Mapping[str, List[str]], now: float) -> None:
    """Отметить сказанное. Зовётся только после удачной отправки."""
    for host in batch["host_down"]:
        state["hosts"][host]["down_alerted"] = True
    for host in batch["host_up"]:
        state["hosts"][host]["down_alerted"] = False
    for kind in ("red", "flapping"):
        for key in batch[kind]:
            record = state["containers"][key]
            record["alerted"], record["alerted_red_since"] = True, record["red_since"]
            record["incidents"] = [moment for moment in record["incidents"] if now - moment < FLAP_WINDOW_S] + [now]
            record["muted"] = kind == "flapping"
    for kind in ("green", "stable"):
        for key in batch[kind]:
            record = state["containers"][key]
            record.update(alerted=False, alerted_red_since=None, red_since=None, reason="")
            if kind == "stable":
                record.update(muted=False, incidents=[])
    for key in batch["loop"]:
        state["containers"][key]["loop_alerted"] = True
    for key in batch["loop_end"]:
        state["containers"][key]["loop_alerted"] = False
    if any(batch[kind] for kind in BAD_KINDS):
        state["last_red_message"] = now
    if any(batch[kind] for kind in GOOD_KINDS):
        state["last_green_message"] = now


BAD_KINDS = ("host_down", "red", "flapping", "loop")
GOOD_KINDS = ("host_up", "green", "stable", "loop_end")


def only(batch: Mapping[str, List[str]], kinds: Tuple[str, ...]) -> Dict[str, List[str]]:
    """Та же пачка, но только с видами ``kinds``: плохие и хорошие новости уходят и отмечаются порознь."""
    return {kind: (list(keys) if kind in kinds else []) for kind, keys in batch.items()}


def has_news(batch: Mapping[str, List[str]]) -> bool:
    return any(batch.values())

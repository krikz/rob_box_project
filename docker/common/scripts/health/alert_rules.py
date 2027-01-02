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

Плата (#5409, блок ``board`` снимка агента):

* горячо — SoC от :data:`HOT_C` дольше :data:`ALERT_AFTER_S`; остыла — ниже :data:`COOL_C`
  :data:`RECOVER_AFTER_S`. Между порогами жар не начинается и не кончается: плата на пороге не мигает
  сообщениями. Троттлинг Pi 5 по жару — с 85 °C, выше порога: отдельного правила ему не нужно;
* просадка питания (``under_voltage`` — ``in0_lcrit_alarm`` драйвера ``raspberrypi_hwmon``) — одно сообщение
  на загрузку платы (``boot_id``), без «вернулось»: просадка мигает, и второе сообщение о ней ничего не добавит.

Плату слышно и при замке HIL: стенд гасит контейнеры намеренно, а греет плату по-настоящему. Агент без
блока ``board`` (старый) о плате ничего не говорит.

Что считается стартом для правила «перезапускается по кругу» (#5392): новый запуск того же контейнера
(``id`` не изменился) в ту же загрузку платы (``boot_id``), в которую он работал в прошлый раз. Деплой
создаёт контейнер заново, перезагрузка платы запускает все контейнеры — это действия оператора, не круг.

Отметки времени в состоянии — по часам платы. Когда часы шагают (плата без RTC после включения),
сторож зовёт :func:`shift_clock`: отметки сдвигаются на величину шага, отсчёты остаются прежними.

Время, когда сторож не работал, красным не считается: при запуске он зовёт :func:`resume`, и красное, о
котором ещё не сказано, отсчитывается заново с первого такта.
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
#: Часы платы ушли от монотонных больше чем на столько за один такт — это шаг часов, а не ход времени.
#: chrony правит малую разницу плавно; шаг он делает после включения платы без RTC (#5349).
CLOCK_JUMP_S = 10.0
#: Горячо (#5409): у Pi 5 вентилятор выходит на последнюю ступень при 75 °C, прошивка троттлит с 85 °C.
#: 80 °C дольше пяти минут — охлаждение не справляется, а запас до троттлинга ещё есть.
HOT_C = 80.0
#: Остыла — ниже этого: зазор 5 °C, чтобы плата на пороге не мигала сообщениями.
COOL_C = 75.0

HOST_TITLES = {"main": "Main", "vision": "Vision", "sound": "Sound"}
#: Узлы не на роботе: площадка на katana (стек `site`, ADR-0178, #6302). HIL робота их не гасит, в заголовке —
#: «площадка», а не «робот».
SITE_TITLES = {"site": "Площадка"}

GREEN, RED, PENDING = "green", "red", "pending"


def new_state() -> Dict[str, Any]:
    return {
        "version": 1,
        "hosts": {},
        "containers": {},
        "last_red_message": None,
        "last_green_message": None,
        "saved_at": None,
        "money": {},  # остатки на счетах сервисов: раздел ведёт ``money_watch.py``
    }


def key_of(host: str, name: str) -> str:
    return f"{host}/{name}"


def _title(key: str) -> str:
    host, _, name = key.partition("/")
    return f"{SITE_TITLES.get(host) or HOST_TITLES.get(host, host)} / {name}"


def _host_title(host: str) -> str:
    if host in SITE_TITLES:
        return SITE_TITLES[host]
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
        "container_id": "",
        "boot_id": "",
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


def _note_start(record: Dict[str, Any], container: Mapping[str, Any], boot_id: str, now: float) -> None:
    """Отметить старт контейнера для правила «по кругу».

    Старт — новый ``started_at`` или рост ``restart_count`` у того же контейнера (``id`` прежний) в ту же
    загрузку платы, в которую сторож видел его работающим. Не старт (#5392, 10.12.2026 — перезагрузка платы и
    деплой подряд дали «по кругу» про исправные контейнеры):

    * деплой создал контейнер заново — ``id`` другой;
    * плата перезагрузилась — ``boot_id`` другой, чем у прошлой работы контейнера.

    Агент без ``id`` и ``boot_id`` (старый) — считается по-старому, по ``started_at`` и ``restart_count``.
    Запись без этих полей (состояние от старого сторожа) при первом снимке с полями старт не считает:
    что было раньше, неизвестно.
    """
    started_at = str(container.get("started_at") or "")
    restart_count = int(container.get("restart_count") or 0)
    container_id = str(container.get("id") or "")
    known = bool(record["started_at"])
    same_container = not container_id or container_id == record.get("container_id")
    same_boot = not boot_id or boot_id == record.get("boot_id")
    restarted = started_at != record["started_at"] or restart_count > record["restart_count"]
    if known and same_container and same_boot and restarted:
        record["starts"].append(now)
    record["started_at"], record["restart_count"] = started_at, restart_count
    if container_id:
        record["container_id"] = container_id
    # Работающий контейнер запущен в нынешнюю загрузку платы: её и запоминаем. У остановленного остаётся
    # загрузка его последней работы — так первый старт после перезагрузки отличим от перезапуска.
    if boot_id and container.get("state") == "running":
        record["boot_id"] = boot_id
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


def _number(value: Any) -> Optional[float]:
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def describe_board(board: Mapping[str, Any]) -> str:
    """«81.5 °C, вентилятор 4/4, просадка питания» — то, что агент знает о плате."""
    parts = []
    temp = _number(board.get("temp_c"))
    if temp is not None:
        parts.append(f"{temp:.1f} °C")
    if "fan_state" in board and "fan_state_max" in board:
        parts.append(f"вентилятор {board['fan_state']}/{board['fan_state_max']}")
    if board.get("under_voltage") is True:
        parts.append("просадка питания")
    return ", ".join(parts) or "нет данных"


def _observe_board(info: Dict[str, Any], board: Any, boot_id: str, now: float) -> None:
    """Жар и питание платы по блоку ``board`` агента. Нет блока — нет и суждения о плате."""
    if not isinstance(board, Mapping):
        info["hot_now"] = False
        return
    temp = _number(board.get("temp_c"))
    hot = temp is not None and temp >= HOT_C
    cool = temp is not None and temp < COOL_C
    info["hot_now"] = hot
    if hot:
        info["hot_since"] = info.get("hot_since") if info.get("hot_since") is not None else now
        info["cool_since"] = None
        info["hot_reason"] = describe_board(board)
    elif cool:
        info["cool_since"] = info.get("cool_since") if info.get("cool_since") is not None else now
        info["cool_reason"] = describe_board(board)
        # Жар без сообщения кончается, только когда плата продержалась прохладной.
        if not info.get("hot_alerted") and now - info["cool_since"] >= RECOVER_AFTER_S:
            info["hot_since"] = None
    else:
        info["cool_since"] = None  # между порогами: жар не начинается и не кончается
    if boot_id and board.get("under_voltage") is True:
        info["power_boot"] = boot_id
        info["power_reason"] = describe_board(board)


def observe(state: Dict[str, Any], snapshots: Mapping[str, Optional[Mapping[str, Any]]], now: float) -> None:
    """Обновить таймеры. ``snapshots[host] is None`` — агент узла не ответил.

    Замок HIL стоит на одном узле (Main), а контейнеры HIL гасит на всех: замок на любом узле — молчит весь робот.
    Площадку (``SITE_TITLES``) стенд не трогает: о ней сторож говорит и под замком.
    """
    robot_hil = any(snapshot is not None and snapshot.get("hil_locked") for snapshot in snapshots.values())
    for host, snapshot in snapshots.items():
        info = state["hosts"].setdefault(host, {"down_since": None, "down_alerted": False, "hil": False})
        if snapshot is None:
            info["down_since"] = info["down_since"] if info["down_since"] is not None else now
            info["hot_now"] = False  # о плате, которая молчит, судить нечем: о ней скажет «не отвечает»
            continue  # контейнеры узла не трогаем: о них нечего знать, пока узел молчит
        info["down_since"] = None
        # Плата — до замка HIL: стенд гасит контейнеры намеренно, а греет плату по-настоящему.
        _observe_board(info, snapshot.get("board"), str(snapshot.get("boot_id") or ""), now)
        info["hil"] = robot_hil and host not in SITE_TITLES
        if info["hil"]:
            _silence_host(state, host)
            continue
        boot_id = str(snapshot.get("boot_id") or "")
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
            _note_start(record, container, boot_id, now)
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


def resume(state: Dict[str, Any]) -> None:
    """Сторож запустился: красное и молчание узла, о которых ещё не сказано, считаются заново.

    Пока сторож не работал, он не видел ни контейнеров, ни узлов. Отметка «красный с …» из сохранённого
    состояния после запуска значила бы «красный всё время, пока я не смотрел». 10.12.2026 это дало ложное
    сообщение (#5392): во время деплоя четыре контейнера Sound Pi секунду стояли ``created``, через пять минут
    Sound Pi перезагрузили, и на первом такте после загрузки они снова были ``created`` — сторож сложил два
    мгновения в «красный 5 мин». Состояние пишется на диск раз в пять минут, поэтому отметка в файле может
    остаться и от случая, который давно прошёл.

    То, о чём уже сказано (``alerted``, ``muted``, ``down_alerted``), не трогается: повтора не будет, а
    «вернулось» придёт. Старты для правила «по кругу» — события, а не отсчёт: они тоже остаются.
    """
    for info in state["hosts"].values():
        if not info.get("down_alerted"):
            info["down_since"] = None
        if info.get("hot_since") is not None and not info.get("hot_alerted"):
            info["hot_since"] = None
        if info.get("cool_since") is not None:
            info["cool_since"] = None
    for record in state["containers"].values():
        if not record.get("alerted") and not record.get("muted"):
            record["red_since"] = None
            record["reason"] = ""


def shift_clock(state: Dict[str, Any], delta: float) -> None:
    """Часы платы шагнули на ``delta`` секунд: сдвинуть на столько же все отметки времени состояния.

    Отсчёты сторожа — разности «сейчас минус отметка». Шаг часов меняет разность на свою величину, хотя
    столько времени не прошло: 10.12.2026 после включения Sound Pi стартовал с часами из прошлого, chrony
    перевёл их вперёд, и узел, который загружался две минуты, «не отвечал 1416 ч 34 мин» (#5392).
    После сдвига отметок каждый отсчёт такой же, как до шага. Флаги «уже сказано» не трогаются.
    """

    def moved(value: Any) -> Any:
        return value + delta if isinstance(value, (int, float)) and not isinstance(value, bool) else value

    for info in state["hosts"].values():
        for field in ("down_since", "hot_since", "cool_since"):
            if field in info:
                info[field] = moved(info[field])
    for record in state["containers"].values():
        for field in ("first_seen", "last_seen", "red_since", "green_since", "alerted_red_since"):
            record[field] = moved(record.get(field))
        for field in ("incidents", "starts"):
            record[field] = [moved(moment) for moment in record.get(field) or []]
    for field in ("last_red_message", "last_green_message", "saved_at"):
        state[field] = moved(state.get(field))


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
        "hot": [],
        "power": [],
        "host_up": [],
        "green": [],
        "stable": [],
        "loop_end": [],
        "cool": [],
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
        hot_since, cool_since = info.get("hot_since"), info.get("cool_since")
        if (
            bad_allowed
            and info.get("hot_now")
            and hot_since is not None
            and not info.get("hot_alerted")
            and now - hot_since >= ALERT_AFTER_S
        ):
            batch["hot"].append(host)
        if good_allowed and info.get("hot_alerted") and cool_since is not None and now - cool_since >= RECOVER_AFTER_S:
            batch["cool"].append(host)
        if bad_allowed and info.get("power_boot") and info.get("power_boot") != info.get("power_alerted_boot"):
            batch["power"].append(host)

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


def _where(batch: Mapping[str, List[str]]) -> str:
    """Где красное: «на роботе», «на площадке» или «на роботе и площадке» — по узлам плохих новостей."""
    hosts = set(batch["host_down"]) | set(batch["hot"]) | set(batch["power"])
    for kind in ("red", "flapping", "loop"):
        hosts |= {key.partition("/")[0] for key in batch[kind]}
    on_site = any(host in SITE_TITLES for host in hosts)
    on_robot = any(host not in SITE_TITLES for host in hosts)
    if on_site and not on_robot:
        return "на площадке"
    if on_site:
        return "на роботе и площадке"
    return "на роботе"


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
    for host in batch["hot"]:
        info = state["hosts"][host]
        reason = info.get("hot_reason") or "нет данных"
        bad.append(f"{_host_title(host)} — горячо {_minutes(now - info['hot_since'])}: {reason}")
    for host in batch["power"]:
        info = state["hosts"][host]
        bad.append(
            f"{_host_title(host)} — просадка питания ({info.get('power_reason') or 'нет данных'}): "
            "проверь блок питания и провод; до перезагрузки платы больше о ней не скажу"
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
    for host in batch["cool"]:
        good.append(f"{_host_title(host)} остыла: {state['hosts'][host].get('cool_reason') or 'нет данных'}")

    messages = []
    if bad:
        messages.append("\n".join([f"🔴 Сторож: {_where(batch)} красное"] + _capped(bad)))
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
    for host in batch["hot"]:
        state["hosts"][host]["hot_alerted"] = True
    for host in batch["cool"]:
        state["hosts"][host].update(hot_alerted=False, hot_since=None)
    for host in batch["power"]:
        info = state["hosts"][host]
        info["power_alerted_boot"] = info.get("power_boot")
    if any(batch[kind] for kind in BAD_KINDS):
        state["last_red_message"] = now
    if any(batch[kind] for kind in GOOD_KINDS):
        state["last_green_message"] = now


BAD_KINDS = ("host_down", "red", "flapping", "loop", "hot", "power")
GOOD_KINDS = ("host_up", "green", "stable", "loop_end", "cool")


def only(batch: Mapping[str, List[str]], kinds: Tuple[str, ...]) -> Dict[str, List[str]]:
    """Та же пачка, но только с видами ``kinds``: плохие и хорошие новости уходят и отмечаются порознь."""
    return {kind: (list(keys) if kind in kinds else []) for kind, keys in batch.items()}


def has_news(batch: Mapping[str, List[str]]) -> bool:
    return any(batch.values())

#!/usr/bin/env python3
"""Сторож контейнеров (#5261): сообщение владельцу в Telegram, когда контейнер красный дольше пяти минут.

6–7 декабря 2026 ``nav2`` сутки стоял ``unhealthy``, и никто не узнал. Сторож раз в 30 с опрашивает агентов
здоровья трёх Pi и площадки на katana (``container_agent.py``), решает по правилам ``alert_rules.py`` и пишет
напрямую в Bot API.
От ROS и zenoh не зависит: когда красные роутеры, сообщение всё равно уйдёт.

Без спама (решение Шифу 07.12) — пороги и паузы в ``alert_rules.py``: одно сообщение на случай и одно о
возврате, покрасневшее вместе — одним сообщением, мигающий контейнер замолкает.

Заодно сторож следит за деньгами: раз в полчаса спрашивает остатки у DeepSeek, KIE и MiniMax и предупреждает, пока
они не кончились (``money_watch.py``).

Часы платы шагают (платы без RTC, #5349), а отсчёты сторожа идут по ним. Поэтому каждый такт сторож
сверяет ход часов платы с монотонными часами и при шаге сдвигает отметки состояния (#5392).

Режимы:

* без флага — вечный цикл;
* ``--check`` — healthcheck контейнера сторожа: цикл жив и есть чем писать;
* ``--test-message`` — одно сообщение «проверка связи» и выход (приёмка канала руками).

Токен бота — только из окружения и только в URL запроса: в лог не попадает ни он, ни текст исключения с ним.
Только стандартная библиотека.
"""

from __future__ import annotations

import json
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Callable, Dict, List, Mapping, Optional, Tuple

import alert_rules as rules
import money_watch as money

#: Агенты трёх Pi в сети робота и площадки на katana (стек `site`, адрес katana в сети площадки — тот же, что
#: ``LOKI_HOST``). Переопределяется ``HEALTH_AGENTS`` (``узел=url,узел=url``).
DEFAULT_AGENTS = (
    "main=http://10.1.1.10:9108,vision=http://10.1.1.21:9108,sound=http://10.1.1.22:9108,"
    "site=http://192.168.2.122:9108"
)
#: Такт опроса.
PERIOD_S = 30.0
#: Срок ответа агента и Bot API.
HTTP_TIMEOUT_S = 8.0
#: Состояние сторожа: том контейнера, переживает перезапуск.
STATE_PATH = "/state/alert_state.json"
#: Таймеры без новостей пишутся на диск не чаще этого (SD-карта); после каждого сообщения — сразу.
SAVE_EVERY_S = 300.0
#: Отметка «цикл жив» для healthcheck: tmpfs, на диск не идёт.
HEARTBEAT_PATH = "/dev/shm/health_alert_heartbeat"
#: Отметка старше этого — цикл завис.
HEARTBEAT_STALE_S = 4 * PERIOD_S
#: Строка «жив» в лог контейнера — раз в столько тактов.
STATUS_EVERY_TICKS = 20

Fetch = Callable[[str], Optional[Mapping[str, Any]]]
Send = Callable[[str], bool]


def parse_agents(text: str) -> Dict[str, str]:
    """``main=http://…,vision=http://…`` → ``{узел: url}``; пустые и кривые куски пропускаются."""
    agents: Dict[str, str] = {}
    for chunk in (text or "").split(","):
        host, _, url = chunk.strip().partition("=")
        if host.strip() and url.strip().startswith("http"):
            agents[host.strip()] = url.strip().rstrip("/")
    return agents


def fetch_snapshot(url: str, timeout: float = HTTP_TIMEOUT_S) -> Optional[Mapping[str, Any]]:
    """Снимок агента или ``None``: не ответил, ответил не 200, прислал не JSON."""
    try:
        with urllib.request.urlopen(f"{url}/containers", timeout=timeout) as response:
            if response.status != 200:
                return None
            data = json.loads(response.read().decode("utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) and isinstance(data.get("containers"), list) else None


def send_telegram(token: str, chat_id: str, text: str, timeout: float = HTTP_TIMEOUT_S) -> bool:
    """Сообщение в чат владельца. ``False`` — не ушло; причина в лог без токена."""
    body = urllib.parse.urlencode({"chat_id": chat_id, "text": text, "disable_web_page_preview": "true"}).encode()
    request = urllib.request.Request(f"https://api.telegram.org/bot{token}/sendMessage", data=body, method="POST")
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return response.status == 200 and bool(json.loads(response.read().decode("utf-8")).get("ok"))
    except urllib.error.HTTPError as exc:
        print(f"container_alert: Telegram отказал: HTTP {exc.code}", flush=True)
    except (OSError, ValueError) as exc:
        print(f"container_alert: Telegram недоступен: {type(exc).__name__}", flush=True)
    return False


def load_state(path: str) -> Dict[str, Any]:
    try:
        with open(path, encoding="utf-8") as handle:
            state = json.load(handle)
    except (OSError, ValueError):
        return rules.new_state()
    if not isinstance(state, dict) or state.get("version") != 1:
        return rules.new_state()
    for key, default in rules.new_state().items():
        state.setdefault(key, default)
    return state


def save_state(path: str, state: Mapping[str, Any]) -> None:
    tmp = f"{path}.tmp"
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(state, handle, ensure_ascii=False)
    os.replace(tmp, path)


def settle_clock(state: Dict[str, Any], previous: Optional[Tuple[float, float]], now: float, steady: float) -> float:
    """Сдвинуть отметки состояния, если часы платы шагнули. Возвращает величину шага; 0 — шага не было.

    ``previous`` — часы платы и монотонные часы прошлого такта. Между тактами они идут одинаково; разница
    больше ``CLOCK_JUMP_S`` — шаг часов платы (chrony после включения без RTC).

    Первый такт после запуска (``previous is None``): прошлого такта нет. Если часы платы позади времени,
    когда состояние сохранили, плата включилась с часами из прошлого и chrony их ещё не сверил. Отметки
    состояния переводятся в нынешние часы платы: потом, когда chrony шагнёт вперёд, они сдвинутся вместе
    со всеми. Без этого сохранённые отметки после шага оказались бы в будущем, и отсчёты по ним встали бы.
    """
    if previous is None:
        saved = state.get("saved_at")
        behind = isinstance(saved, (int, float)) and not isinstance(saved, bool) and now < saved - rules.CLOCK_JUMP_S
        jump = now - saved if behind else 0.0
    else:
        jump = (now - previous[0]) - (steady - previous[1])
        if abs(jump) <= rules.CLOCK_JUMP_S:
            jump = 0.0
    if jump:
        rules.shift_clock(state, jump)
        money.shift(state["money"], jump)
    return jump


def tick(state: Dict[str, Any], agents: Mapping[str, str], now: float, fetch: Fetch, send: Send) -> List[str]:
    """Один такт: опросить агентов, обновить таймеры, сказать, что пора. Возвращает ушедшие сообщения.

    Плохие и хорошие новости уходят и отмечаются порознь: не ушло одно — второе не теряется и не дублируется.
    """
    rules.observe(state, {host: fetch(url) for host, url in agents.items()}, now)
    batch = rules.due(state, now)
    sent: List[str] = []
    for kinds in (rules.BAD_KINDS, rules.GOOD_KINDS):
        part = rules.only(batch, kinds)
        if not rules.has_news(part):
            continue
        messages = rules.render(state, part, now)
        if all(send(message) for message in messages):
            rules.acknowledge(state, part, now)
            sent.extend(messages)
    return sent


def summary(state: Mapping[str, Any]) -> str:
    hosts = state["hosts"]
    down = sorted(host for host, info in hosts.items() if info.get("down_since") is not None)
    red = sorted(key for key, record in state["containers"].items() if record.get("red_since") is not None)
    return (
        f"узлов отвечает {len(hosts) - len(down)} из {len(hosts)}, контейнеров {len(state['containers'])}, "
        f"красных сейчас {len(red)}{': ' + ', '.join(red) if red else ''}; {money.summary(state['money'])}"
    )


def beat(path: str = HEARTBEAT_PATH) -> None:
    try:
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(str(time.monotonic()))
    except OSError:
        pass


def check(path: str = HEARTBEAT_PATH, now: Optional[float] = None) -> tuple:
    """Код выхода healthcheck и причина: нет токена или чата — красный, цикл молчит — красный."""
    if not os.environ.get("HEALTH_ALERT_DRY_RUN") and not (
        os.environ.get("TELEGRAM_BOT_TOKEN") and os.environ.get("HEALTH_ALERT_CHAT_ID")
    ):
        return 1, "container_alert: нет TELEGRAM_BOT_TOKEN или HEALTH_ALERT_CHAT_ID — сообщать нечем"
    try:
        with open(path, encoding="utf-8") as handle:
            last = float(handle.read().strip())
    except (OSError, ValueError):
        return 1, f"container_alert: нет отметки цикла {path}"
    age = (time.monotonic() if now is None else now) - last
    if age > HEARTBEAT_STALE_S or age < -1.0:
        return 1, f"container_alert: цикл молчит {age:.0f} с"
    return 0, ""


def make_sender() -> Send:
    token = os.environ.get("TELEGRAM_BOT_TOKEN", "")
    chat_id = os.environ.get("HEALTH_ALERT_CHAT_ID", "")
    if os.environ.get("HEALTH_ALERT_DRY_RUN"):

        def dry(text: str) -> bool:
            print(f"container_alert [dry-run]:\n{text}", flush=True)
            return True

        return dry
    if not (token and chat_id):

        def mute(_text: str) -> bool:
            print(
                "container_alert: сообщение не отправлено — нет TELEGRAM_BOT_TOKEN или HEALTH_ALERT_CHAT_ID", flush=True
            )
            return False

        return mute
    return lambda text: send_telegram(token, chat_id, text)


def run(
    agents: Mapping[str, str],
    state_path: str,
    send: Send,
    fetch: Fetch = fetch_snapshot,
    clock: Callable[[], float] = time.time,
    sleep: Callable[[float], None] = time.sleep,
    ticks: Optional[int] = None,
    monotonic: Callable[[], float] = time.monotonic,
    ask_money: Callable[[money.Service], Optional[money.Left]] = money.ask,
) -> int:
    """Вечный цикл сторожа; ``ticks`` ограничивает его только в тесте."""
    state = load_state(state_path)
    rules.resume(state)  # время, когда сторож не работал, красным не считается
    saved_steady: Optional[float] = None
    money_steady: Optional[float] = None
    previous: Optional[Tuple[float, float]] = None
    done = 0
    print(f"container_alert: старт, агенты: {', '.join(f'{h}={u}' for h, u in agents.items())}", flush=True)
    while ticks is None or done < ticks:
        now, steady = clock(), monotonic()
        jump = settle_clock(state, previous, now, steady)
        previous = (now, steady)
        if jump:
            print(f"container_alert: часы платы шагнули на {jump:+.0f} с — отметки времени сдвинуты", flush=True)
        sent: List[str] = []
        try:
            sent += tick(state, agents, now, fetch, send)
            if money_steady is None or steady - money_steady >= money.EVERY_S:
                money_steady = steady
                sent += money.tick(state["money"], now, send, ask_money)
        except Exception as exc:  # noqa: BLE001 — сторож не должен умереть от одного кривого снимка
            print(f"container_alert: такт упал: {type(exc).__name__}: {exc}", flush=True)
        for message in sent:
            print(f"container_alert: отправлено:\n{message}", flush=True)
        if sent or saved_steady is None or steady - saved_steady >= SAVE_EVERY_S:
            try:
                state["saved_at"] = now
                save_state(state_path, state)
                saved_steady = steady
            except OSError as exc:
                print(f"container_alert: состояние не сохранено: {type(exc).__name__}", flush=True)
        if done % STATUS_EVERY_TICKS == 0:
            print(f"container_alert: жив — {summary(state)}", flush=True)
        beat()
        done += 1
        if ticks is None or done < ticks:
            sleep(PERIOD_S)
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if args[:1] == ["--check"]:
        code, reason = check()
        if reason:
            print(reason, file=sys.stderr)
        return code
    send = make_sender()
    if args[:1] == ["--test-message"]:
        return 0 if send("Сторож: проверка связи. Это сообщение отправлено вручную, с роботом всё как было.") else 1
    agents = parse_agents(os.environ.get("HEALTH_AGENTS") or DEFAULT_AGENTS)
    if not agents:
        print("container_alert: HEALTH_AGENTS пуст — опрашивать некого", file=sys.stderr)
        return 2
    return run(agents, os.environ.get("HEALTH_ALERT_STATE") or STATE_PATH, send)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

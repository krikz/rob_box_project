#!/usr/bin/env python3
"""Сторож денег: хозяин узнаёт, что сервис робота вот-вот замолчит, пока тот ещё работает.

За неделю робот дважды узнавал об этом последним: 23.12.2026 кончилась оплата распознавания речи, 28.12 — счёт
DeepSeek. Сторож контейнеров (``container_alert.py``) раз в полчаса спрашивает остатки у сервисов, чьи ключи лежат в
окружении, и пишет хозяину: осталось мало, кончилось, пополнено. На случай — по одному сообщению. Счёт, который был
пуст с первого взгляда, — не новость: о нём сторож скажет, только когда его пополнят.

«Мало» — меньше чем на :data:`WARN_DAYS` суток по расходу последних дней: сумме убываний между отметками, поэтому
пополнение расчёта не портит. Норма подписки обновляется сама: о ней речь, только если до обновления её не хватит.
Расхода ещё не видно — по порогу :attr:`Service.low`. Ночью сторож ждёт утра: чинить счёт в три часа некому.

Яндекса здесь нет: ключ распознавания речи счёта не видит. Счёт DeepSeek нужен, пока робот зовёт его напрямую; через
подписку MiniMax (``DEEPSEEK_VIA=minimax``, docker-compose.yaml) робот тратит её норму, и о DeepSeek сторож молчит.

    docker exec health-alert python3 /ros_scripts/health/money_watch.py     # сколько осталось сейчас

Правила — чистые функции над словарём состояния, сеть — только :func:`ask`. Только стандартная библиотека.
"""

from __future__ import annotations

import json
import os
import urllib.request
from typing import Any, Callable, Dict, List, Mapping, NamedTuple, Optional, Tuple

#: Как часто спрашивать остатки.
EVERY_S = 1800.0
#: Срок ответа сервиса.
HTTP_TIMEOUT_S = 8.0
#: На столько суток вперёд предупреждаем: успеть заметить сообщение и пополнить.
WARN_DAYS = 3.0
#: Отметка остатка для расчёта расхода — раз в столько, хранится за столько.
MARK_EVERY_S = 6 * 3600.0
MARKS_KEPT_S = 8 * 86400.0
#: Меньше этого срока расход не считаем: один вечер разговоров — ещё не привычка.
SPEND_MIN_S = 86400.0
#: Часы, когда хозяину можно писать, и сдвиг Москвы от UTC.
DAY_HOURS = range(9, 22)
MOSCOW_H = 3

EMPTY, LOW, OK = "empty", "low", "ok"
#: Меньше этого — пусто: сервисы отвечают и «-0.00».
NOTHING = 0.005


class Left(NamedTuple):
    """Остаток сервиса и через сколько секунд он обновится сам (``None`` — только пополнением)."""

    value: float
    renews_s: Optional[float] = None


class Service(NamedTuple):
    """Сервис, у которого можно спросить остаток."""

    key: str
    title: str
    env: str
    url: str
    #: Ответ сервиса -> остаток; кривой ответ — исключение, его ловит :func:`ask`.
    read: Callable[[Mapping[str, Any]], Left]
    #: Остаток словами: «1,20 $».
    amount: Callable[[float], str]
    #: Мало и без расчёта расхода.
    low: float
    #: Чем это грозит роботу и что делать.
    role: str
    refill: str


def _dollars(body: Mapping[str, Any]) -> Left:
    """Счёт DeepSeek в долларах. Валют две, минус в юанях — старый хвост, денег он не отнимает (28.12.2026)."""
    if not body.get("is_available", True):
        return Left(0.0)
    rates = {"USD": 1.0, "CNY": 1 / 7.0}
    return Left(sum(
        max(0.0, float(row["total_balance"])) * rates.get(str(row.get("currency")), 0.0)
        for row in body["balance_infos"]
    ))


def _credits(body: Mapping[str, Any]) -> Left:
    return Left(float(body["data"]))


def _week(body: Mapping[str, Any]) -> Left:
    """Сколько процентов недельной нормы подписки MiniMax осталось: счёта у неё нет."""
    row = next(row for row in body["model_remains"] if row.get("model_name") == "general")
    used = float(str(row["current_weekly_used_percent"]).rstrip("%"))
    return Left(100.0 - used, float(row["weekly_remains_time"]) / 1000.0)


def _plural(count: int, one: str, few: str, many: str) -> str:
    if count % 10 == 1 and count % 100 != 11:
        return one
    return few if count % 10 in (2, 3, 4) and count % 100 not in (12, 13, 14) else many


def _covers(credits: float) -> str:
    whole, covers = int(credits), int(credits // 12)
    return (f"{whole} {_plural(whole, 'кредит', 'кредита', 'кредитов')} — "
            f"{covers} {_plural(covers, 'песня', 'песни', 'песен')}")


SERVICES: Tuple[Service, ...] = (
    Service(
        "deepseek", "DeepSeek", "DEEPSEEK_API_KEY", "https://api.deepseek.com/user/balance", _dollars,
        lambda value: f"{value:.2f} $".replace(".", ","), 0.5,
        "Им робот думает; без него — запасным мозгом, дольше.",
        "Пополнить: https://platform.deepseek.com/top_up",
    ),
    Service(
        "kie", "KIE (Suno)", "KIE_API", "https://api.kie.ai/api/v1/chat/credit", _credits, _covers, 60.0,
        "На эти кредиты робот записывает песни и каверы.",
        "Пополнить: https://kie.ai/billing",
    ),
    Service(
        "minimax", "MiniMax", "MINIMAX_API_KEY",
        "https://api.minimax.io/backend/account/token_plan/remains_percent", _week,
        lambda value: f"{value:.0f} % недельной нормы", 10.0,
        "Это голос и мозг робота; без него он говорит голосом Яндекса и понимает только простые команды.",
        "Раньше — только сменой подписки: https://platform.minimax.io",
    ),
)


def _spent(service: Service) -> bool:
    """Тратит ли робот этот счёт. DeepSeek через подписку MiniMax свой счёт не трогает."""
    return service.key != "deepseek" or os.environ.get("DEEPSEEK_VIA", "").strip().lower() != "minimax"


def ask(service: Service, timeout: float = HTTP_TIMEOUT_S) -> Optional[Left]:
    """Остаток сервиса; ``None`` — ключа нет, счёт роботу не нужен, сервис не ответил или ответил непонятно.
    Ключ — только в заголовке."""
    key = os.environ.get(service.env, "")
    if not key or not _spent(service):
        return None
    request = urllib.request.Request(service.url, headers={
        "Authorization": f"Bearer {key}", "Accept": "application/json", "User-Agent": "rob-box-health-alert"})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return service.read(json.loads(response.read().decode("utf-8")))
    except (OSError, ValueError, LookupError, TypeError, AttributeError, StopIteration) as exc:
        print(f"money_watch: {service.title} не ответил про остаток: {type(exc).__name__}", flush=True)
        return None


# --- расход и уровень -----------------------------------------------------------------------------------------------


def observe(book: Dict[str, Any], key: str, left: Left, now: float) -> None:
    """Записать остаток. ``book`` — раздел «money» состояния сторожа."""
    known = "" if left.value >= NOTHING else EMPTY
    record = book.setdefault(key, {"marks": [], "told": known, "told_value": left.value})
    record["value"], record["renews_s"] = left.value, left.renews_s
    marks = record["marks"]
    if not marks or now - marks[-1][0] >= MARK_EVERY_S or left.value > marks[-1][1]:
        marks.append([now, left.value])
    record["marks"] = [mark for mark in marks if now - mark[0] < MARKS_KEPT_S]


def days_left(record: Mapping[str, Any], now: float) -> Optional[float]:
    """На сколько суток хватит остатка; ``None`` — расхода ещё не видно."""
    points = [*record["marks"], [now, record["value"]]]
    seconds = points[-1][0] - points[0][0]
    spent = sum(max(0.0, before[1] - after[1]) for before, after in zip(points, points[1:]))
    if seconds < SPEND_MIN_S or spent <= 0:
        return None
    return record["value"] / (spent / (seconds / 86400.0))


def level(service: Service, record: Mapping[str, Any], now: float) -> str:
    if record["value"] < NOTHING:
        return EMPTY
    days, renews_s = days_left(record, now), record["renews_s"]
    soon = days is not None and days < WARN_DAYS and (renews_s is None or days * 86400.0 < renews_s)
    return LOW if soon or record["value"] < service.low else OK


# --- что сказать ----------------------------------------------------------------------------------------------------


def _days(days: float) -> str:
    whole = max(1, round(days))
    return f"{whole} {_plural(whole, 'день', 'дня', 'дней')}"


def _amount(service: Service, record: Mapping[str, Any], now: float) -> str:
    days = days_left(record, now)
    return service.amount(record["value"]) + (f", примерно на {_days(days)}" if days is not None else "")


def _help(service: Service, record: Mapping[str, Any]) -> str:
    renews_s = record["renews_s"]
    itself = f"Обновится само через {_days(renews_s / 86400.0)}. " if renews_s is not None else ""
    return f"{service.role}\n{itself}{service.refill}"


def _news(service: Service, record: Mapping[str, Any], now: float) -> Tuple[str, str]:
    """``(о чём сказано, текст)``; пустой текст — новостей нет."""
    state, told = level(service, record, now), record["told"]
    if told and record["value"] > record["told_value"] + service.low:
        return (LOW if state == LOW else ""), f"💳 {service.title}: снова {_amount(service, record, now)}."
    if state == EMPTY and told != EMPTY:
        return EMPTY, f"💳 {service.title}: кончилось. {_help(service, record)}"
    if state == LOW and not told:
        return LOW, f"💳 {service.title}: осталось {_amount(service, record, now)}. {_help(service, record)}"
    return told, ""


def tick(book: Dict[str, Any], now: float, send: Callable[[str], bool],
         asked: Callable[[Service], Optional[Left]] = ask) -> List[str]:
    """Спросить остатки и сказать новости. Не ушло сообщение — останется новостью до следующего раза."""
    sent: List[str] = []
    for service in SERVICES:
        left = asked(service)
        if left is None:
            continue
        observe(book, service.key, left, now)
        record = book[service.key]
        told, text = _news(service, record, now)
        if text and _daytime(now) and send(text):
            record["told"], record["told_value"] = told, left.value
            sent.append(text)
    return sent


def _daytime(now: float) -> bool:
    return int(now // 3600 + MOSCOW_H) % 24 in DAY_HOURS


def shift(book: Mapping[str, Any], delta: float) -> None:
    """Часы платы шагнули (``alert_rules.shift_clock``): отметки остатков — вместе с ними."""
    for record in book.values():
        record["marks"] = [[moment + delta, value] for moment, value in record["marks"]]


def summary(book: Mapping[str, Any]) -> str:
    """«DeepSeek 4,10 $, KIE (Suno) 392 кредита — 32 песни» — строка журнала сторожа."""
    return ", ".join(f"{service.title} {service.amount(book[service.key]['value'])}"
                     for service in SERVICES if service.key in book) or "остатков не видно"


def main() -> None:
    book: Dict[str, Any] = {}
    for service in SERVICES:
        left = ask(service)
        if left is not None:
            observe(book, service.key, left, 0.0)
    print(summary(book))


if __name__ == "__main__":
    main()

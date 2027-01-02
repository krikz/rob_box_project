"""Прогрев MiniMax при старте ``tts_node`` (#5749) и пульс: соединение готово к следующей реплике (#7011).

Первая фраза после старта трижды из четырёх не укладывалась в срок первого звука (13.12 19:19, 14.12 11:37,
15.12 07:55 UTC), хотя у обычных реплик таких отказов 3-4 %. Первая реплика платит за всё холодное разом: провайдер
создаётся лениво вместе с HTTP-клиентом и TLS-контекстом, вечный TTS-loop - при первом синтезе, первый запрос тянет
ленивые импорты httpx и впервые идёт по пути до ``api.minimax.io`` (DNS, шлюз площадки, TLS). Всё это - внутри срока
первого звука, и MiniMax на 30 с помечается мёртвым, а первые фразы звучат голосом Яндекса.

Прогрев сразу после старта узла ставит на тот же TTS-loop одну задачу: создать провайдера и отправить его же
клиентом лёгкий ``HEAD`` к API - без синтеза, без ключа в запросе и без денег. В журнал - сколько ушло на клиента и на
ответ. Провайдера по итогу прогрева не помечает и ``provider_state`` не трогает: неудачный прогрев - строка журнала,
а не повод уйти на Яндекс. Новых потоков нет: задача идёт на том же loop, что и поток синтеза (BLK-9).

Пульс. Зарубежный трафик площадки идёт через одно соединение туннеля. Пока кто-то качает большой файл, один оборот
через него длится 2,6 с, а не 0,17 с. Готовому соединению на реплику нужен один оборот, новому - два-три: TLS, сам
запрос, иногда DNS. Замер 28.12.2026 при загрузке 1,1 МБ/с, восемь пар одинакового синтеза разом: по готовому первый
звук через 2,8-3,2 с, по новому - через 6,1-8,5 с, а ждём мы его 4 с. Клиент закрывает соединение через 100 с простоя,
и после паузы в разговоре робот отвечал голосом Яндекса вчетверо чаще: 8,1 % реплик против 2,2 % (журнал 18-27.12).
Поэтому раз в :data:`BEAT_S` тот же лёгкий ``HEAD`` - соединение не остывает, и в отдыхе после отказа тоже.

Функции модуля, а не методы узла: ``TTSNode`` не растёт (class_budget, ADR-0145).
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import time
from typing import Any, Awaitable, Callable, Optional

#: Сколько ждать ответа API при прогреве, с: дольше - уже не «холодный путь», а эпизод сети (замер #5749).
PROBE_TIMEOUT_S = 8.0
#: Пульс чаще, чем клиент закрывает простаивающее соединение (``rob_box_llm.http_keepalive``, 100 с), с.
BEAT_S = 80.0
#: Ответ пульса ждём дольше прогрева: в заторе новое соединение встаёт 6-10 с, а обрыв по сроку закрыл бы его.
BEAT_TIMEOUT_S = 30.0
#: Ответ дольше - строка в журнал, с: столько же подождёт и первый звук реплики.
SLOW_BEAT_S = 1.5


def wanted(node: Any) -> bool:
    """Прогрев нужен, когда MiniMax - первый в цепочке и ключ задан (без ключа провайдер не создаётся)."""
    chain = list(getattr(node, "provider_chain", None) or [])
    return bool(chain) and chain[0] == "minimax" and bool(getattr(node, "minimax_api_key", ""))


def start_minimax_warmup(
    node: Any, loop_factory: Optional[Callable[[], asyncio.AbstractEventLoop]] = None
) -> Optional[concurrent.futures.Future]:
    """Поставить прогрев и пульс на вечный TTS-loop и не ждать их; прогрев не нужен - ``None``, и пульса нет."""
    if not wanted(node):
        return None
    if loop_factory is None:
        from rob_box_voice.tts_node import _ensure_tts_loop as loop_factory  # noqa: PLC0415 - tts_node импортирует нас
    loop = loop_factory()
    node._minimax_pulse = asyncio.run_coroutine_threadsafe(keep_warm(node), loop)
    return asyncio.run_coroutine_threadsafe(warm_minimax(node), loop)


def stop_minimax_pulse(node: Any) -> None:
    """Узел уходит: пульс снять, пока клиент ещё не закрыт. Пульса не было - ничего."""
    pulse = getattr(node, "_minimax_pulse", None)
    if pulse is not None:
        pulse.cancel()


async def warm_minimax(node: Any) -> Optional[int]:
    """Создать провайдера и коснуться API его клиентом. Вернуть код ответа HTTP; не вышло - ``None``."""
    log = node.get_logger()
    started = time.monotonic()
    try:
        provider = node._ensure_minimax_provider()
        made = time.monotonic()
        response = await provider._client.head(f"{provider._base_url}/", timeout=PROBE_TIMEOUT_S)
    except Exception as exc:  # noqa: BLE001 - прогрев только для журнала, синтезу он не мешает
        log.warning(
            f"🔥 [issue 5749] прогрев MiniMax не удался через {time.monotonic() - started:.2f} с: "
            f"{type(exc).__name__}: {exc}"
        )
        return None
    log.info(
        f"🔥 [issue 5749] прогрев MiniMax: клиент {made - started:.2f} с, "
        f"ответ API {time.monotonic() - made:.2f} с (HTTP {response.status_code})"
    )
    return response.status_code


async def keep_warm(node: Any, pause: Callable[[float], Awaitable[Any]] = asyncio.sleep) -> None:
    """Пульс до остановки узла. Хозяин выбрал другой голос - удар пропущен: соединение MiniMax пока не нужно."""
    while True:
        await pause(BEAT_S)
        if wanted(node):
            await beat(node)


async def beat(node: Any) -> None:
    """Один удар: ``HEAD`` клиентом провайдера. Быстрый ответ - молча; долгий или отказ - строка журнала, и всё: решать,
    жив ли MiniMax, по-прежнему дело реплики."""
    log, started = node.get_logger(), time.monotonic()
    try:
        provider = node._ensure_minimax_provider()
        await provider._client.head(f"{provider._base_url}/", timeout=BEAT_TIMEOUT_S)
    except Exception as exc:  # noqa: BLE001 - пульс только держит соединение, следующий удар откроет новое
        log.warning(f"💓 пульс MiniMax: нет ответа {time.monotonic() - started:.1f} с, {type(exc).__name__}: {exc}")
        return
    spent = time.monotonic() - started
    if spent > SLOW_BEAT_S:
        log.info(f"💓 пульс MiniMax {spent:.1f} с: туннель площадки занят, первый звук опоздает на столько же")

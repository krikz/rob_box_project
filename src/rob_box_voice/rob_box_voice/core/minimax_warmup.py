"""Прогрев MiniMax при старте ``tts_node`` (#5749).

Первая фраза после старта трижды из четырёх не укладывалась в срок первого звука (13.12 19:19, 14.12 11:37,
15.12 07:55 UTC), хотя у обычных реплик таких отказов 3-4 %. Первая реплика платит за всё холодное разом: провайдер
создаётся лениво вместе с HTTP-клиентом и TLS-контекстом, вечный TTS-loop - при первом синтезе, первый запрос тянет
ленивые импорты httpx и впервые идёт по пути до ``api.minimax.io`` (DNS, шлюз площадки, TLS). Всё это - внутри срока
первого звука, и MiniMax на 30 с помечается мёртвым, а первые фразы звучат голосом Яндекса.

Прогрев сразу после старта узла ставит на тот же TTS-loop одну задачу: создать провайдера и отправить его же
клиентом лёгкий ``HEAD`` к API - без синтеза, без ключа в запросе и без денег. В журнал - сколько ушло на клиента и на
ответ. Провайдера по итогу прогрева не помечает и ``provider_state`` не трогает: неудачный прогрев - строка журнала,
а не повод уйти на Яндекс. Новых потоков нет: задача идёт на том же loop, что и поток синтеза (BLK-9).

Функции модуля, а не методы узла: ``TTSNode`` не растёт (class_budget, ADR-0145).
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import time
from typing import Any, Callable, Optional

#: Сколько ждать ответа API при прогреве, с: дольше - уже не «холодный путь», а эпизод сети (замер #5749).
PROBE_TIMEOUT_S = 8.0


def wanted(node: Any) -> bool:
    """Прогрев нужен, когда MiniMax - первый в цепочке и ключ задан (без ключа провайдер не создаётся)."""
    chain = list(getattr(node, "provider_chain", None) or [])
    return bool(chain) and chain[0] == "minimax" and bool(getattr(node, "minimax_api_key", ""))


def start_minimax_warmup(
    node: Any, loop_factory: Optional[Callable[[], asyncio.AbstractEventLoop]] = None
) -> Optional[concurrent.futures.Future]:
    """Поставить прогрев на вечный TTS-loop и не ждать его; не нужен - ``None``."""
    if not wanted(node):
        return None
    if loop_factory is None:
        from rob_box_voice.tts_node import _ensure_tts_loop as loop_factory  # noqa: PLC0415 - tts_node импортирует нас
    return asyncio.run_coroutine_threadsafe(warm_minimax(node), loop_factory())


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

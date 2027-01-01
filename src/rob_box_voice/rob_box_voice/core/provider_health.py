"""Состояния провайдеров TTS и STT для ``/voice/providers/state`` (ADR-0150 §8, PR-4 ч.2, #3693).

Функции без ROS, узлы отдают себя как duck-тип: ``tts_node`` - ``provider_chain``, ``_provider_is_dead``,
``_provider_dead_class``; ``stt_node`` - ``provider_chain``, ``_provider_dead_cache``. Класс отказа - не подстрока
ответа вендора, а тип исключения адаптера (``rob_box_llm.errors``, ``stt_fallback``).
"""

from __future__ import annotations

import time
from typing import Any, List, Tuple

from rob_box_dialog.degrade import ProviderState
from rob_box_llm.errors import TTSAuthError, TTSConnectionError, TTSRateLimitError, TTSTimeoutError
from rob_box_llm.minimax_limits import is_plan_rate_limit
from rob_box_voice.core.own_stt import active_chain
from rob_box_voice.stt_fallback import provider_health_class

#: Признаки пустого счёта/плана в тексте TTS-отказа (402 / 2056 / QUOTA_HINTS).
#: HTTP 429 без них — лимит частоты, не «кончились деньги» (#4694). Числа не меняем.
_TTS_QUOTA_HINTS: tuple[str, ...] = (
    "402",
    "2056",
    "1008",
    "token plan",
    "usage limit",
    "insufficient balance",
)


#: Слова пустого плана в отказе, который адаптер назвал отказом ключа (#5800). MiniMax отвечает на исчерпанный
#: тариф кодом 2056 с текстом «Token Plan usage limit reached: Upgrade your Token Plan or purchase Credits…», и
#: адаптер по слову «token» относит его к ``TTSAuthError`` (журнал робота 11.12.2026 19:37Z). Ключ при этом годен -
#: кончились деньги. Только слова, без чисел: в теле настоящего отказа ключа числа встречаются сами по себе.
_TTS_PLAN_HINTS: tuple[str, ...] = ("token plan", "usage limit", "insufficient balance")


def tts_failure_class(error: BaseException, permanent: bool) -> str:
    """Класс отказа синтеза: quota (баланс/план) / auth / network / timeout / down.

    ``TTSRateLimitError`` сам по себе не «кончились деньги»: HTTP 429 без признака
    пустого счёта → ``degraded`` (нет ключа rate-limit в phrases, не ``provider.exhausted.quota``).
    402 / 2056 / QUOTA_HINTS в тексте → ``quota`` (#4694). ``TTSAuthError`` со словами пустого плана
    (:data:`_TTS_PLAN_HINTS`) - тоже ``quota``, а не «ключ не подходит» (#5800). Лимит частоты той же подписки
    (2062, «Token Plan rate limit reached») - ``degraded``: деньги есть, вслух о них ни слова.

    ``permanent`` - решение ``_mark_provider_dead`` (ключ, права на папку Yandex): долгий TTL = ключ не подошёл.
    """
    text = str(error).lower()
    if isinstance(error, TTSRateLimitError):
        empty = not is_plan_rate_limit(text) and any(hint in text for hint in _TTS_QUOTA_HINTS)
        return "quota" if empty else "degraded"
    if isinstance(error, TTSAuthError) and any(hint in text for hint in _TTS_PLAN_HINTS):
        return "quota"
    if isinstance(error, TTSAuthError) or permanent:
        return "auth"
    if isinstance(error, TTSConnectionError):
        return "network"
    if isinstance(error, (TTSTimeoutError, TimeoutError)):  # встроенный - первый кусок не дождались (tts_pieces)
        return "timeout"
    return "down"


#: Временные отказы: срок вышел, сети нет. Первый такой отказ подряд человеку не объявляется (#5749).
_BRIEF_CLASSES: tuple[str, ...] = ("timeout", "network")


def record_tts_death(node: Any, name: str, error: BaseException, permanent: bool) -> None:
    """Запомнить класс и время отказа (читает :func:`tts_provider_states`).

    Первый подряд временный отказ записывается как ``degraded``: провайдер отдыхает короткий срок, реплику говорит
    запасной, вслух об этом ничего не звучит (``rob_box_dialog.degrade.phrase_on_change`` молчит о ``degraded``).
    Повторился подряд - класс настоящий, и робот объявляет смену. Робот, 07-14.12.2026: 21 таймаут первого звука
    MiniMax за неделю, после каждого провайдер возвращался сам; объявление «У minimax (озвучка) ошибка.
    Переключаюсь на yandex.» звучало после одиночного сбоя и сообщало то, с чем человеку нечего делать (#5749).
    """
    health = tts_failure_class(error, permanent)
    if health in _BRIEF_CLASSES and _first_in_a_row(node, name):
        health = "degraded"
    node.__dict__.setdefault("_provider_dead_class", {})[name] = (health, time.time())


def _first_in_a_row(node: Any, name: str) -> bool:
    """Отказ - первый подряд: счётчик лестницы сроков отдыха узла (``_provider_transient_streak``, 30 → 120 → 300 с)
    после него равен единице. Успешный синтез счётчик сбрасывает."""
    return int((getattr(node, "_provider_transient_streak", None) or {}).get(name, 0)) <= 1


def tts_provider_states(node: Any) -> List[ProviderState]:
    """Все провайдеры цепочки TTS: мёртвые - с классом отказа, остальные ``ok``."""
    classes = getattr(node, "_provider_dead_class", {})
    out: List[ProviderState] = []
    for name in getattr(node, "provider_chain", ()):
        if not node._provider_is_dead(name):  # noqa: SLF001 - узел сам владеет кэшем мёртвых
            out.append(ProviderState(name, "tts", "ok"))
            continue
        cls: Tuple[str, float] = classes.get(name) or (_shared_class(node, name), 0.0)
        out.append(ProviderState(name, "tts", cls[0], cls[1]))
    return out


def _shared_class(node: Any, name: str) -> str:
    """Отказ увидела LLM-сторона (общий тариф MiniMax, issue #2702): класс - из общего health-кэша."""
    shared = getattr(node, "_shared_health_cache", None)
    return shared.get(name).health_class if shared is not None else "down"


def stt_provider_states(node: Any) -> List[ProviderState]:
    """Все провайдеры цепочки STT: класс - ``stt_fallback.provider_health_class``.

    Кэш «мёртвых» (``ProviderDeadCache.health_class``) плюс сторож зависаний узла (``_hang_guard``): провайдер,
    чей брошенный вызов ещё не вернулся, - не ``ok``, даже когда TTL его отметки истёк (ревью PR #4140, #4135).
    """
    cache = getattr(node, "_provider_dead_cache", None)
    if cache is None:
        return []
    guard = getattr(node, "_hang_guard", None)
    return [
        ProviderState(name, "stt", provider_health_class(name, cache, guard))
        for name in active_chain(node, getattr(node, "provider_chain", ()))
    ]

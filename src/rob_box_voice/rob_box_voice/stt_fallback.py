#!/usr/bin/env python3
"""
stt_fallback — Pure-Python логика STT-fallback (issue #979).

Этот модуль НЕ импортирует rclpy/vosk/grpc — только stdlib. Это позволяет
тестировать retry/timeout/short-phrase/metric-логику без ROS2 окружения
(см. ``test/unit/stt/test_stt_fallback.py``).

Контекст issue #979
-------------------
Раньше после TTS-фразы STT падал на Vosk fallback через 1.4 секунды,
потому что Yandex STT не успевал ответить. Vosk 0.42 (small-ru-0.22)
возвращал мусор ("а а а") вместо русских фраз, и робот молчал на
"расскажи ещё раз сразу".

Что фиксим
-----------
1. ``select_recognition`` — обёрнутый Yandex-вызов с
   ``timeout_s`` (по умолчанию 5.0s, было ~1.3s) и ровно одним retry
   перед тем как упасть на Vosk.
2. ``is_short_phrase`` — единое правило отклонения коротких фраз
   (>= min_chars символов; по умолчанию 3). VOSK-мусор обычно 1-2 chars.
3. ``STTAttempt``/``FallbackReason`` — типизированный результат для
   метрики в логе. Метрика: ``stt_attempt{provider,reason,latency_ms}``.
4. ``summarize_attempts`` — превращает список попыток в строку
   ``"yandex:timeout(4200ms)->vosk:low_confidence(180ms)"`` для логов.

Параметры настраиваются через ROS2 params в ``stt_node.py`` или
напрямую через kwargs в тестах.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, replace
from typing import (
    Any,
    Callable,
    List,
    Literal,
    Mapping,
    Optional,
    Protocol,
    Sequence,
)

from .stt_hang_guard import HangGuard, Watched

# Тонкая типизация для метрик/логирования. Эти значения попадают
# в логи оператора и должны быть стабильными (Prometheus/dashboard парсинг).
FallbackReason = Literal[
    "ok",  # распознали успешно
    "timeout",  # превышен timeout_s у Yandex
    "empty",  # провайдер вернул None/пустую строку
    "error",  # исключение/grpc.RpcError
    "low_confidence",  # слишком короткий результат (< min_chars)
    "rejected_short",  # итоговое отклонение — слишком короткая итоговая фраза
    "no_provider",  # нет ни одного доступного провайдера
    "dead",  # провайдер в кэше «мёртвых» (квота/ключ/сеть), пропущен
    "budget_exceeded",  # общий бюджет фразы исчерпан, провайдер пропущен
    "hung",  # прошлая попытка провайдера брошена сторожем и ещё не вернулась — не зовём (#4135)
]

# Минимальная разумная длина итоговой фразы. Vosk 0.42 возвращает
# "а", "а а" для эха — это мусор, а не команда. 3 символа достаточно
# чтобы отсечь "а"/"да"/"ага"/"э" и при этом принять "да"/"нет"/"стоп".
DEFAULT_MIN_TEXT_CHARS = 3

# Таймаут одного вызова Yandex STT (был 1.3s в старом коде, спрятанный
# внутри grpc-запроса). 5.0s → 12.0s (issue #1477) — фразы 4-6 секунд с
# pre-roll и активным TTS/музыкой (issue 989) могут выходить за 5с gRPC
# deadline в Yandex v3 REAL_TIME + speech_analysis. 12с — буфер для
# длинных фраз и медленного EOU (patient=2000ms). Лимит выбран
# эмпирически: probe на 10.1.1.21 показывает 800-1300ms на нормальных
# фразах и ~480ms на FULL_DATA.
DEFAULT_YANDEX_TIMEOUT_S = 12.0

# Количество retry-повторов на Yandex перед падением на Vosk.
# 1 — спецификация issue #979: "один retry перед падением на Vosk".
DEFAULT_YANDEX_MAX_RETRIES = 1

# Backoff между retry (множитель экспоненциальный, секунды).
# Issue #979: «попробовать ещё раз через 1с (single retry)».
DEFAULT_RETRY_BACKOFF_S = 1.0

# TTL кэша «мёртвых» провайдеров для НЕвосстановимых отказов — кончилась
# квота (402/429) или протух ключ (401/403). Такое не «рассосётся» за
# секунды, поэтому провайдер выпадает из цепочки на 5 минут. Значение
# совпадает с TTS (``tts_node.provider_dead_ttl_s``) и LLM
# (``rob_box_harness.health.DEFAULT_HEALTH_TTL_S``) — один класс проблемы,
# один порядок величины.
DEFAULT_DEAD_TTL_S = 300.0

# TTL для транзиентных отказов (сеть, 5xx, таймаут). Короткий: сеть могла
# моргнуть, наказывать провайдера на 5 минут за один DEADLINE_EXCEEDED —
# перебор. Совпадает с ``tts_node.provider_dead_ttl_transient_s``.
DEFAULT_DEAD_TTL_TRANSIENT_S = 30.0

# Issue #2924 — средняя ступень лестницы ТРАНЗИЕНТНЫХ отказов (сеть/таймаут),
# как у TTS (``tts_node._transient_ttl_for_streak``, issue #2702): 1-й отказ
# подряд → ``transient_ttl_s`` (30с), 2-й → 120с, 3-й и далее → ``ttl_s``
# (300с). Живой лог 23.09: Yandex STT 16 минут подряд стоял до дедлайна,
# плоские 30с истекали между фразами (фразы идут раз в ~65с) — и каждая
# фраза заново платила таймаут.
DEFAULT_DEAD_TTL_TRANSIENT_MID_S = 120.0

# Issue #2767 — лестница эскалации для ПОВТОРНЫХ permanent-отказов
# (auth/quota) одного провайдера, аналог ``tts_node._transient_ttl_for_streak``
# (PR #2712/#2721), но по другой оси: там эскалируют транзиентные отказы,
# здесь — постоянные. Живой пример 23.09: Yandex STT падает с
# PERMISSION_DENIED (нет прав на папку в IAM) КАЖДЫЙ раз, когда TTL
# истекает — 300с не «лечит» проблему с правами, и нода честно платит
# 0ms (dead-skip, дёшево) но тратит cycle на probe каждые 5 минут. Лестница
# 1x → 3x → 6x base (300 → 900 → 1800с) резко снижает частоту повторных
# проверок мёртвого-по-факту провайдера, не отменяя автоматическое
# воскрешение (провайдер оживает сразу на первом успехе — mark_alive).
DEFAULT_DEAD_TTL_PERMANENT_LADDER = (1.0, 3.0, 6.0)

# Issue #2767 — общий бюджет времени на всю цепочку одной фразы. Живой
# инцидент 23.09: 7 из 8 фраз отклонены, ~9-10с каждая, потому что empty
# ретраился (см. DEFAULT_DEAD_TTL_PERMANENT_LADDER) и Yandex гонялся
# заново на protuхшем auth. С фиксом п.1-2 обычный проход укладывается в
# minimax(~4с, 1 попытка) + yandex(до 12с DEFAULT_YANDEX_TIMEOUT_S, если
# ещё не в dead_cache) + vosk(~1.5-2с локально) ≈ 18с — это ожидаемый
# ХУДШИЙ однопроходный сценарий (холодный старт, ни один провайдер ещё не
# в кэше). 20с — потолок с небольшим запасом: не режет ни один нормальный
# проход, но обрывает АНОМАЛЬНЫЕ повторы (например, несколько transient
# retry подряд у нескольких облаков), не давая цепочке уйти за 30+ секунд
# как в issue. Бюджет НЕ прерывает уже запущенный вызов (см. ``_measure``)
# и ВСЕГДА даёт шанс последнему провайдеру в цепочке (обычно Vosk —
# дешёвый офлайн-фолбэк, который нельзя резать бюджетом, иначе фраза
# останется вовсе без текста).
DEFAULT_MAX_TOTAL_BUDGET_S = 20.0

# Issue #4135 — запас сторожа попытки поверх ``timeout_s`` провайдера. gRPC-дедлайн Yandex срабатывает ровно на
# ``timeout_s``; запас даёт ему всплыть своей ошибкой (с пересозданием канала, #2924). Вызов, не вернувшийся и за
# ``timeout_s`` + запас, брошен (:class:`HangGuard`): 28.10 07:08 UTC попытка Yandex повисла в ``close()`` канала
# навсегда, и цепочка 5 минут не получала управления. Ответ позже ``timeout_s`` и раньше отбрасывался как
# ``timeout`` (см. :func:`_measure`) — запас меняет только то, КОГДА цепочка идёт дальше, а не ЧТО принимается.
DEFAULT_HANG_GRACE_S = 2.0

# Ревью PR #4140 (#4135, п.1 и п.6). Предел сторожа — не ``timeout_s`` + плоский запас для всех, а ПОЛИТИКА провайдера
# (:attr:`ProviderPolicy.hang_limit_s`): сколько один его вызов идёт в худшем случае по СВОИМ таймаутам + запас.
# Живые логи: minimax:timeout 7.4-13.2 с, minimax:error 10-20 с (его HTTP-таймауты по стадиям, а не ``timeout_s``) -
# сторож на 5+2 с называл их «завис», превращал ``down`` в ``timeout`` и терял поздний отказ по квоте. Yandex делает в
# одном вызове до двух фаз (REAL_TIME, затем FULL_DATA - ``stt_node._recognize_yandex``), каждая со своим дедлайном
# ``timeout_s``: два прохода до 2 × ``timeout_s``, а не один.
YANDEX_STT_PHASES = 2


def yandex_call_limit_s(timeout_s: float) -> float:
    """Худший случай одного вызова Yandex STT: ``YANDEX_STT_PHASES`` фаз по дедлайну ``timeout_s`` каждая."""
    return YANDEX_STT_PHASES * float(timeout_s)


# #6691 — срок Yandex растёт с длиной фразы. Loki 17–21.12.2026, 1480 фраз: ответ Yandex приходит через
# ~0,275 с на секунду звука + 0,32 с (остаток p99 1,7 с, максимум 2,7 с), пустой ответ — так же. С одним сроком 5 с
# на любую фразу длинные (до 15 с, предел фразы ``audio_node``) упирались в срок: максимум ok 5,03 с, 7 из 8
# таймаутов — на фразах от 4,8 с, и каждый таймаут выключал живой Yandex на 30–120 с (лестница кэша «мёртвых»).
# Срок на фразу — max(``yandex_timeout_s``, 0,45·d + 1,5): до ~7,8 с прежний, на 15 с — 8,25 с, выше худшего
# наблюдённого (0,275·15 + 0,32 + 2,7 ≈ 7,2 с).
YANDEX_TIMEOUT_PER_AUDIO_S = 0.45
YANDEX_TIMEOUT_MARGIN_S = 1.5

#: Звук фразы в цепочке — PCM int16 LE mono: байт на отсчёт и частота по умолчанию.
PCM_SAMPLE_BYTES = 2
DEFAULT_SAMPLE_RATE = 16000


def audio_timeout_s(timeout_s: float, audio_s: float, per_audio_s: float, margin_s: float) -> float:
    """Срок вызова на фразу длиной ``audio_s`` с: не меньше ``timeout_s`` и не меньше ``per_audio_s·audio_s + margin_s``.

    ``per_audio_s`` не больше нуля — срок от длины фразы не зависит (#6691).
    """
    if per_audio_s <= 0.0 or audio_s <= 0.0:
        return float(timeout_s)
    return max(float(timeout_s), per_audio_s * audio_s + margin_s)


def pcm_seconds(audio_bytes: bytes, sample_rate: int = DEFAULT_SAMPLE_RATE) -> float:
    """Длина фразы PCM int16 mono в секундах."""
    return len(audio_bytes) / PCM_SAMPLE_BYTES / max(int(sample_rate), 1)


def http_call_limit_s(timeout: Any) -> float:
    """Худший случай одного HTTP-вызова по его таймаутам: стадии идут друг за другом (ожидание соединения в пуле,
    connect, write, read). ``timeout`` - ``httpx.Timeout`` (или любой объект с этими полями); ``None`` у стадии - без
    предела, в сумму не входит."""
    stages = (getattr(timeout, name, None) for name in ("pool", "connect", "write", "read"))
    return sum(float(stage) for stage in stages if stage is not None)


class STTProvider(Protocol):
    """Минимальный интерфейс провайдера для select_recognition().

    Конкретные реализации (Yandex STT gRPC, Vosk) живут в stt_node.py и
    просто передаются как объекты с методом ``recognize(audio_bytes) -> str | None``.
    Провайдер ОБЯЗАН вернуть ``None`` или пустую строку, если не смог
    распознать (timeout/error маппятся нами в ``FallbackReason``).

    Необязательный метод ``prepare()`` вызывается один раз, когда очередь
    дошла до провайдера, и НЕ входит в ``timeout_s`` — там лениво грузится
    модель (Vosk, issue #2609), иначе первая фраза после отказа облака
    отбрасывалась по таймауту.
    """

    name: str

    def recognize(self, audio_bytes: bytes) -> Optional[str]:  # pragma: no cover
        ...


class STTTimeoutError(TimeoutError):
    """Провайдер превысил свой внутренний deadline.

    Поднимается адаптером (например, ``stt_node._recognize_yandex`` при
    gRPC ``DEADLINE_EXCEEDED``), чтобы ``select_recognition`` классифицировал
    попытку как ``timeout``, а не как ``error``.
    """


class STTDeadlineFinal(STTTimeoutError):
    """Дедлайн gRPC истёк, но сервер успел закрыть фразу (final + EOU) - ``text`` готов (#4175).

    Подкласс :class:`STTTimeoutError`: любой код, не знающий про него, видит обычный ``timeout``. Знает :func:`_measure`:
    попытка принимается как ``ok`` с пометкой :data:`NOTE_DEADLINE_FINAL`, а не отбрасывается по таймауту.
    """

    def __init__(self, text: str, message: str = "") -> None:
        super().__init__(message or f"deadline exceeded, but utterance closed by EOU: {text!r}")
        self.text = text


# Пометка попытки в ``[stt_attempt]``: ``ok`` получен по дедлайну из уже закрытой фразы (#4175).
NOTE_DEADLINE_FINAL = "deadline_final"

# Пометка попытки: ответ фолбека - короткая латиница на кириллический обрывок первого провайдера (#3737).
NOTE_SCRIPT_MISMATCH = "script_mismatch"

# Латинский ответ фолбека короче этого числа слов, если первый провайдер дал кириллицу того же звука, - угаданное
# междометие («Yeah.», «Yes.», «Thank you.»), а не английская фраза. Три слова и больше принимаются.
SCRIPT_MISMATCH_MAX_WORDS = 2


class STTHungError(STTTimeoutError):
    """Попытка не вернулась за предел сторожа своей политики (худший случай вызова + запас) — брошена (#4135).

    Подкласс :class:`STTTimeoutError`: для цепочки это тот же транзиентный ``timeout`` (короткий TTL кэша
    «мёртвых», фраза уходит следующему), отличие только в логе — вызов не вернулся вовсе.
    """


class STTAuthError(Exception):
    """Провайдер отказал по ключу: HTTP 401/403, gRPC UNAUTHENTICATED.

    Не транзиентная ошибка: пока ключ не заменят, каждый следующий вызов
    вернёт то же самое. ``select_recognition`` не ретраит такую попытку и
    помечает провайдера мёртвым на длинный TTL
    (:data:`DEFAULT_DEAD_TTL_S`).
    """


class STTQuotaError(Exception):
    """У провайдера кончились деньги/квота (план/баланс 2056, QUOTA_HINTS), не HTTP 429.

    HTTP 429 — лимит частоты (MiniMaxSTTRateLimitError): транзиентный отказ
    с коротким TTL, без фразы «кончились деньги» (#4694).

    Ровно тот случай, ради которого заведён кэш «мёртвых»: 21.09 у нас
    одновременно лежали MiniMax и Yandex (не пополнен баланс), и без
    кэша нода на КАЖДОЙ фразе честно ждала оба облака по таймауту,
    прежде чем дойти до Vosk. Длинный TTL (:data:`DEFAULT_DEAD_TTL_S`) —
    баланс не появляется за 30 секунд.
    """


def failure_class(error: Optional[str], exc: Optional[BaseException]) -> str:
    """Класс здоровья отказа для ``ProviderState`` (ADR-0150 §8): quota / auth / timeout / down."""
    if isinstance(exc, STTQuotaError):
        return "quota"
    if isinstance(exc, STTAuthError):
        return "auth"
    if isinstance(exc, STTTimeoutError) or (error or "").startswith("timeout"):
        return "timeout"
    return "down"


def is_permanent_failure(exc: Optional[BaseException]) -> bool:
    """True, если отказ не «рассосётся» сам (квота/ключ) — длинный TTL."""
    return isinstance(exc, (STTAuthError, STTQuotaError))


#: Класс здоровья провайдера, чей вызов сторож бросил и который ещё не вернулся (ревью PR #4140, #4135 п.3): тот же
#: ``timeout``, что у ``STTHungError`` (:func:`failure_class`).
HUNG_HEALTH_CLASS = "timeout"


def provider_unavailable(
    name: str, dead_cache: Optional["ProviderDeadCache"], guard: Optional[HangGuard]
) -> bool:
    """Провайдера сейчас не зовут: он в кэше «мёртвых» или его брошенный вызов ещё висит (цепочка пропускает такого,
    ``_skip_hung``). Висящий вызов не гаснет вместе с TTL кэша - состояние провайдера не врёт «жив» (#4135)."""
    if guard is not None and guard.hung_for_s(name) is not None:
        return True
    return dead_cache is not None and dead_cache.is_dead(name)


def effective_provider(
    chain: Sequence[str], dead_cache: Optional["ProviderDeadCache"], guard: Optional[HangGuard]
) -> Optional[str]:
    """Первый провайдер цепочки, которого она сейчас зовёт (:func:`provider_unavailable`); недоступны все -
    последний (глухой робот хуже медленного, ``_live_providers`` игнорирует кэш в этом случае). Пустая цепочка - ``None``."""
    for name in chain:
        if not provider_unavailable(name, dead_cache, guard):
            return name
    return chain[-1] if chain else None


def hung_providers(chain: Sequence[str], guard: Optional[HangGuard]) -> dict:
    """``{имя: секунд}`` провайдеров цепочки с висящим брошенным вызовом (для строки лога смены провайдера)."""
    hung = {name: guard.hung_for_s(name) for name in chain} if guard is not None else {}
    return {name: round(seconds, 1) for name, seconds in hung.items() if seconds is not None}


def provider_health_class(
    name: str, dead_cache: Optional["ProviderDeadCache"], guard: Optional[HangGuard]
) -> str:
    """Класс здоровья провайдера для ``/voice/providers/state``: висящий вызов - :data:`HUNG_HEALTH_CLASS` (он
    не шум и не ждёт N отказов на речи), иначе класс из кэша «мёртвых» (``ok``, пока тот чист)."""
    if guard is not None and guard.hung_for_s(name) is not None:
        return HUNG_HEALTH_CLASS
    return dead_cache.health_class(name) if dead_cache is not None else "ok"


@dataclass(frozen=True)
class ProviderPolicy:
    """Per-provider retry/timeout-бюджет для :func:`select_recognition`.

    До issue #2365 Phase 2 бюджет был ОДИН на всю цепочку: ``timeout_s``
    и ``max_retries`` в сигнатуре ``select_recognition``, причём retry
    доставались только ``providers[0]``. С тремя провайдерами это
    неверно: MiniMax укладывается в 5с, Yandex — в 12с (issue #1477),
    а Vosk офлайновый и таймаут ему не нужен вовсе.

    Attributes:
        timeout_s: soft-timeout одного вызова ``recognize()``.
        max_retries: сколько ПОВТОРОВ (0 = одна попытка).
        retry_backoff_s: пауза между повторами.
        hang_grace_s: запас сторожа поверх худшего случая вызова (#4135).
        call_limit_s: сколько один вызов ``recognize()`` идёт в худшем случае по СВОИМ таймаутам провайдера
            (стадии HTTP у MiniMax - :func:`http_call_limit_s`; две фазы Yandex - :func:`yandex_call_limit_s`).
            ``None`` - вызов один и укладывается в ``timeout_s`` (Vosk). Меньше ``timeout_s`` не бывает.
        timeout_per_audio_s: прибавка срока на секунду звука фразы (#6691); 0 - срок от длины не зависит.
        timeout_margin_s: запас к сроку по длине звука (#6691), см. :func:`audio_timeout_s`.
        accept_late: ответ, вернувшийся позже ``timeout_s``, - ответ, а не ``timeout`` (#6691). Для провайдера, у
            которого каждый проход сам ограничен сроком: у Yandex две фазы gRPC (REAL_TIME, затем FULL_DATA), каждая
            со своим дедлайном ``timeout_s``, и вернувшийся вызов уже уложился в них. Мягкий срок на весь вызов мерил
            обе фазы сроком одной: 4 из 12 «таймаутов» за 17–21.12 - готовый ответ за 5,08–5,46 с, выброшенный,
            после чего живой Yandex считался мёртвым и фразу слушал MiniMax.
    """

    timeout_s: float = DEFAULT_YANDEX_TIMEOUT_S
    max_retries: int = 0
    retry_backoff_s: float = DEFAULT_RETRY_BACKOFF_S
    hang_grace_s: float = DEFAULT_HANG_GRACE_S
    call_limit_s: Optional[float] = None
    timeout_per_audio_s: float = 0.0
    timeout_margin_s: float = 0.0
    accept_late: bool = False

    @property
    def hang_limit_s(self) -> float:
        """Предел сторожа попытки (#4135, ревью PR #4140): худший случай вызова этого провайдера + запас.

        Не вернулся и за него - «завис», брошен. Вернулся раньше - не «завис», как бы медленно ни шёл: поздний
        ответ - ``timeout`` (текст отброшен), поздняя ошибка - ``error`` со своим классом (квота/ключ не теряются).
        """
        return max(self.timeout_s, self.call_limit_s or 0.0) + max(0.0, self.hang_grace_s)

    def for_audio(self, audio_s: float) -> "ProviderPolicy":
        """Политика на фразу длиной ``audio_s`` с (#6691): срок - :func:`audio_timeout_s`, худший случай вызова
        (``call_limit_s``; у Yandex - две фазы по сроку) растёт в той же доле, с ним и предел сторожа. Срок не
        вырос - та же политика.
        """
        timeout = audio_timeout_s(self.timeout_s, audio_s, self.timeout_per_audio_s, self.timeout_margin_s)
        if timeout <= self.timeout_s or self.timeout_s <= 0.0:
            return self
        scale = timeout / self.timeout_s
        call_limit = None if self.call_limit_s is None else self.call_limit_s * scale
        return replace(self, timeout_s=timeout, call_limit_s=call_limit)


class ProviderDeadCache:
    """Кэш «мёртвых» STT-провайдеров с TTL.

    Прямой аналог того, что уже есть в двух других доменах:

    * TTS — ``tts_node._provider_dead_until`` / ``_mark_provider_dead``
      (issue #1083): квота MiniMax → провайдер пропускается 5 минут;
    * LLM — :class:`rob_box_harness.health.HealthCache` (issue #1082):
      ``unavailable`` провайдер не попадает в цепочку до истечения TTL.

    Зачем здесь. Без кэша цепочка ``minimax → yandex → vosk`` на мёртвых
    облаках стоит 5с (MiniMax timeout) + 12с×2 (Yandex timeout + retry)
    на КАЖДОЙ фразе, и только потом доходит до Vosk. С кэшем это
    случается один раз, дальше — сразу Vosk, пока TTL не истечёт и мы
    не проверим облака снова.

    Класс намеренно stdlib-only (как весь модуль) — тестируется без ROS.
    Потокобезопасность обеспечивается ``threading.Lock``: ``stt_node``
    зовёт распознавание из callback-потока, а persist — из таймера.
    """

    def __init__(
        self,
        *,
        ttl_s: float = DEFAULT_DEAD_TTL_S,
        transient_ttl_s: float = DEFAULT_DEAD_TTL_TRANSIENT_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._ttl_s = float(ttl_s)
        self._transient_ttl_s = float(transient_ttl_s)
        self._clock = clock
        self._lock = threading.Lock()
        self._dead_until: dict[str, float] = {}
        self._reason: dict[str, str] = {}
        self._health_class: dict[str, str] = {}
        # Issue #2767 — счётчик подряд-идущих PERMANENT-отказов (auth/quota)
        # на провайдера, для лестницы эскалации TTL.
        self._permanent_streak: dict[str, int] = {}
        # Issue #2924 — отдельный счётчик подряд-идущих ТРАНЗИЕНТНЫХ отказов
        # (сеть/таймаут): плоские 30с не спасали серию фраз от таймаута.
        self._transient_streak: dict[str, int] = {}
        # #3755: транзиентные отказы НА РЕЧИ (фразу приняли другие). Отказ на шуме сюда не попадает.
        self._speech_strikes: dict[str, int] = {}

    # -- запросы ---------------------------------------------------------

    def is_dead(self, provider: str) -> bool:
        """True, пока TTL провайдера не истёк."""
        with self._lock:
            return self._clock() < self._dead_until.get(provider, 0.0)

    def remaining_s(self, provider: str) -> float:
        """Сколько секунд провайдеру осталось «лежать» (для логов)."""
        with self._lock:
            return max(0.0, self._dead_until.get(provider, 0.0) - self._clock())

    def reason(self, provider: str) -> Optional[str]:
        """Почему провайдер помечен мёртвым (для логов/диагностики)."""
        with self._lock:
            return self._reason.get(provider)

    def health_class(self, provider: str) -> str:
        """Класс отказа для ``ProviderState``; ``ok``, пока провайдер не мёртв.

        ``quota``/``auth`` - сразу. Транзиентный (``timeout``/``down``) - лишь после
        ``STT_TRANSIENT_STRIKES_TO_DOWN`` отказов подряд на речи (#3755): иначе таймаут фолбека на шуме
        (фраза всё равно ``rejected``) озвучивался бы как «провайдер не отвечает». Пропуск провайдера в цепочке
        (``is_dead``) от этого не зависит - он по-прежнему экономит время.
        """
        from rob_box_dialog.knowledge import STT_TRANSIENT_STRIKES_TO_DOWN  # noqa: PLC0415 - единая таблица

        with self._lock:
            if self._clock() >= self._dead_until.get(provider, 0.0):
                return "ok"
            cls = self._health_class.get(provider, "down")
            if cls in ("quota", "auth") or self._speech_strikes.get(provider, 0) >= STT_TRANSIENT_STRIKES_TO_DOWN:
                return cls
            return "ok"

    def note_speech_failure(self, provider: str) -> None:
        """Провайдер отказал на фразе, которую приняли другие (то есть это была речь): +1 к счёту подряд."""
        with self._lock:
            self._speech_strikes[provider] = self._speech_strikes.get(provider, 0) + 1

    # -- мутации ---------------------------------------------------------

    def mark_alive(self, provider: str) -> None:
        """Провайдер ответил — снимаем отметку (квоту пополнили)."""
        with self._lock:
            self._dead_until.pop(provider, None)
            self._reason.pop(provider, None)
            self._health_class.pop(provider, None)
            self._permanent_streak.pop(provider, None)
            self._transient_streak.pop(provider, None)
            self._speech_strikes.pop(provider, None)

    def _transient_ttl_for_streak(self, provider: str) -> float:
        """TTL для ОЧЕРЕДНОГО подряд-идущего транзиентного отказа (issue #2924).

        1-й отказ → ``transient_ttl_s`` (30с), 2-й → 120с, 3-й и далее →
        ``ttl_s`` (300с) — та же лестница, что у TTS. Средняя ступень зажата
        между крайними, чтобы лестница оставалась монотонной при любой
        конфигурации. Сброс — на первом успехе (:meth:`mark_alive`).
        Вызывающая сторона (``_run_provider``) зовёт :meth:`mark_dead` ровно
        один раз на провайдера за фразу.
        """
        streak = self._transient_streak.get(provider, 0) + 1
        self._transient_streak[provider] = streak
        base = self._transient_ttl_s
        long_ttl = max(self._ttl_s, base)
        mid = min(max(DEFAULT_DEAD_TTL_TRANSIENT_MID_S, base), long_ttl)
        ladder = (base, mid, long_ttl)
        return ladder[min(streak, len(ladder)) - 1]

    def _permanent_ttl_for_streak(self, provider: str) -> float:
        """TTL для ОЧЕРЕДНОГО подряд-идущего permanent-отказа (issue #2767).

        1-й отказ → ``self._ttl_s`` (300с по умолчанию), 2-й → x3 (900с),
        3-й и далее → x6 (1800с). Сброс — на первом успехе
        (:meth:`mark_alive`). Считает КАЖДЫЙ вызов :meth:`mark_dead` с
        ``transient=False`` без явного ``ttl_s`` — вызывающая сторона
        (``_run_provider``) обязана звать это ровно один раз на отказ.
        """
        streak = self._permanent_streak.get(provider, 0) + 1
        self._permanent_streak[provider] = streak
        rung = DEFAULT_DEAD_TTL_PERMANENT_LADDER[
            min(streak, len(DEFAULT_DEAD_TTL_PERMANENT_LADDER)) - 1
        ]
        return self._ttl_s * rung

    def mark_dead(
        self,
        provider: str,
        reason: str,
        *,
        transient: bool = True,
        ttl_s: Optional[float] = None,
        health_class: str = "down",
        replaces_transient: bool = False,
    ) -> float:
        """Пометить провайдера мёртвым. Возвращает применённый TTL.

        ``replaces_transient`` - отметка поправляет прошлую транзиентную той же попытки (поздний отказ по
        квоте/ключу брошенного сторожем вызова, #4135): её шаг лестницы транзиентных отказов возвращается, иначе
        один отказ считался бы дважды (и транзиентным, и постоянным).

        ``transient=True`` (сеть/5xx/таймаут) → короткий TTL, эскалирующий
        при повторных подряд-идущих транзиентных отказах
        (:meth:`_transient_ttl_for_streak`, issue #2924);
        ``transient=False`` (квота/ключ) → длинный TTL, эскалирующий при
        повторных подряд-идущих permanent-отказах этого провайдера
        (:meth:`_permanent_ttl_for_streak`, issue #2767) — иначе Yandex с
        протухшим IAM-правом на папку простукивается заново каждые 300с
        бесконечно, хотя это не «рассосётся» само.

        Явный ``ttl_s`` (например, ручной override в тестах/диагностике)
        отключает и классификацию, и эскалацию — используется как есть.
        """
        with self._lock:
            if replaces_transient:
                self._transient_streak[provider] = max(0, self._transient_streak.get(provider, 0) - 1)
            if ttl_s is None:
                if transient:
                    ttl_s = self._transient_ttl_for_streak(provider)
                else:
                    ttl_s = self._permanent_ttl_for_streak(provider)
            self._dead_until[provider] = self._clock() + float(ttl_s)
            self._reason[provider] = str(reason)[:300]
            self._health_class[provider] = health_class
        return float(ttl_s)

    # -- персистентность (wall-clock, как в tts_node) ---------------------

    def snapshot_wall(self, now_wall: Optional[float] = None) -> dict:
        """Живые записи в wall-clock — для записи в JSON-файл.

        Формат совпадает с ``tts_node._persist_provider_state``
        (``dead_providers: {name: epoch_ts}``), чтобы объединение кэшей
        STT/TTS/LLM (issue #2702) свелось к смене пути, а не формата.
        """
        now_wall = time.time() if now_wall is None else now_wall
        out: dict = {}
        with self._lock:
            now_mono = self._clock()
            for provider, until_mono in self._dead_until.items():
                remaining = until_mono - now_mono
                if remaining > 0:
                    out[provider] = now_wall + remaining
        return out

    def restore_wall(
        self,
        dead: Mapping[str, object],
        *,
        now_wall: Optional[float] = None,
    ) -> list:
        """Восстановить кэш из wall-clock снимка. Возвращает имена живых записей.

        Просроченные записи игнорируются — провайдер получает шанс «ожить»
        (та же логика, что в ``tts_node._load_persisted_provider_state``).
        """
        now_wall = time.time() if now_wall is None else now_wall
        restored: list = []
        for provider, until_ts in dead.items():
            try:
                until = float(until_ts)  # type: ignore[arg-type]
            except (TypeError, ValueError):
                continue
            if until <= now_wall:
                continue
            with self._lock:
                self._dead_until[str(provider)] = self._clock() + (until - now_wall)
            restored.append(str(provider))
        return restored


@dataclass
class STTAttempt:
    """Одна попытка распознавания — для метрик/логирования."""

    provider: str
    reason: FallbackReason
    latency_ms: int
    text: Optional[str] = None
    error: Optional[str] = None
    attempt_index: int = 0  # 0..max_retries
    hung: bool = False  # #4135: вызов не вернулся (брошен сторожем) или пропущен, пока висит прошлый
    note: Optional[str] = None  # #4175: пометка к ok (NOTE_DEADLINE_FINAL) - в [stt_attempt] и метрике

    @property
    def ok(self) -> bool:
        return self.reason == "ok" and bool(self.text)

    def to_log_dict(self) -> dict:
        """Словарь для structured-logging (ключи стабильны)."""
        out = {
            "provider": self.provider,
            "reason": self.reason,
            "latency_ms": self.latency_ms,
            "attempt": self.attempt_index,
        }
        if self.text is not None:
            out["text"] = self.text
        if self.error is not None:
            out["error"] = self.error
        if self.note is not None:
            out["note"] = self.note
        return out


def is_short_phrase(text: Optional[str], min_chars: int = DEFAULT_MIN_TEXT_CHARS) -> bool:
    """Фраза непригодна как реплика человека - отклонить («не расслышал»). Единый гейт для ВСЕХ провайдеров.

    1. Короткая: ``min_chars`` считается по буквам и цифрам, а не по длине строки. Пунктуацию добавляет сам
       провайдер (MiniMax возвращает «Да.» на «да»): с ней двухбуквенный мусор проходил порог 3 (#3724). Ответы
       из ``knowledge.SHORT_ANSWERS`` («да», «нет», «ага», «ок»...) порог не касается - робот сам задаёт вопросы
       да/нет, и на develop голое «да» отклонялось (2 символа < 3), проходило лишь «Да.» из-за точки.
    2. Не по-русски: больше 10% букв вне кириллицы и латиницы (иероглифы, деванагари) - мусор распознавания, а
       не речь (MiniMax на односложный звук вернул «係啊。», и stt_node отдал его личности, #3724).

    Принимаем None как короткую фразу.
    """
    return short_phrase_reason(text, min_chars) is not None


def short_phrase_reason(text: Optional[str], min_chars: int = DEFAULT_MIN_TEXT_CHARS) -> Optional[str]:
    """Почему :func:`is_short_phrase` отверг текст: ``empty`` / ``foreign`` / ``filler`` / ``short``; иначе ``None``.

    Одна таблица с гейтом принятия (ADR-0148): переспрос отличает обрывок реплики (``short``) от шума,
    не заводя второй подсчёт букв.

    Короткий текст латиницей без единой кириллической буквы - ``foreign``, а не ``short`` (#5742): обрывок русской
    реплики пишется кириллицей («не», «ро»), а «Go.» или «Hm» у распознавателя русской речи - догадка на звук без слов.
    Робот, 14.12.2026: Яндекс речи в сегменте не нашёл, фолбек вернул «Go.», и робот сказал «Не расслышал, скажи ещё
    раз» людям, которые говорили не с ним. Число («42») остаётся ``short``: это распознанная речь.
    """
    if text is None:
        return "empty"
    from rob_box_dialog.knowledge import SHORT_ANSWERS  # noqa: PLC0415 - единственная таблица ответов да/нет
    from .tts_text_guard import analyze  # noqa: PLC0415 - модуль чистый, ленивый импорт не тянет граф

    report = analyze(text)
    if report.total_letters and report.ratio > 0.10:
        return "foreign"
    normalized = " ".join("".join(ch for ch in text.lower() if ch.isalnum() or ch.isspace()).split())
    if normalized in SHORT_ANSWERS:
        return None
    letters = normalized.replace(" ", "")
    if letters and len(set(letters)) == 1:  # «э», «ммм», «ааа» - междометия, не речь
        return "filler"
    if len(letters) < min_chars:
        return "foreign" if _latin_only(text) else "short"
    return None


def _latin_only(text: str) -> bool:
    """Буквы в тексте есть, и все они латинские: кириллицы нет ни одной."""
    return _has_script(text, _is_latin) and not _has_script(text, _is_cyrillic)


def _has_script(text: str, letter_range: Callable[[str], bool]) -> bool:
    return any(letter_range(ch) for ch in text if ch.isalpha())


def _is_cyrillic(ch: str) -> bool:
    return "Ѐ" <= ch <= "ӿ"


def _is_latin(ch: str) -> bool:
    return ch.isascii() or "À" <= ch <= "ɏ"


def is_latin_guess_on_cyrillic_noise(text: Optional[str], earlier_texts: Sequence[str]) -> bool:
    """Ответ фолбека - короткая латиница на звук, который первый провайдер расслышал кириллицей (#3737).

    Живой кейс 21.10: ``yandex:low_confidence('э') -> minimax:ok('Yeah.')``. Язык MiniMax уже ``ru``, но на
    односложный звук без речи он всё равно угадывает английское слово; письменность гейта фразы
    (:func:`is_short_phrase`) латиницу разрешает, и «Yeah.» уходило личности как реплика. Признак угадывания: у
    предыдущей отклонённой попытки того же сегмента (``earlier_texts``) есть кириллица, а в ответе её нет и
    слов не больше :data:`SCRIPT_MISMATCH_MAX_WORDS`. Английская фраза от человека не задевается: Yandex
    ru-RU даёт на неё кириллицу достаточной длины и принимает сам (фолбек не зовётся), а длинная латиница
    фолбека (3+ слов) проходит.
    """
    if not text or not _has_script(text, _is_latin) or _has_script(text, _is_cyrillic):
        return False
    if not any(_has_script(earlier, _is_cyrillic) for earlier in earlier_texts):
        return False
    return len(text.split()) <= SCRIPT_MISMATCH_MAX_WORDS


def _screen_fallback_text(
    reason: FallbackReason, text: Optional[str], attempts: Sequence[STTAttempt]
) -> tuple[FallbackReason, Optional[str]]:
    """``ok`` от фолбека, угадавшего латиницу на кириллический обрыв, становится ``low_confidence`` + пометка."""
    if reason != "ok":
        return reason, None
    earlier = [a.text for a in attempts if a.reason == "low_confidence" and a.text]
    if is_latin_guess_on_cyrillic_noise(text, earlier):
        return "low_confidence", NOTE_SCRIPT_MISMATCH
    return reason, None


def _measure(
    call: Callable[[], Optional[str]],
    timeout_s: float,
    *,
    guard: HangGuard,
    name: str,
    limit_s: Optional[float] = None,
    on_late: Optional[Callable[[Watched], None]] = None,
    accept_late: bool = False,
) -> tuple[Optional[str], int, Optional[str], Optional[BaseException]]:
    """Запустить ``call`` под сторожем: soft-timeout ``timeout_s`` и жёсткий предел ``limit_s``.

    ``limit_s`` - предел сторожа из политики провайдера (:attr:`ProviderPolicy.hang_limit_s`); не задан -
    ``timeout_s`` + :data:`DEFAULT_HANG_GRACE_S`. ``on_late`` получает исход брошенного вызова, если он всё-таки
    вернулся (:meth:`HangGuard.run`).

    Возвращает ``(text, latency_ms, error_message, exc)``. ``exc`` нужен
    вызывающему, чтобы отличить «кончилась квота» (:class:`STTQuotaError`,
    длинный TTL в :class:`ProviderDeadCache`) от «моргнула сеть» (короткий
    TTL) — по одной только строке ошибки это решать нельзя.

    Вызов идёт в потоке сторожа (:meth:`HangGuard.run`). Вернулся позже ``timeout_s`` — ``timeout`` (текст
    отброшен, как и до #4135). Не вернулся и за ``limit_s`` — брошен: :class:`STTHungError`,
    тот же ``timeout`` для цепочки, фраза уходит следующему провайдеру. Сам вызов не отменяется (gRPC
    streaming Yandex v3 не отменить посреди стрима) — он досиживает в фоне, его никто не ждёт (#4135:
    28.10 вызов Yandex висел в ``close()`` канала, и без сторожа цепочка стояла 5 минут).
    """
    started = time.monotonic()
    if limit_s is None:
        limit_s = timeout_s + DEFAULT_HANG_GRACE_S
    watched = guard.run(name, call, limit_s, on_late=on_late)
    elapsed_ms = int((time.monotonic() - started) * 1000)
    if watched.hung:
        return None, elapsed_ms, f"timeout>{timeout_s}s hung: не вернулся за {limit_s:.1f}s", STTHungError(name)
    if isinstance(watched.exc, STTDeadlineFinal):
        # #4175: стрим не закрылся до дедлайна, но фразу сервер закрыл (final + EOU) - принимаем, не отбрасываем
        # по ``elapsed_ms > timeout_s`` ниже: дедлайн gRPC срабатывает ровно на ``timeout_s``.
        return watched.exc.text, elapsed_ms, None, watched.exc
    if isinstance(watched.exc, STTTimeoutError):
        # Провайдер сам сообщил о превышении deadline (gRPC DEADLINE_EXCEEDED).
        return None, elapsed_ms, f"timeout>{timeout_s}s", watched.exc
    if watched.exc is not None:
        return None, elapsed_ms, repr(watched.exc)[:200], watched.exc
    if elapsed_ms > timeout_s * 1000 and not accept_late:
        # Возможно вернулся какой-то текст, но поздно — фиксируем timeout. Кроме провайдера, чьи проходы сами
        # ограничены сроком (``ProviderPolicy.accept_late``, #6691): вернулся - значит уложился.
        return None, elapsed_ms, f"timeout>{timeout_s}s", None
    return watched.value, elapsed_ms, None, None


def _prepare_provider(provider: STTProvider) -> None:
    """Вызвать необязательный ``provider.prepare()`` вне soft-timeout."""
    prepare = getattr(provider, "prepare", None)
    if not callable(prepare):
        return
    try:
        prepare()
    except Exception:  # recognize() сам решит, что делать
        logging.getLogger(__name__).warning("STT provider %s: prepare() failed", provider.name, exc_info=True)


def _classify_attempt(
    text: Optional[str],
    error: Optional[str],
    min_text_chars: int,
) -> tuple[FallbackReason, Optional[str]]:
    """Причина попытки + нормализованный текст.

    Вынесено из ``select_recognition`` (issue #2365 Phase 2): с тремя
    провайдерами и кэшем «мёртвых» функция вылезала за CC-бюджет
    ADR-0021 (limit 15).
    """
    if error is not None and error.startswith("timeout>"):
        return "timeout", None
    if error is not None:
        return "error", None
    if text is None or not text.strip():
        # Провайдер вернул пустоту — это отдельная причина (не
        # low_confidence, который означает «распознали, но слишком
        # коротко»). Vosk 0.42 для эха возвращает "а" — это
        # low_confidence, а не empty.
        return "empty", text
    if is_short_phrase(text, min_chars=min_text_chars):
        # text оставляем как есть для лога, но он слишком короткий.
        return "low_confidence", text
    return "ok", text


def _policy_for(
    provider: STTProvider,
    index: int,
    policies: Optional[Mapping[str, ProviderPolicy]],
    timeout_s: float,
    max_retries: int,
    retry_backoff_s: float,
) -> ProviderPolicy:
    """Бюджет для провайдера: из ``policies`` или legacy-правило.

    Legacy-правило (до issue #2365 Phase 2, сохраняется когда ``policies``
    не передан): общий ``timeout_s`` на всех, retry — только первому
    в цепочке. Явная политика перебивает его целиком.
    """
    if policies is not None:
        policy = policies.get(provider.name)
        if policy is not None:
            return policy
    return ProviderPolicy(
        timeout_s=timeout_s,
        max_retries=max_retries if index == 0 else 0,
        retry_backoff_s=retry_backoff_s,
    )


def _live_providers(
    providers: Sequence[STTProvider],
    dead_cache: Optional[ProviderDeadCache],
    attempts: List[STTAttempt],
) -> Sequence[STTProvider]:
    """Отбросить провайдеров из кэша «мёртвых».

    Пропуск логируется отдельной попыткой ``reason="dead"`` — оператор
    в ``stt_attempt`` видит, ПОЧЕМУ фраза ушла сразу в Vosk, а не
    гадает, куда делся MiniMax.

    Если мёртвыми оказались ВСЕ — кэш игнорируется: глухой робот хуже
    медленного, пусть лучше честно сходит в облако.
    """
    if dead_cache is None:
        return providers
    live = [p for p in providers if not dead_cache.is_dead(p.name)]
    if not live:
        return providers
    for provider in providers:
        if provider not in live:
            attempts.append(
                STTAttempt(
                    provider=provider.name,
                    reason="dead",
                    latency_ms=0,
                    error=(
                        f"dead {dead_cache.remaining_s(provider.name):.0f}s more: "
                        f"{dead_cache.reason(provider.name)}"
                    ),
                )
            )
    return live


def _run_provider(
    provider: STTProvider,
    audio_bytes: bytes,
    policy: ProviderPolicy,
    min_text_chars: int,
    attempts: List[STTAttempt],
    dead_cache: Optional[ProviderDeadCache],
    *,
    guard: HangGuard,
    deadline: Optional[float] = None,
    clock: Callable[[], float] = time.monotonic,
) -> Optional[str]:
    """Отработать одного провайдера с его retry-бюджетом.

    Возвращает текст при ``reason == "ok"``, иначе ``None`` (цепочка
    идёт дальше). Побочно наполняет ``attempts`` и обновляет
    ``dead_cache``.

    Retry (``policy.max_retries``) применяется ТОЛЬКО к транзиентному
    ``error`` (моргнула сеть). ``timeout`` не повторяется (issue #2924):
    он уже съел весь бюджет провайдера, второй заход удваивает цену
    фразы. Отметка «мёртв» — одна на провайдера за фразу (``_mark_failed``).
    Issue #2767: повтор на ``empty`` тоже убран. До фикса повтор
    случался и на ``empty``: живой лог 23.09 показывал
    ``minimax:empty(3641ms)->minimax:empty(3866ms)`` — «пусто» это не
    сбой сети, которому может помочь секунда ожидания и второй заход,
    это провайдер честно не услышал речь в тех же байтах. Повтор на
    тех же байтах гарантированно даст тот же ``empty`` — чистая трата
    ~3.6с на фразу. ``low_confidence`` по той же причине не ретраится.

    ``deadline`` (issue #2767 п.3, общий бюджет фразы) останавливает
    RETRY этого провайдера, если бюджет уже исчерпан — но не прерывает
    уже начавшийся вызов (см. ``_measure``, gRPC/HTTP не отменяем). Зависший
    вызов бросает сторож ``guard`` (#4135) — это ``timeout``, повтора нет.
    """
    failure: Optional[tuple[str, Optional[BaseException]]] = None
    for attempt_idx in range(max(0, policy.max_retries) + 1):
        if attempt_idx > 0:
            if deadline is not None and clock() >= deadline:
                # Бюджет фразы исчерпан — не тратим его на повтор,
                # переходим к следующему провайдеру (или к финалу).
                break
            # Линейный backoff (для 1 retry — один sleep).
            time.sleep(policy.retry_backoff_s)

        text, latency_ms, error, exc = _measure(
            lambda p=provider: p.recognize(audio_bytes),
            timeout_s=policy.timeout_s,
            guard=guard,
            name=provider.name,
            limit_s=policy.hang_limit_s,
            on_late=lambda outcome, name=provider.name: _note_late_outcome(dead_cache, guard, name, outcome),
            accept_late=policy.accept_late,
        )
        reason, text = _classify_attempt(text, error, min_text_chars)
        reason, screen_note = _screen_fallback_text(reason, text, attempts)
        attempts.append(
            STTAttempt(
                provider=provider.name,
                reason=reason,
                latency_ms=latency_ms,
                text=text,
                error=error,
                attempt_index=attempt_idx,
                hung=isinstance(exc, STTHungError),
                note=screen_note or (NOTE_DEADLINE_FINAL if isinstance(exc, STTDeadlineFinal) else None),
            )
        )

        if reason == "ok":
            if dead_cache is not None:
                dead_cache.mark_alive(provider.name)
            return text

        if reason not in ("timeout", "error"):
            # empty / low_confidence — не транзиентный сбой, повтор
            # того же провайдера на тех же байтах бесполезен (issue #2767).
            break

        failure = (error or reason, exc)
        if reason == "timeout" or is_permanent_failure(exc):
            # Квота/ключ — повтор вернёт ровно то же самое. Таймаут
            # (issue #2924) — уже съел весь бюджет провайдера; живой лог
            # 23.09: ``yandex:timeout(5035ms)->yandex:timeout(5025ms)``
            # на каждой фразе, 10с до фолбека вместо 5.
            break
    if failure is not None:
        _mark_failed(dead_cache, provider.name, *failure)
    return None


def _mark_failed(
    dead_cache: Optional[ProviderDeadCache],
    provider_name: str,
    error: str,
    exc: Optional[BaseException],
) -> None:
    """Отметить провайдера мёртвым ОДИН раз за фразу (issue #2924).

    Раньше отметка ставилась на каждой попытке: retry удваивал шаг
    лестницы TTL. Теперь — по последнему отказу, после всех попыток.
    """
    if dead_cache is not None:
        dead_cache.mark_dead(
            provider_name,
            error,
            transient=not is_permanent_failure(exc),
            health_class=failure_class(error, exc),
        )


def _note_late_outcome(
    dead_cache: Optional[ProviderDeadCache], guard: HangGuard, provider_name: str, outcome: Watched
) -> None:
    """Брошенный сторожем вызов провайдера всё-таки вернулся: постоянный отказ (квота/ключ) не теряем (#4135).

    Отметку «завис» поставили, как только вызов бросили, - транзиентную (30 с): вызов тогда ничего не сказал.
    Теперь сказал. Квота/ключ за секунды не рассосутся: отметка поправляется на постоянную (длинный TTL и её
    лестница, класс ``quota``/``auth``) - иначе провайдер, у которого кончились деньги, каждые 30 с снова
    платил бы фразой. Остальные поздние исходы (текст, таймаут, сетевая ошибка) отметку «завис» не меняют.
    """
    exc = outcome.exc
    if dead_cache is None or not is_permanent_failure(exc):
        return
    health_class = failure_class(None, exc)
    ttl = dead_cache.mark_dead(
        provider_name, repr(exc)[:200], transient=False, health_class=health_class, replaces_transient=True
    )
    guard.warn(
        f"🔑 [#4135] STT '{provider_name}': поздний отказ ({health_class}) после предела сторожа — "
        f"мёртв на {ttl:.0f} с, не на транзиентные секунды"
    )


def _note_speech_failures(dead_cache: Optional[ProviderDeadCache], attempts: Sequence[STTAttempt]) -> None:
    """Фразу приняли: все, кто на ней упал по таймауту/ошибке, отказали на РЕЧИ - засчитать (#3755).

    Фраза с итогом ``rejected`` сюда не доходит: отказ на шуме/эхе провайдеру в счёт не идёт.
    """
    if dead_cache is None:
        return
    for name in dict.fromkeys(a.provider for a in attempts if a.reason in ("timeout", "error")):
        dead_cache.note_speech_failure(name)


def _heard_nothing(provider: STTProvider, attempts: Sequence[STTAttempt], fallback_on_empty: bool) -> bool:
    """Провайдер ответил и речи не услышал (``empty``), а фолбек на пустом ответе выключен — цепочка дальше не идёт.

    Сутки робота 17–18.12.2026: 185 фраз с ``yandex:empty``. Дальше MiniMax «распознал» 38 из них — и все 38 мусор
    (``You.`` 20 раз, ``Thank you.``, ``[sneeze]``, английская речь ролика рядом, эхо реплик робота ``Приехал.`` и
    ``Уезжаю.``), остальное — снова пусто у MiniMax и у Vosk. Пустой ответ — не отказ провайдера: шум, эхо или музыку
    фолбек лучше не распознает, а квоту MiniMax (429) и секунды фразы тратит и мусор кладёт в бэклог диалога. Отказ
    (таймаут, ошибка, квота) по-прежнему идёт следующему провайдеру.
    """
    if fallback_on_empty or not attempts:
        return False
    last = attempts[-1]
    return last.provider == provider.name and last.reason == "empty"


def _skip_for_budget(
    provider: STTProvider,
    attempts: List[STTAttempt],
    max_total_s: float,
) -> None:
    """Залогировать пропуск провайдера из-за исчерпанного бюджета фразы.

    Вынесено отдельной функцией (issue #2767) по требованию cc_budget
    (ADR-0021 R1) — инлайн увеличивал CC ``select_recognition``.
    """
    attempts.append(
        STTAttempt(
            provider=provider.name,
            reason="budget_exceeded",
            latency_ms=0,
            error=f"phrase budget {max_total_s:.0f}s exceeded, skipped",
        )
    )


def _skip_hung(provider: STTProvider, guard: HangGuard, attempts: List[STTAttempt]) -> bool:
    """Прошлая попытка провайдера брошена и ещё не вернулась — не зовём его снова (#4135).

    Параллельный второй вызов того же провайдера небезопасен (у Vosk один ``KaldiRecognizer`` на ноду) и копил
    бы потоки на мёртвом провайдере. Пропуск — отдельная попытка ``reason="hung"``: в ``stt_attempt`` видно, почему
    фраза пошла дальше. Кэш «мёртвых» не трогаем — провайдер уже отмечен, когда его попытку бросили.
    """
    hung_s = guard.hung_for_s(provider.name)
    if hung_s is None:
        return False
    attempts.append(
        STTAttempt(
            provider=provider.name,
            reason="hung",
            latency_ms=0,
            error=f"previous call hung {hung_s:.0f}s, skipped",
            hung=True,
        )
    )
    guard.warn(f"⏳ [#4135] STT '{provider.name}': прошлая попытка висит {hung_s:.0f} с — не зову, фраза дальше")
    return True


def _log_handoff(attempts: Sequence[STTAttempt], provider: STTProvider, guard: HangGuard) -> None:
    """Предыдущий провайдер завис — строка оператору, кому ушла фраза (#4135). Пишется, когда переход случился."""
    if attempts and attempts[-1].hung:
        guard.warn(f"↪️ [#4135] STT: '{attempts[-1].provider}' завис → фраза уходит '{provider.name}'")


def select_recognition(
    providers: Sequence[STTProvider],
    audio_bytes: bytes,
    *,
    timeout_s: float = DEFAULT_YANDEX_TIMEOUT_S,
    max_retries: int = DEFAULT_YANDEX_MAX_RETRIES,
    retry_backoff_s: float = DEFAULT_RETRY_BACKOFF_S,
    min_text_chars: int = DEFAULT_MIN_TEXT_CHARS,
    policies: Optional[Mapping[str, ProviderPolicy]] = None,
    dead_cache: Optional[ProviderDeadCache] = None,
    max_total_s: Optional[float] = DEFAULT_MAX_TOTAL_BUDGET_S,
    clock: Callable[[], float] = time.monotonic,
    guard: Optional[HangGuard] = None,
    fallback_on_empty: bool = True,
    sample_rate: int = DEFAULT_SAMPLE_RATE,
) -> tuple[Optional[str], List[STTAttempt]]:
    """Прогнать цепочку провайдеров по приоритету, с retry и фолбеком.

    Логика:
        * Провайдеры из ``dead_cache`` пропускаются (см. :func:`_live_providers`).
        * Каждый получает свой бюджет (:class:`ProviderPolicy`): таймаут,
          число повторов, backoff.
        * Первый ``reason == "ok"`` завершает цепочку.
        * ``reason == "empty"`` (провайдер ответил, речи не услышал) при
          ``fallback_on_empty=False`` тоже завершает её (:func:`_heard_nothing`).
        * Отказ (timeout/error) помечает провайдера мёртвым в кэше.
        * Вызов, не вернувшийся за предел своей политики
          (``ProviderPolicy.hang_limit_s``: худший случай вызова + запас),
          брошен сторожем ``guard`` — это ``timeout``, фраза идёт следующему;
          пока брошенный вызов не вернулся, провайдер пропускается (``hung``,
          #4135). Вернувшийся позже отказ по квоте/ключу поправляет отметку
          «мёртв» на постоянную (``_note_late_outcome``).

    Args:
        providers: Непустая последовательность В ПОРЯДКЕ ПРИОРИТЕТА.
            [0] — primary, [1..] — фолбеки.
        audio_bytes: PCM int16 LE mono 16kHz.
        timeout_s: Legacy per-call timeout (когда ``policies`` не задан).
        max_retries: Legacy число retry для ``providers[0]``.
        retry_backoff_s: Линейный backoff между повторами.
        min_text_chars: Порог ``is_short_phrase``.
        policies: Per-provider бюджет по имени (issue #2365 Phase 2).
            Отсутствующие имена падают на legacy-правило.
        dead_cache: Кэш «мёртвых» провайдеров (issue #2365 Phase 2).
            ``None`` — старое поведение, каждый раз ходим во все облака.
        max_total_s: Общий бюджет времени на всю цепочку (issue #2767 п.3,
            см. :data:`DEFAULT_MAX_TOTAL_BUDGET_S`). ``None`` отключает
            бюджет (легаси-поведение). Бюджет НЕ прерывает уже начавшийся
            вызов провайдера и НЕ отбирает попытку у ПОСЛЕДНЕГО провайдера
            в цепочке (обычно Vosk — дешёвый офлайн-фолбэк): его пропуск
            оставил бы фразу вовсе без текста, что хуже, чем «долго, но
            распознали».
        clock: Источник времени для бюджета (по умолчанию
            ``time.monotonic``; подменяется в тестах на управляемые часы).
        guard: Сторож зависаний (#4135). Нода держит один на всё время жизни —
            он помнит брошенные вызовы между фразами; ``None`` — свежий на
            этот вызов (брошенное не помнится).
        fallback_on_empty: Звать ли следующего провайдера после пустого
            ответа (``empty``). ``True`` — прежнее поведение; микрофон
            диалога его выключает (параметр ``stt_fallback_on_empty``
            stt_node): пустой ответ — шум, эхо или музыка, а не отказ.
        sample_rate: Частота ``audio_bytes``: по длине фразы политика с
            ``timeout_per_audio_s`` растит срок провайдера (#6691,
            :meth:`ProviderPolicy.for_audio`).

    Returns:
        ``(text, attempts)``. ``text`` — первый непустой НЕ-короткий результат
        (``reason == "ok"``). Если ни один провайдер не дал ``ok``, но хоть
        один вернул непустой (пусть короткий/мусорный) текст — возвращаем
        последний такой текст, чтобы caller отличил rejected(short) от
        rejected(empty). ``text`` равен ``None`` только если ВСЕ попытки
        вернули пусто/ошибки (rejected(empty) — эхо/музыка, молчим).
    """
    if not providers:
        raise ValueError("providers sequence must be non-empty")

    guard = guard if guard is not None else HangGuard()
    attempts: List[STTAttempt] = []
    live = _live_providers(providers, dead_cache, attempts)
    last_index = len(live) - 1
    deadline = None if max_total_s is None else clock() + max_total_s
    audio_s = pcm_seconds(audio_bytes, sample_rate)

    for index, provider in enumerate(live):
        if (
            index not in (0, last_index)
            and deadline is not None
            and clock() >= deadline
        ):
            # Бюджет фразы уже исчерпан ДО этого провайдера — пропускаем.
            # Первый провайдер (index=0) и последний (обычно офлайн-Vosk)
            # бюджетом не режем: первый — потому что фраза должна получить
            # хоть одну попытку, последний — потому что это дешёвый
            # локальный фолбэк, без него фраза осталась бы вовсе без текста.
            _skip_for_budget(provider, attempts, max_total_s)
            continue
        if _skip_hung(provider, guard, attempts):
            continue
        _log_handoff(attempts, provider, guard)
        policy = _policy_for(
            provider, index, policies, timeout_s, max_retries, retry_backoff_s
        ).for_audio(audio_s)
        _prepare_provider(provider)
        text = _run_provider(
            provider,
            audio_bytes,
            policy,
            min_text_chars,
            attempts,
            dead_cache,
            guard=guard,
            deadline=deadline,
            clock=clock,
        )
        if text is not None:
            _note_speech_failures(dead_cache, attempts)
            return text, attempts
        if _heard_nothing(provider, attempts, fallback_on_empty):
            break

    # Сюда дошли, если ни один провайдер не дал "ok".
    # Возвращаем последний непустой текст (даже если он слишком короткий —
    # rejected_short), чтобы caller (speech_audio_callback) мог отличить
    # «была речь, но слишком короткая/мусор» от «пусто/эхо». Это важно для
    # issue #979 acceptance: Vosk вернул «не» (мусор от слабой модели) —
    # робот должен сказать «не расслышал, скажи ещё раз», а НЕ молчать.
    # None — только если ВСЕ попытки вернули пусто/ошибки (rejected_empty,
    # почти наверняка эхо собственного TTS/музыки — issue 989: молчим).
    last_text: Optional[str] = None
    for _a in attempts:
        # Отклонённая по письменности догадка фолбека (#3737) не итог: stt_node перепроверяет текст гейтом фразы,
        # и «Yeah.» там прошло бы. Итогом остаётся кириллический обрывок первого провайдера -> rejected(short).
        if _a.text and _a.note != NOTE_SCRIPT_MISMATCH:
            last_text = _a.text
    return last_text, attempts


def summarize_attempts(attempts: Sequence[STTAttempt]) -> str:
    """Краткое текстовое представление для логов оператора.

    Пример:
        ``yandex:timeout(4200ms)->vosk:low_confidence(180ms)``
        ``yandex:ok(820ms)``
        ``yandex:error(1300ms)``
    """
    parts: list[str] = []
    for a in attempts:
        text_suffix = ""
        if a.text:
            text_suffix = f" '{a.text[:20]}'"
        note_suffix = f" {a.note}" if a.note else ""
        parts.append(f"{a.provider}:{a.reason}({a.latency_ms}ms{note_suffix}{text_suffix})")
    return "->".join(parts)


def log_attempts(
    logger: logging.Logger,
    attempts: Sequence[STTAttempt],
    *,
    final_text: Optional[str],
) -> None:
    """Один структурный лог + читаемая строка.

    Метрика ``stt_attempt`` соответствует Prometheus convention:
    ``provider="yandex" reason="timeout" latency_ms="4200"``.
    Имя logger'а — стабильное, можно grep-ать / парсить.
    """
    summary = summarize_attempts(attempts)
    # Финальный лог — одна строка с итогом.
    if final_text:
        logger.info(f"[stt_attempt] {summary} -> accepted '{final_text}'")
    else:
        logger.warning(f"[stt_attempt] {summary} -> rejected")
    # Каждую попытку — отдельной строкой для парсинга/dashboard.
    # NB: RcutilsLogger не принимает позиционные аргументы (%s-стиль),
    # только одну строку — поэтому f-string.
    for a in attempts:
        a_text = f"'{a.text[:30]}'" if a.text else "-"
        # ``error`` печатаем обязательно: 21.09.2026 на роботе в логе стояло
        # голое ``reason=error``, и чтобы узнать, ЧТО именно ответили облака,
        # пришлось лезть на робота двумя пробниками. Строка уже лежала в
        # STTAttempt.error — её просто выбрасывали.
        a_error = f" error='{a.error[:120]}'" if a.error else ""
        a_note = f" note={a.note}" if a.note else ""
        logger.info(
            f"[stt_attempt_metric] provider={a.provider} reason={a.reason} "
            f"latency_ms={a.latency_ms} attempt={a.attempt_index} "
            f"text={a_text}{a_error}{a_note}"
        )

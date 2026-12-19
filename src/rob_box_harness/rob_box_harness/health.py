"""Provider health-check / quota cache for LLM fallback chains (issue #1082).

The reactive fallback chain (``[deepseek, minimax]``) wastes 15-19s when
the primary provider's quota is exhausted: MiniMax returns
a quota-exhausted ``429 rate_limit_error`` on every
call, the provider retries with backoff three times, and only then does
the wrapper switch to DeepSeek.

This module fixes the class of problem, not one provider:

* :class:`HealthCache` — per-provider state (``healthy`` / ``unavailable``)
  with a TTL (~5 min). A provider marked ``unavailable`` is skipped by
  the fallback chain until the TTL expires (quota may have been topped
  up). Optional JSON persistence (``~/.rob_box/llm_health.json``) so a
  robot restart inside the TTL window does not re-waste a request on a
  dead provider.
* :func:`check_deepseek_balance` — DeepSeek's public ``/user/balance``
  endpoint (proactive check; TTL-cached so we do not hammer it per
  request).
* MiniMax has **no** public balance endpoint (quota is only visible in
  the console usage bar), so its health is detected reactively: the
  first request that comes back with a quota-exhaustion error
  (``QuotaExhaustedError``, raised by the adapter) marks the provider
  unavailable for the TTL. See :func:`is_quota_exhausted`.
* :class:`HealthAwareFallbackLLM` — an :class:`LLMProvider` wrapper that
  orders the chain as ``[healthy] + [unchecked]``, skips ``unavailable``
  providers, probes balances before the first call, and marks providers
  dead on quota / auth / repeated transient failures.

Edge cases handled (per issue #1082):

* Balance API itself is down → provider stays ``unknown`` (healthy) —
  we never block a provider because the health-check failed.
* Balance is positive but a 429 still arrives (quota changed between
  checks) → the reactive error-code path marks it unavailable, so the
  old behaviour remains as a second line of defence.
* 401/403 (bad key) → marked unavailable immediately, no retry, put at
  the end of the chain (not transient).
* After TTL expiry the state is re-checked (DeepSeek: balance API;
  MiniMax: one fast-fail request), so a refilled quota puts the
  provider back at the front.
"""

from __future__ import annotations

import asyncio
import json
import logging
import threading
import time
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any, AsyncIterator, Iterable, Mapping, Sequence

import httpx

from rob_box_llm.errors import (
    AuthError,
    ProviderError,
    QuotaExhaustedError,
    RateLimitError,
    TimeoutError as LLMTimeoutError,
)
from rob_box_llm.provider import (
    LLMChunk,
    LLMMessage,
    LLMProvider,
    LLMResponse,
    LLMSettings,
    ProviderCapabilities,
)

_log = logging.getLogger(__name__)


class _CompatLogger:
    """Adapter: std-logging ``%``-style calls → any 1-message logger.

    ``dialog_node`` passes its rclpy ``RcutilsLogger`` into
    :class:`HealthAwareFallbackLLM` (``logger=self.get_logger()``).
    rclpy loggers accept exactly one message positional arg, so the
    std-logging pattern ``log.info("... %s ...", arg1, arg2)`` raised
    ``TypeError: RcutilsLogger.info() takes 2 positional arguments but
    N were given`` — which killed the LLM stream and produced a silent
    "Empty assistant response" on the robot (live 13.08.2026).

    This wrapper renders ``%``-style args into a single message before
    forwarding, so both logger flavours keep working.
    """

    __slots__ = ("_inner",)

    def __init__(self, inner: Any) -> None:
        self._inner = inner

    def _render(self, message: str, args: tuple[Any, ...]) -> str:
        if not args:
            return message
        try:
            return message % args
        except (TypeError, ValueError):
            # Malformed %-template or mismatched args — never crash the
            # fallback chain because of a log line.
            return f"{message} :: {args!r}"

    def info(self, message: str, *args: Any, **kwargs: Any) -> None:
        self._inner.info(self._render(message, args))

    def warning(self, message: str, *args: Any, **kwargs: Any) -> None:
        self._inner.warning(self._render(message, args))

    def error(self, message: str, *args: Any, **kwargs: Any) -> None:
        self._inner.error(self._render(message, args))

    def debug(self, message: str, *args: Any, **kwargs: Any) -> None:
        self._inner.debug(self._render(message, args))


def _coerce_logger(logger: Any) -> Any:
    """Return a logger safe for ``%``-style calls.

    * ``None`` → module std-logging logger (native ``%`` support);
    * :class:`logging.Logger` → used as-is;
    * anything else (rclpy RcutilsLogger, test doubles) → wrapped in
      :class:`_CompatLogger`.
    """
    if logger is None:
        return _log
    if isinstance(logger, logging.Logger):
        return logger
    return _CompatLogger(logger)

#: Default TTL for a provider marked ``unavailable`` (seconds). Matches
#: the "~5 min" requirement in issue #1082 — long enough to avoid
#: re-hammering a dead provider, short enough that a topped-up quota is
#: picked up quickly.
DEFAULT_HEALTH_TTL_S: float = 300.0

#: How long an LLM call waits for a provider's balance probe before it goes to the provider without it
#: (rob_box_project#6336, `zub` 19.12.2026 13:24Z). The probe stood on the turn's path: a record expires after
#: :data:`DEFAULT_HEALTH_TTL_S` (a successful call does not refresh it), so the first turn after a restart AND one
#: turn per 5 minutes of live talk waited for ``/user/balance`` - up to its whole 5 s timeout on a slow network (first
#: turn after rollout #99: ``ConnectTimeout`` after 5.1 s). A probe that is not done by then finishes in the
#: background and stores its verdict in the cache; the call treats the provider as unchecked (zero balance is then
#: caught by its own quota answer, ``_handle_failure``, as before).
PROBE_WAIT_S: float = 0.3

#: Shorter TTL for *transient* failures (burst 429 / timeout) that are
#: likely to clear in seconds. The provider's own retry loop handles the
#: first few attempts; this only kicks in when the error persisted long
#: enough to escape the provider.
TRANSIENT_TTL_S: float = 30.0

#: Per-provider TTL escalation ladder for repeated *transient* failures
#: (issue #2718). A single 30 s blow-off is too short when the provider
#: is actually dead (no quota, hung upstream) but still responding to
#: each individual request after 20-30 s — the fallback chain would
#: re-probe it after 30 s, burn another full timeout, switch again, and
#: the user pays 30-60 s of latency per turn. The ladder escalates the
#: "skip window" after each consecutive transient failure: the Nth
#: failure in a row (N = 1-based index into this tuple) uses the Nth
#: value; once N exceeds ``len(STEPS)-1``, we cap at the last value.
#: Streak resets on the first successful call OR when the failure
#: classifies as quota/auth (different failure class — not the same
#: "the network is flaky" story).
#:
#: Mirrors the TTS-side ladder from PR #2712 (``_transient_ttl_for_streak``):
#: same shape, same semantics, just owned by the LLM ``HealthCache``.
TRANSIENT_TTL_STEPS: tuple[float, ...] = (30.0, 120.0, 300.0)

#: Вендор-нейтральные подстроки «кончились деньги» для провайдеров без своего классификатора. Коды и фразы
#: конкретного вендора (MiniMax) живут в адаптере и приходят как ``QuotaExhaustedError``.
QUOTA_EXHAUSTED_HINTS: tuple[str, ...] = ("usage limit", "insufficient balance")


class ProviderStatus(str, Enum):
    """Health state of one provider in the fallback chain."""

    #: Never probed / cache expired / balance API failed. Treated as
    #: healthy (unchecked) so we never block a provider on a missing
    #: health-check.
    UNKNOWN = "unknown"
    #: Probed and balance > 0 (only providers with a balance API reach
    #: this state; others stay UNKNOWN).
    HEALTHY = "healthy"
    #: Quota exhausted / auth failure / persistent error. Skipped by
    #: the chain while the TTL is fresh.
    UNAVAILABLE = "unavailable"


@dataclass
class HealthRecord:
    """Per-provider health state with a TTL.

    ``checked_at`` uses wall-clock time (``time.time()``) so that
    persisted records survive a restart and the TTL continues from
    where it was — a robot reboot inside the dead window still skips
    the dead provider.
    """

    provider: str
    status: ProviderStatus = ProviderStatus.UNKNOWN
    reason: str | None = None
    balance: float | None = None
    checked_at: float = 0.0
    ttl_s: float = DEFAULT_HEALTH_TTL_S
    #: Класс причины (ADR-0150 §8; ``rob_box_dialog.knowledge.PROVIDER_HEALTH``) при ``UNAVAILABLE``:
    #: ``quota``/``auth``/``timeout``/``degraded``/``down``. Вне ``UNAVAILABLE`` не значим.
    health_class: str = "down"

    @property
    def expired(self) -> bool:
        """True when the record is older than its TTL (real wall clock).

        Prefer :meth:`is_expired` when a custom clock is injected into
        the :class:`HealthCache` — the cache's clock must drive TTL
        comparisons for deterministic tests.
        """
        return self.is_expired(time.time())

    def is_expired(self, now: float) -> bool:
        """True when the record is older than its TTL relative to ``now``."""
        return (now - self.checked_at) > self.ttl_s


class HealthCache:
    """TTL cache of per-provider health states.

    Thread-safe (the ROS2 node runs the async loop on a worker thread
    while other threads may log). Persistence is optional: when
    ``persist_path`` is set, every state change is written atomically to
    a small JSON file so a restart inside the TTL window remembers dead
    providers.

    Parameters
    ----------
    ttl_s:
        Default TTL for ``unavailable`` records (seconds).
    persist_path:
        Optional JSON file to load on init / save on change. ``None``
        (default) disables persistence — used by tests and by callers
        that do not want disk I/O.
    clock:
        Injectable clock for tests (default ``time.time``).
    """

    def __init__(
        self,
        ttl_s: float = DEFAULT_HEALTH_TTL_S,
        persist_path: str | Path | None = None,
        clock: Any = time.time,
    ) -> None:
        self.ttl_s = ttl_s
        self._records: dict[str, HealthRecord] = {}
        # Per-provider count of CONSECUTIVE transient failures. Issue #2718:
        # a single 30 s skip is too short when a provider is *consistently*
        # dead — we escalate the TTL on each additional blow-off so the
        # fallback chain doesn't keep paying the full per-request timeout.
        # Reset by ``reset_transient_streak`` on the first success / quota /
        # auth classification. Never persisted to disk: a process restart
        # already gives the provider a fresh shot.
        self._transient_streak: dict[str, int] = {}
        self._lock = threading.Lock()
        self._persist_path = Path(persist_path) if persist_path else None
        self._clock = clock
        if self._persist_path is not None:
            self._load()

    # ---- read API ------------------------------------------------------

    def get(self, provider: str) -> HealthRecord:
        """Return the record for ``provider`` (created as UNKNOWN if absent)."""
        with self._lock:
            rec = self._records.get(provider)
            if rec is None:
                rec = HealthRecord(provider=provider, ttl_s=self.ttl_s)
                self._records[provider] = rec
            return rec

    def status(self, provider: str) -> ProviderStatus:
        """Effective status, treating expired records as UNKNOWN.

        A stale ``unavailable`` (TTL passed) flips back to UNKNOWN so
        the provider is re-checked / re-tried — the quota may have been
        topped up.
        """
        rec = self.get(provider)
        if rec.is_expired(self._clock()):
            return ProviderStatus.UNKNOWN
        return rec.status

    def is_unavailable(self, provider: str) -> bool:
        """True when the provider is marked unavailable AND the TTL is fresh."""
        return self.status(provider) == ProviderStatus.UNAVAILABLE

    # ---- write API -----------------------------------------------------

    def mark_healthy(self, provider: str, *, balance: float | None = None) -> HealthRecord:
        """Record a successful probe."""
        rec = HealthRecord(
            provider=provider,
            status=ProviderStatus.HEALTHY,
            balance=balance,
            reason="balance ok" if balance is not None else None,
            checked_at=self._clock(),
            ttl_s=self.ttl_s,
        )
        return self._store(rec)

    def mark_unavailable(
        self,
        provider: str,
        *,
        reason: str,
        ttl_s: float | None = None,
        health_class: str = "down",
    ) -> HealthRecord:
        """Record that the provider is dead for ``ttl_s`` seconds (``health_class`` - причина для ProviderState)."""
        rec = HealthRecord(
            provider=provider,
            status=ProviderStatus.UNAVAILABLE,
            reason=reason,
            checked_at=self._clock(),
            ttl_s=self.ttl_s if ttl_s is None else ttl_s,
            health_class=health_class,
        )
        return self._store(rec)

    # ---- transient-failure streak (issue #2718) -----------------------

    def note_transient_failure(self, provider: str) -> int:
        """Increment the consecutive-transient-failure counter.

        Returns the NEW streak length (so callers can log / choose the
        right TTL step). A first-time failure returns 1.

        Called by :class:`HealthAwareFallbackLLM` every time a provider
        blows up with a *transient* error (rate-limit / timeout). The
        wrapper then asks :meth:`transient_ttl_for_streak` what TTL to
        apply.
        """
        with self._lock:
            n = self._transient_streak.get(provider, 0) + 1
            self._transient_streak[provider] = n
            return n

    def reset_transient_streak(self, provider: str) -> None:
        """Clear the consecutive-transient-failure counter.

        Called on the first successful call after a streak, AND when a
        failure classifies as quota / auth (different failure class —
        the streak of "the network is flaky" doesn't apply to a hard
        quota exhaustion).
        """
        with self._lock:
            self._transient_streak.pop(provider, None)

    def transient_streak(self, provider: str) -> int:
        """Current consecutive-transient-failure count (0 if none)."""
        with self._lock:
            return self._transient_streak.get(provider, 0)

    def transient_ttl_for_streak(
        self, provider: str, *, base: float | None = None
    ) -> float:
        """Pick the right transient TTL based on the current streak.

        ``base`` is the floor: the result is at least ``base`` (or
        :data:`TRANSIENT_TTL_S` when ``base`` is ``None``). The ladder
        in :data:`TRANSIENT_TTL_STEPS` escalates from there on
        consecutive failures; once the streak exceeds the ladder length,
        we cap at the last step (no further escalation — there's no
        evidence a longer skip would help).
        """
        n = self.transient_streak(provider)
        steps = TRANSIENT_TTL_STEPS
        if n <= 0:
            return base if base is not None else TRANSIENT_TTL_S
        idx = min(n - 1, len(steps) - 1)
        return steps[idx]

    # ---- persistence ---------------------------------------------------

    def _store(self, rec: HealthRecord) -> HealthRecord:
        with self._lock:
            self._records[rec.provider] = rec
            if self._persist_path is not None:
                self._save_locked()
        return rec

    def _load(self) -> None:
        try:
            raw = json.loads(self._persist_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, ValueError) as exc:  # corrupt / unreadable
            _log.warning("[health] cache load failed (%r); starting fresh", exc)
            return
        if not isinstance(raw, dict):
            return
        for name, data in raw.items():
            try:
                status = ProviderStatus(str(data.get("status", "unknown")))
                rec = HealthRecord(
                    provider=name,
                    status=status,
                    reason=data.get("reason"),
                    balance=data.get("balance"),
                    checked_at=float(data.get("checked_at", 0.0)),
                    ttl_s=float(data.get("ttl_s", self.ttl_s)),
                    health_class=str(data.get("health_class", "down")),
                )
                # An already-expired record is kept as UNKNOWN so the
                # provider is re-checked on the next request.
                if rec.is_expired(self._clock()):
                    rec.status = ProviderStatus.UNKNOWN
                self._records[name] = rec
            except (ValueError, TypeError) as exc:  # pragma: no cover — defensive
                _log.warning("[health] skipping bad record %r (%r)", name, exc)

    def _save_locked(self) -> None:
        try:
            self._persist_path.parent.mkdir(parents=True, exist_ok=True)
            payload = {
                name: {
                    "status": rec.status.value,
                    "reason": rec.reason,
                    "balance": rec.balance,
                    "checked_at": rec.checked_at,
                    "ttl_s": rec.ttl_s,
                    "health_class": rec.health_class,
                }
                for name, rec in self._records.items()
            }
            tmp = self._persist_path.with_suffix(".tmp")
            tmp.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            tmp.replace(self._persist_path)
        except OSError as exc:  # pragma: no cover — best-effort persistence
            _log.warning("[health] cache save failed (%r); continuing in memory", exc)


# ---------------------------------------------------------------------------
# Error classification
# ---------------------------------------------------------------------------


def is_quota_exhausted(exc: BaseException) -> bool:
    """True when the error signals quota / balance exhaustion.

    These errors describe a *long* usage window (тариф MiniMax is
    a 5-hour window; the vendor documents them as "do not
    retry aggressively") — retrying them with a seconds-scale backoff
    only wastes the user's time. The fallback chain should switch
    immediately and mark the provider unavailable for the TTL.
    """
    if isinstance(exc, QuotaExhaustedError):
        return True
    text = str(exc).lower()
    return any(hint in text for hint in QUOTA_EXHAUSTED_HINTS)


def is_auth_failure(exc: BaseException) -> bool:
    """True for 401/403-style errors — a bad key is NOT transient.

    Retrying it is pointless; the provider should go to the end of the
    chain (marked unavailable) so the robot uses a working provider.

    Also matches gRPC's auth status codes (``PERMISSION_DENIED`` /
    ``UNAUTHENTICATED``) by their string representation — issue #2702:
    Yandex TTS wraps ``grpc.RpcError`` into a generic ``Exception`` whose
    message embeds ``e.code()`` (e.g. ``"StatusCode.PERMISSION_DENIED"``),
    so callers outside this module (``rob_box_voice.tts_node``) can reuse
    this single classifier instead of re-implementing it. A permissions
    error on a storage folder (see ADR-0124) is exactly as permanent as a
    bad API key — both need the long TTL, not the transient one.
    """
    if isinstance(exc, AuthError):
        return True
    text = str(exc).lower()
    return (
        "401" in text
        or "403" in text
        or "invalid api key" in text
        or "permission_denied" in text
        or "unauthenticated" in text
    )


# ---------------------------------------------------------------------------
# Balance probes
# ---------------------------------------------------------------------------


async def check_deepseek_balance(
    base_url: str,
    api_key: str,
    timeout_s: float = 5.0,
) -> float | None:
    """Query DeepSeek's ``/user/balance`` endpoint.

    Returns the sum of positive ``balance_infos`` (a provider is usable
    as long as ANY account has a positive balance; negative accounts in
    other currencies are ignored, not subtracted), or ``None`` when the
    balance cannot be determined (endpoint down, network error,
    non-JSON response). ``None`` means "assume healthy" — a broken
    health-check must never block the provider.

    Reference: https://api-docs.deepseek.com/api/get-user-balance
    """
    url = base_url.rstrip("/") + "/user/balance"
    try:
        async with httpx.AsyncClient(timeout=timeout_s) as client:
            resp = await client.get(
                url,
                headers={"Authorization": f"Bearer {api_key}"},
            )
            resp.raise_for_status()
            data = resp.json()
        if not data.get("is_available", True):
            return 0.0
        infos = data.get("balance_infos") or []
        # 🔴 FIX (live 08.09): /user/balance может вернуть НЕСКОЛЬКО валют
        # (напр. CNY = -1.02, USD = +5.60). Складывать их как одну валюту
        # нельзя: отрицательный CNY-«карман» занулял реальные USD → баланс
        # ≤ 0 → провайдер ошибочно помечался unavailable (TTL 300s) →
        # робот говорил «интернет недоступен», хотя на USD деньги были.
        # Учитываем ТОЛЬКО положительные счета: если хоть на одном из них
        # баланс > 0 — провайдер рабочий. Отрицательные не вычитаются.
        total = 0.0
        for info in infos:
            try:
                balance = float(info.get("total_balance") or 0.0)
            except (TypeError, ValueError):
                continue
            if balance > 0:
                total += balance
        return total
    except Exception as exc:  # noqa: BLE001 — any probe failure ⇒ unknown
        _log.warning("[health] deepseek balance check failed: %r", exc)
        return None


# ---------------------------------------------------------------------------
# Health-aware fallback wrapper
# ---------------------------------------------------------------------------


class HealthAwareFallbackLLM(LLMProvider):  # type: ignore[misc]
    """LLMProvider that orders the fallback chain by provider health.

    Replaces the reactive ``_FallbackLLM`` (try primary → it dies →
    switch) with a proactive one: before the first call the wrapper
    probes balances (providers that expose a balance API), skips
    providers marked ``unavailable`` (within TTL), and marks providers
    dead on quota / auth / persistent transient errors. The chain is
    ordered ``[healthy] + [unchecked]``; unavailable providers are left
    out until their TTL expires.

    Parameters
    ----------
    providers:
        Ordered fallback chain: primary first, then fallbacks. Each
        must expose ``name`` and the :class:`LLMProvider` contract.
    cache:
        Shared :class:`HealthCache`. ``None`` creates a private one
        (no persistence).
    balance_checkers:
        Optional mapping ``{provider_name: async_callable}`` where the
        callable returns ``float | None`` (balance, or None when the
        check is inconclusive). Used to probe providers BEFORE the
        first call, e.g. ``{"deepseek": lambda: check_deepseek_balance(...)}``.
    logger:
        Logger for ``[health]`` lines. Defaults to the module logger.
    """

    name = "health-aware-fallback"

    def __init__(
        self,
        providers: Sequence[LLMProvider],
        *,
        cache: HealthCache | None = None,
        balance_checkers: Mapping[str, Any] | None = None,
        logger: Any = None,
        settings_for: Mapping[str, LLMSettings] | None = None,
        probe_wait_s: float = PROBE_WAIT_S,
    ) -> None:
        self._providers: list[LLMProvider] = list(providers)
        if not self._providers:
            raise ValueError("HealthAwareFallbackLLM requires at least one provider")
        self._cache: HealthCache = cache or HealthCache()
        self._checkers: dict[str, Any] = dict(balance_checkers or {})
        #: Balance probes in flight (:func:`_probe_briefly`): a call waits for one at most ``probe_wait_s``.
        self._probing: dict[str, Any] = {}
        self._probe_wait_s = float(probe_wait_s)
        self._log = _coerce_logger(logger)
        # Per-provider settings lookup (issue #1883). When provided, each
        # provider in the chain receives its own ``LLMSettings``; when the
        # caller passes a single ``settings=`` arg, that arg is used for
        # every provider in the chain EXCEPT the ones explicitly listed
        # in this map (their mapped value wins). ``None`` (default) → use
        # the ``settings=`` arg verbatim for every provider (legacy
        # behaviour).
        self._settings_for: dict[str, Any] = dict(settings_for or {})
        #: Провайдер последнего обращения цепочки — тот, что ответил (метрики по провайдерам, ADR-0150 §14 A5):
        #: ``name`` обёртки один на всех, а промпт и токены — у конкретного провайдера.
        self.answered_by: str | None = None

    # ---- capability introspection --------------------------------------

    @property
    def capabilities(self) -> ProviderCapabilities:
        """Forward to the primary provider (it determines the capability set)."""
        return self._providers[0].capabilities

    def capabilities_for(self, model: str | None) -> ProviderCapabilities:
        return self._providers[0].capabilities_for(model)

    def snapshot(self) -> list[dict[str, Any]]:
        """Состояние каждого провайдера цепочки для ``ProviderState`` (ADR-0150 §8).

        ``[{name, health, since, last_error_code}]``: ``health`` - класс из ``PROVIDER_HEALTH``
        (``ok`` для здоровых и ещё не проверенных, класс причины для пропускаемых), ``since`` - wall-clock.
        """
        out: list[dict[str, Any]] = []
        for provider in self._providers:
            name = self._provider_name(provider)
            rec = self._cache.get(name)
            dead = self._cache.is_unavailable(name)
            out.append({
                "name": name,
                "health": rec.health_class if dead else "ok",
                "since": rec.checked_at if dead else 0.0,
                "last_error_code": (rec.reason or "")[:80] if dead else "",
            })
        return out

    # ---- chain construction ---------------------------------------------

    def _provider_name(self, provider: LLMProvider) -> str:
        return getattr(provider, "name", type(provider).__name__)

    def _resolve_settings_for(
        self, name: str, default: LLMSettings | None
    ) -> LLMSettings | None:
        """Pick the right ``LLMSettings`` for ``name``.

        Order (issue #1883, per-provider overrides):

        1. Explicit per-provider entry in ``settings_for`` (the YAML
           declared ``minimax.temperature=...`` etc.).
        2. The ``settings`` passed by the caller to ``complete()`` /
           ``stream()``.

        The per-provider entry ALWAYS wins when present — that's the
        only way an operator can set ``minimax.max_tokens`` to one
        value and ``deepseek.max_tokens`` to another without writing
        custom glue. A ``None`` value in the map means "use the
        caller's settings verbatim" (no override for this provider).
        """
        override = self._settings_for.get(name)
        if override is not None:
            return override
        return default

    def _build_chain(self) -> list[LLMProvider]:
        """Order the chain as ``[healthy] + [unchecked]``, skip dead."""
        healthy: list[LLMProvider] = []
        unchecked: list[LLMProvider] = []
        for provider in self._providers:
            name = self._provider_name(provider)
            status = self._cache.status(name)
            if status == ProviderStatus.UNAVAILABLE:
                self._log.debug(
                    "[health] provider=%s unavailable — skip (TTL fresh)", name
                )
                continue
            (healthy if status == ProviderStatus.HEALTHY else unchecked).append(provider)
        return healthy + unchecked

    async def _probe(self, name: str) -> None:
        """Run the balance probe for ``name`` when one is configured.

        Only fires when the cached state is stale/unknown — the TTL
        prevents hammering the balance API on every request.
        """
        checker = self._checkers.get(name)
        if checker is None:
            return  # no probe (e.g. MiniMax) → treat as healthy/unchecked
        # Probe only when the cached state is stale/unknown — the TTL
        # prevents hammering the balance API on every request. Uses the
        # cache's clock so injected-clock tests stay deterministic.
        if self._cache.status(name) != ProviderStatus.UNKNOWN:
            return
        try:
            balance = await checker()
        except Exception as exc:  # noqa: BLE001 — probe failure ⇒ unknown
            self._log.warning(
                "[health] provider=%s balance check error (%r) — считаем рабочим",
                name,
                exc,
            )
            return
        if balance is None:
            self._log.info(
                "[health] provider=%s balance unknown — считаем рабочим", name
            )
            return
        if balance <= 0:
            self._cache.mark_unavailable(
                name, reason=f"balance={balance}", ttl_s=self._cache.ttl_s, health_class="quota"
            )
            self._log.warning(
                "[health] provider=%s balance=%s → unavailable (TTL %.0fs)",
                name,
                balance,
                self._cache.ttl_s,
            )
        else:
            self._cache.mark_healthy(name, balance=balance)
            self._log.info("[health] provider=%s balance=%s → healthy", name, balance)

    def _handle_failure(self, name: str, exc: BaseException) -> None:
        """Classify a provider failure and update the health cache."""
        exc_type = type(exc).__name__
        exc_msg = str(exc)[:200]
        # 🔴 FIX (live 12.08): ВЕСЬ метод обёрнут в try/except —
        # RcutilsLogger.warning() с %s-аргументами может упасть
        # (takes 2 positional args but N were given), и это ломает
        # fallback-цепочку → робот молчит. Лучше потерять лог,
        # чем потерять речевой ответ.
        try:
            self._handle_failure_impl(name, exc, exc_type, exc_msg)
        except Exception:
            # Last-resort: попробовать модульный логгер (std logging,
            # не RcutilsLogger) — он принимает %s-формат нативно.
            try:
                _log.warning(
                    "[health] _handle_failure CRASHED for provider=%s [%s: %s]",
                    name, exc_type, exc_msg[:100],
                )
            except Exception:
                pass

    def _handle_failure_impl(
        self, name: str, exc: BaseException, exc_type: str, exc_msg: str
    ) -> None:
        """Actual failure classification (split for try/except safety)."""
        if is_quota_exhausted(exc):
            # Quota/auth are different failure CLASSES from a flaky
            # network — a streak of "transient timeouts" does not
            # apply. Reset the streak so the next genuine transient
            # failure starts counting from zero.
            self._cache.reset_transient_streak(name)
            self._cache.mark_unavailable(
                name, reason=str(exc)[:300], ttl_s=self._cache.ttl_s, health_class="quota"
            )
            self._log.warning(
                "[health] provider=%s quota exhausted (%s) → unavailable (TTL %.0fs)",
                name,
                exc,
                self._cache.ttl_s,
            )
        elif is_auth_failure(exc):
            self._cache.reset_transient_streak(name)
            self._cache.mark_unavailable(
                name, reason=f"auth: {exc}"[:300], ttl_s=self._cache.ttl_s, health_class="auth"
            )
            self._log.warning(
                "[health] provider=%s AUTH failure [%s: %s] → unavailable (TTL %.0fs)",
                name,
                exc_type,
                exc_msg,
                self._cache.ttl_s,
            )
        elif isinstance(exc, (RateLimitError, LLMTimeoutError)):
            # Issue #2718: per-provider transient TTL escalation.
            # The first blow-off uses TRANSIENT_TTL_S (30 s); consecutive
            # blow-offs escalate through TRANSIENT_TTL_STEPS so we don't
            # burn another full per-request timeout on a provider that's
            # clearly dead (e.g. MiniMax hanging for 30 s on each chunk).
            new_streak = self._cache.note_transient_failure(name)
            ttl = self._cache.transient_ttl_for_streak(name)
            # RateLimitError - лимит частоты (``degraded``, не озвучивается), таймаут - ``timeout``.
            self._cache.mark_unavailable(
                name, reason=str(exc)[:300], ttl_s=ttl,
                health_class="degraded" if isinstance(exc, RateLimitError) else "timeout",
            )
            self._log.warning(
                "[health] provider=%s transient error (%s) → short unavailable "
                "(streak=%d TTL %.0fs)",
                name,
                exc,
                new_streak,
                ttl,
            )
            # 🔴 FIX (issue #1082 follow-up): метрика переключения на
            # fallback-провайдера из-за per-request 429 rate-limit (НЕ
            # quota) — по аналогии с [stt_attempt_metric] из #1083.
            # Single-string f-string: RcutilsLogger не принимает
            # %s-аргументы. Streak+TTL добавлены (issue #2718) для
            # диагностики «сколько уже раз обожглись на этом провайдере».
            self._log.info(
                f"[llm_fallback_metric] provider={name} "
                f"reason={'rate_limit' if isinstance(exc, RateLimitError) else 'timeout'} "
                f"action=fallback streak={new_streak} ttl_s={ttl:.0f}"
            )
        else:
            # Unclassified failures don't bump the transient streak either
            # — we don't know that they're "the network is flaky", and the
            # next transient failure (if any) should still start counting
            # from zero so we don't conflate error classes.
            self._cache.reset_transient_streak(name)
            self._log.warning(
                "[health] provider=%s UNCLASSIFIED failure [%s: %s] — пробуем следующий",
                name,
                exc_type,
                exc_msg,
            )

    # ---- LLMProvider contract -------------------------------------------

    async def complete(
        self,
        messages: Iterable[LLMMessage],
        *,
        tools: Iterable[Mapping[str, Any]] = (),
        settings: LLMSettings | None = None,
    ) -> LLMResponse:
        """Run a completion, skipping providers marked unavailable."""
        chain = self._build_chain()
        if not chain:
            raise ProviderError(
                "health-aware-fallback: все провайдеры unavailable "
                "(TTL ещё не истёк); ждём повторной проверки"
            )
        chain_names = [self._provider_name(p) for p in chain]
        self._log.info(
            "[health] complete: chain=%s active=%s",
            chain_names,
            chain_names[0] if chain_names else "<empty>",
        )
        last_exc: BaseException | None = None
        for provider in chain:
            name = self._provider_name(provider)
            await _probe_briefly(self, name)  # not on the turn's path longer than probe_wait_s (#6336)
            if self._cache.is_unavailable(name):
                continue  # probe just marked it dead
            try:
                provider_settings = self._resolve_settings_for(name, settings)
                self.answered_by = name
                self._log.info("[health] → calling provider=%s", name)
                result = await provider.complete(
                    messages, tools=tools, settings=provider_settings
                )
                # Issue #2718: a successful call cancels any in-flight
                # transient-failure streak for this provider. (Quota /
                # auth resets happen inside ``_handle_failure`` on a
                # *different* failure class, so they don't touch the
                # counter we're clearing here.)
                self._cache.reset_transient_streak(name)
                self._log.info("[health] ← answered by provider=%s", name)
                return result
            except Exception as exc:  # noqa: BLE001 — any provider error ⇒ next
                last_exc = exc
                self._handle_failure(name, exc)
        if last_exc is not None:
            raise last_exc
        raise ProviderError("health-aware-fallback: chain exhausted without result")

    async def stream(
        self,
        messages: Iterable[LLMMessage],
        *,
        tools: Iterable[Mapping[str, Any]] = (),
        settings: LLMSettings | None = None,
    ) -> AsyncIterator[LLMChunk]:
        """Stream a completion, skipping providers marked unavailable.

        Mirrors the reactive wrapper's semantics: if a provider fails
        before/while streaming, the next healthy provider takes over.
        """
        chain = self._build_chain()
        if not chain:
            raise ProviderError(
                "health-aware-fallback: все провайдеры unavailable "
                "(TTL ещё не истёк); ждём повторной проверки"
            )
        chain_names = [self._provider_name(p) for p in chain]
        self._log.info(
            "[health] stream: chain=%s active=%s",
            chain_names,
            chain_names[0] if chain_names else "<empty>",
        )
        last_exc: BaseException | None = None
        for provider in chain:
            name = self._provider_name(provider)
            await _probe_briefly(self, name)  # not on the turn's path longer than probe_wait_s (#6336)
            if self._cache.is_unavailable(name):
                continue
            try:
                provider_settings = self._resolve_settings_for(name, settings)
                self.answered_by = name
                self._log.info("[health] → streaming from provider=%s", name)
                async for chunk in provider.stream(
                    messages, tools=tools, settings=provider_settings
                ):
                    yield chunk
                # Issue #2718: same as ``complete`` — the stream
                # completed without an error, so any transient-failure
                # streak for this provider is cleared.
                self._cache.reset_transient_streak(name)
                self._log.info("[health] ← stream finished by provider=%s", name)
                return
            except Exception as exc:  # noqa: BLE001 — any provider error ⇒ next
                last_exc = exc
                self._handle_failure(name, exc)
                # 🔴 FIX (live 12.08): диагностический лог — видно КУДА
                # идёт fallback после падения провайдера. Без этого лога
                # «тишина и от робота и от лога» — непонятно, пробовал ли
                # fallback вообще следующий провайдер.
                try:
                    idx = chain.index(provider)
                    remaining = [self._provider_name(p) for p in chain[idx + 1:]]
                except ValueError:
                    remaining = []
                if remaining:
                    self._log.info(
                        "[health] provider=%s FAILED → trying next: %s",
                        name, remaining,
                    )
                else:
                    self._log.warning(
                        "[health] provider=%s FAILED → NO more providers in chain!",
                        name,
                    )
        if last_exc is not None:
            raise last_exc
        raise ProviderError("health-aware-fallback: chain exhausted without stream")

    async def aclose(self) -> None:
        """Close every provider in the chain. Idempotent per provider."""
        for provider in self._providers:
            try:
                await provider.aclose()
            except Exception as exc:  # noqa: BLE001 — best-effort close
                self._log.debug(
                    "health-aware-fallback: aclose(%s) raised %r; ignoring",
                    self._provider_name(provider),
                    exc,
                )



async def _probe_briefly(wrapper: HealthAwareFallbackLLM, name: str) -> None:
    """Balance probe of ``name`` (:meth:`HealthAwareFallbackLLM._probe`) for a call, but no longer than
    ``probe_wait_s`` (:data:`PROBE_WAIT_S`, rob_box_project#6336): a probe that is not done by then keeps running in the
    background and stores its verdict in the cache - the next call sees it; this call goes on with the provider
    unchecked. One probe per provider at a time: a call while it runs waits for the same probe. A probe is started only
    when it would run at all (a checker exists and the record is ``UNKNOWN``). A module function, not a method: the
    wrapper class stays within ``class_budget``."""
    task = wrapper._probing.get(name)
    if task is None:
        if name not in wrapper._checkers or wrapper._cache.status(name) != ProviderStatus.UNKNOWN:
            return
        task = asyncio.ensure_future(wrapper._probe(name))
        wrapper._probing[name] = task
        task.add_done_callback(lambda done: _probe_done(wrapper, name, done))
    await asyncio.wait({task}, timeout=wrapper._probe_wait_s)
    if not task.done():
        wrapper._log.info(
            "[health] provider=%s balance probe still running after %.1fs — calling it unchecked",
            name,
            wrapper._probe_wait_s,
        )


def _probe_done(wrapper: HealthAwareFallbackLLM, name: str, task: Any) -> None:
    """The probe is over: forget it (the next expiry starts a new one) and collect its error, if any, so that a
    background task never ends with an unretrieved exception."""
    wrapper._probing.pop(name, None)
    if not task.cancelled() and task.exception() is not None:
        wrapper._log.warning("[health] provider=%s balance probe failed: %r", name, task.exception())

__all__ = [
    "ProviderStatus",
    "HealthRecord",
    "HealthCache",
    "HealthAwareFallbackLLM",
    "check_deepseek_balance",
    "is_quota_exhausted",
    "is_auth_failure",
    "DEFAULT_HEALTH_TTL_S",
    "PROBE_WAIT_S",
    "TRANSIENT_TTL_S",
    "TRANSIENT_TTL_STEPS",
    "QUOTA_EXHAUSTED_HINTS",
]

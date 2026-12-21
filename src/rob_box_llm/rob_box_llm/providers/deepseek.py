"""Concrete providers for the OpenAI-compatible APIs rob_box talks to.

Both DeepSeek and MiMo speak the OpenAI Chat Completions protocol, so the
implementation is shared via ``_OpenAICompatibleProvider`` below. Each public
class is just a thin wrapper that locks in the right `base_url`, `default_model`
and `name`.

We deliberately do NOT touch the existing `ProviderManager` in
``rob_box_voice/llm/provider_manager.py`` — the new module is additive per the
P0 plan ("Что НЕ делаем: не трогаем существующих потребителей, только добавляем
новый модуль"). Migration of existing callers happens in P1.
"""

from __future__ import annotations

import base64
import copy
import dataclasses
import json
import logging
import os
from types import MappingProxyType
from typing import Any, AsyncIterator, Iterable, Mapping, Optional, Union

from openai import (
    APIConnectionError,
    APIStatusError,
    APITimeoutError,
    AsyncOpenAI,
    AuthenticationError,
)
from openai import Timeout as _SdkTimeout

from rob_box_llm.errors import (
    AuthError,
    CapabilityUnavailableError,
    ContentFilterError,
    ProviderError,
    RateLimitError,
    TimeoutError,
)
from rob_box_llm.http_keepalive import sdk_http_client
from rob_box_llm.provider import (
    ImagePart,
    LLMChunk,
    LLMMessage,
    LLMProvider,
    LLMResponse,
    LLMSettings,
    ProviderCapabilities,
    TextPart,
    ToolCall,
)

_log = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------


def _image_part_to_openai(part: ImagePart) -> dict[str, Any]:
    """Render an ``ImagePart`` as an OpenAI ``image_url`` content block.

    Bytes are base64-encoded into a ``data:`` URL. String sources are passed
    through unchanged (assumed to already be ``http(s)://`` or ``data:...``).
    ``detail`` is forwarded only when it is not the default — this keeps the
    wire format minimal for callers that don't care.
    """
    if isinstance(part.source, bytes):
        b64 = base64.b64encode(part.source).decode("ascii")
        url = f"data:{part.media_type};base64,{b64}"
    else:
        url = part.source

    image_url: dict[str, Any] = {"url": url}
    if part.detail != "default":
        image_url["detail"] = part.detail
    return {"type": "image_url", "image_url": image_url}


def _content_to_openai(content: Any) -> Any:
    """Translate our ``MessageContent`` into the OpenAI wire format.

    Plain strings pass through. Tuples of ``TextPart``/``ImagePart`` become
    the OpenAI content-parts list. ``tool`` messages that go through this
    function still arrive as plain strings (their payload lives in
    ``tool_result.content``), so this branch is not exercised for them.
    """
    if isinstance(content, str):
        return content
    out: list[dict[str, Any]] = []
    for part in content:
        if isinstance(part, TextPart):
            out.append({"type": "text", "text": part.text})
        elif isinstance(part, ImagePart):
            out.append(_image_part_to_openai(part))
        else:  # pragma: no cover — guarded by the type alias
            raise TypeError(f"Unsupported message part: {part!r}")
    return out


def _to_openai_messages(messages: Iterable[LLMMessage]) -> list[dict[str, Any]]:
    """Translate our value objects into OpenAI Chat-Completions dicts."""
    out: list[dict[str, Any]] = []
    for msg in messages:
        if msg.role == "tool" and msg.tool_result is not None:
            out.append(
                {
                    "role": "tool",
                    "tool_call_id": msg.tool_result.tool_call_id,
                    "content": msg.tool_result.content,
                }
            )
            continue

        m: dict[str, Any] = {
            "role": msg.role,
            "content": _content_to_openai(msg.content),
        }
        if msg.name:
            m["name"] = msg.name
        if msg.tool_calls:
            m["tool_calls"] = [
                {
                    "id": tc.id,
                    "type": "function",
                    "function": {
                        "name": tc.name,
                        "arguments": _json_dumps(tc.arguments),
                    },
                }
                for tc in msg.tool_calls
            ]
        out.append(m)
    return out


def _json_dumps(obj: Any) -> str:  # local to avoid hard json dep at module load
    import json
    from types import MappingProxyType

    # ``ToolCall.arguments`` is frozen into a ``MappingProxyType`` in
    # ``provider.ToolCall.__post_init__`` so the dataclass stays truly
    # immutable. ``json.dumps`` does not know how to serialise proxy
    # views (it raises ``TypeError: Object of type MappingProxyType is
    # not JSON serializable``), so unwrap to a plain ``dict`` first.
    # Same applies to any other read-only mapping view that might arrive
    # (e.g. ``types.MappingProxyType`` returned by ``Mapping`` subclasses
    # in tests). Nested proxies are handled by ``json.dumps`` itself
    # because the unwrap creates a fully mutable plain-dict tree.
    if isinstance(obj, MappingProxyType):
        obj = dict(obj)
    return json.dumps(obj, ensure_ascii=False)


def _map_exception(exc: Exception, *, provider: str) -> ProviderError:
    """Map the openai SDK exception tree onto our domain errors."""
    if isinstance(exc, AuthenticationError):
        return AuthError(str(exc), provider=provider)
    if isinstance(exc, APITimeoutError):
        return TimeoutError(str(exc), provider=provider)
    if isinstance(exc, APIConnectionError):
        # Connection-level failure — also a "try again later" condition.
        return TimeoutError(str(exc), provider=provider)
    if isinstance(exc, APIStatusError):
        status = getattr(exc, "status_code", None)
        body = getattr(exc, "body", None) or {}
        # OpenAI uses 429 for rate-limit; some providers also surface quota
        # limits as 403. We treat both as RateLimitError.
        if status in (429, 403):
            return RateLimitError(f"{status}: {body}", provider=provider)
        # 400 with content_filter / content_policy is the OpenAI shape; some
        # providers put it on 422 / 451. Heuristic: look for the keywords.
        text = (body.get("error", {}).get("message", "") if isinstance(body, dict) else str(body)).lower()
        if "content" in text and ("filter" in text or "policy" in text or "safety" in text):
            return ContentFilterError(f"{status}: {body}", provider=provider)
        return ProviderError(f"{status}: {body}", provider=provider)
    return ProviderError(str(exc), provider=provider)


# ---------------------------------------------------------------------------
# Shared base
# ---------------------------------------------------------------------------


def _trace_llm_request(
    messages: Iterable[Any],
    tools: Iterable[Mapping[str, Any]],
    *,
    provider: str,
    stream: bool,
    thinking: str = "",
) -> None:
    """Dump the FULL context the model sees to stderr (docker logs).

    Enabled by ``ROBOT_LLM_VERBOSE`` (default ``1`` = always on). Written to
    stderr because rclpy owns stdout formatting and python ``logging`` from
    library code does not reach ``docker logs`` in this image.

    Extracted from :meth:`_OpenAICompatibleProvider.complete` (live 01.09):
    the dump existed ONLY on the ``complete()`` path, while dialog_node
    always streams (see ``[health] -> streaming from provider=...``). Every
    production turn was therefore invisible: the music guard logged
    ``tools=[]`` but nothing showed WHAT history and WHICH tool surface the
    model had been given.
    """
    if os.environ.get("ROBOT_LLM_VERBOSE", "1") != "1":
        return
    import sys as _sys

    mode = "stream" if stream else "complete"
    # Issue #3220 — по этой строке на живом прогоне видно, какие ходы думали.
    thinking_part = f" thinking={thinking}" if thinking else ""
    _sys.stderr.write(
        f"\U0001f50e LLM REQUEST START provider={provider} mode={mode}{thinking_part}\n"
    )
    for i, m in enumerate(messages):
        role = getattr(m, "role", "?")
        content = getattr(m, "content", "")
        if isinstance(content, list):
            content = json.dumps(content, ensure_ascii=False)[:500]
        else:
            content = str(content)[:500]
        tc = getattr(m, "tool_calls", None)
        tc_str = ""
        if tc:
            try:
                tc_str = " tool_calls=" + json.dumps(
                    [{"name": t.name, "args": t.arguments} for t in tc],
                    ensure_ascii=False)[:400]
            except Exception:  # noqa: BLE001 — a trace must never break a turn
                tc_str = f" tool_calls={tc!r}"[:400]
        _sys.stderr.write(f"  [{i}] {role}: {content!r}{tc_str}\n")
    tools = tuple(tools)
    if tools:
        _sys.stderr.write("  tools(" + str(len(tools)) + "): " + ", ".join(
            t.get("function", {}).get("name", "?") for t in tools) + "\n")
    else:
        _sys.stderr.write("  tools(0): <NONE PASSED>\n")
    _sys.stderr.write("\U0001f50e LLM REQUEST END\n")
    _sys.stderr.flush()


def sdk_timeout(value: Any) -> Any:
    """Timeout in the type the installed OpenAI SDK accepts.

    A number or ``None`` passes through. A per-phase timeout object is rebuilt as ``openai.Timeout`` - the type of the
    HTTP library this SDK is built on. OpenAI SDK 3 moved from ``httpx`` to ``httpx2``, and ``httpx2`` 2.18 rejects a
    foreign ``httpx.Timeout`` (``TypeError: Invalid timeout: expected … httpx2.Timeout, got httpx.Timeout``). The
    providers and their callers build per-phase timeouts with ``httpx.Timeout`` (MiniMax ``DEFAULT_TIMEOUT``, the
    harness wrapper), so with such an ``httpx2`` no LLM client could be constructed at all (rob_box_project#6302:
    found on Python 3.14, where a fresh install took ``httpx2`` 2.18.1). It does not depend on the Python version: the
    robot on 3.10 runs SDK 3.69 on ``httpx2`` 2.14, which still took the foreign type and honoured its phases
    (checked 19.12.2026), and would break the same way on the next fresh install. On an ``httpx`` SDK (1-2)
    ``openai.Timeout`` is ``httpx.Timeout`` and nothing changes."""
    if value is None or isinstance(value, (int, float, _SdkTimeout)):
        return value
    phases = {name: getattr(value, name, None) for name in ("connect", "read", "write", "pool")}
    return _SdkTimeout(**phases)


class _OpenAICompatibleProvider(LLMProvider):
    """Shared implementation for any OpenAI Chat-Completions compatible API."""

    # Subclasses set ``_CAPABILITIES`` to advertise what they support.
    _CAPABILITIES: ProviderCapabilities = ProviderCapabilities(
        text=True,
        streaming_text=True,
        tools=True,
        # 🔴 FIX (live 06.08): streaming_tools=True — OpenAI-совместимый API
        # DeepSeek/MiniMax стримит tool-call deltas (id/name/arguments
        # фрагментами), stream() теперь агрегирует их в ToolCall.
        streaming_tools=True,
        image_input=False,
        # ADR-0150 §4.5. Base for every OpenAI-compatible adapter: nothing
        # beyond plain tools is assumed; adapters that measured more override.
        tool_choice=False,
        json_mode=False,
        structured_output=False,
        thinking=False,
        max_context_tokens=0,
    )
    #: Поля ``extra_body`` каждого запроса адаптера (``LLMSettings.extra`` их не перекрывает).
    _ALWAYS_BODY: Mapping[str, Any] = MappingProxyType({})

    def __init__(
        self,
        *,
        name: str,
        base_url: str,
        default_model: str,
        api_key: Optional[str] = None,
        # Accept either a bare ``float`` (all phases) or a per-phase
        # :class:`httpx.Timeout` — see ``MiniMaxProvider.DEFAULT_TIMEOUT``
        # for the BLK-5 rationale (per-phase defaults are needed so a
        # DNS/TLS hang on the connect phase doesn't burn the whole
        # 30 s budget). OpenAI's ``AsyncOpenAI(timeout=...)`` accepts
        # both shapes natively, so we pass through unchanged.
        timeout: Union[float, "httpx.Timeout", None] = 30.0,
        client: Optional[AsyncOpenAI] = None,
        # Issue #2939: ``None`` — дефолт SDK (2 скрытых ретрая); harness
        # передаёт 0, чтобы ретраи были только свои, видимые в логе.
        max_retries: Optional[int] = None,
    ) -> None:
        self.name = name
        self._base_url = base_url
        self._default_model = default_model
        if client is not None:
            self._client = client
        else:
            extra: dict[str, Any] = {}
            if max_retries is not None:
                extra["max_retries"] = max_retries
            self._client = AsyncOpenAI(
                base_url=base_url,
                api_key=api_key or "no-key-configured",
                timeout=sdk_timeout(timeout),  # per-phase httpx.Timeout → the SDK's own type (httpx2 on SDK 3)
                # rob_box_project#6719: соединение держим между ходами (сервер — не меньше 130 с), не 5 с SDK;
                # None (в SDK нет нужных имён) — SDK строит свой клиент, как до правки
                http_client=sdk_http_client(),
                **extra,
            )

    # -- capability introspection -----------------------------------------

    @property
    def capabilities(self) -> ProviderCapabilities:
        return self._CAPABILITIES

    # -- helpers -----------------------------------------------------------

    def _require_capability_for_messages(
        self,
        messages: Iterable[LLMMessage],
        settings: LLMSettings | None,
        tools: Iterable[Mapping[str, Any]],
        *,
        stream: bool,
    ) -> None:
        """Refuse the request early if the provider / model can't fulfil it.

        Image input is checked against ``capabilities_for(model)``. Tool-call
        support is checked at the adapter level (always True today, kept here
        so a future text-only cheap model can opt out). Streaming tool calls
        are not yet implemented in the wire-format adapter and are gated
        explicitly so callers don't silently lose tool calls mid-stream.
        """
        caps = self.capabilities_for(settings.model if settings is not None else None)
        # Image input.
        needs_image = any(
            isinstance(part, ImagePart) for msg in messages if not isinstance(msg.content, str) for part in msg.content
        )
        if needs_image and not caps.image_input:
            raise CapabilityUnavailableError(
                f"{self.name}: image input not supported for "
                f"model={settings.model if settings else self._default_model!r}",
                provider=self.name,
            )
        # Tools.
        if tools and not caps.tools:
            raise CapabilityUnavailableError(
                f"{self.name}: tool calling not supported by this adapter",
                provider=self.name,
            )
        # Streaming.
        if stream and not caps.streaming_text:
            raise CapabilityUnavailableError(
                f"{self.name}: streaming text not supported by this adapter",
                provider=self.name,
            )
        if stream and tools and not caps.streaming_tools:
            raise CapabilityUnavailableError(
                f"{self.name}: streaming tool calls not supported yet — " "use complete() for tool requests",
                provider=self.name,
            )

    def _build_kwargs(
        self,
        messages: Iterable[LLMMessage],
        tools: Iterable[Mapping[str, Any]],
        settings: LLMSettings | None,
        *,
        stream: bool,
    ) -> dict[str, Any]:
        s = settings or LLMSettings()
        kwargs: dict[str, Any] = {
            "model": s.model or self._default_model,
            "messages": _to_openai_messages(messages),
            "stream": stream,
        }
        if stream:
            # Без этого OpenAI-совместимый стрим не присылает usage вообще,
            # и размер промпта приходится оценивать эвристикой. Провайдер,
            # который опции не знает, её игнорирует — поэтому спрашиваем
            # всегда, а отсутствие usage обрабатываем как "неизвестно".
            kwargs["stream_options"] = {"include_usage": True}
        if s.temperature is not None:
            kwargs["temperature"] = s.temperature
        if s.max_tokens is not None:
            kwargs["max_tokens"] = s.max_tokens
        if s.stop:
            kwargs["stop"] = list(s.stop)
        if s.tool_choice is not None:
            kwargs["tool_choice"] = s.tool_choice
        # 🔴 FIX (live 06.08): кастомные поля провайдеров — через extra_body,
        # НЕ в kwargs! OpenAI SDK строго типизирован: create(thinking=...) →
        # TypeError → AgentCore error → «задумался» (коммит b5879b79).
        # Поля, которые адаптер шлёт всегда (DeepSeek V4 — выключить размышления, #3798).
        # Глубокая копия: запрос не делит изменяемые словари с константой класса.
        extra_body: dict[str, Any] = copy.deepcopy(dict(self._ALWAYS_BODY))
        # s.extra (в т.ч. MiniMax thinking={"type":"disabled"} из
        # DEFAULT_THINKING_POLICY) — тоже кастомные поля → extra_body.
        if s.extra:
            for k, v in s.extra.items():
                extra_body.setdefault(k, v)
        if extra_body:
            kwargs["extra_body"] = extra_body
        if tools:
            kwargs["tools"] = [dict(t) for t in tools]
        return kwargs

    @staticmethod
    def _usage_from(resp: Any) -> dict[str, int]:
        u = getattr(resp, "usage", None)
        if u is None:
            return {}
        out: dict[str, int] = {}
        for attr in ("prompt_tokens", "completion_tokens", "total_tokens"):
            v = getattr(u, attr, None)
            if isinstance(v, int):
                out[attr] = v
        return out

    def _post_process_response(self, resp: Any) -> Any:
        """Hook for provider-specific response-level error mapping.

        Default: identity. MiniMax uses this to surface the in-body
        ``base_resp.status_code`` envelope; other providers can override.
        MUST raise a typed ``ProviderError`` subclass when the call should be
        considered failed, even though the HTTP layer returned 200.
        """
        return resp

    # -- complete ----------------------------------------------------------

    async def complete(
        self,
        messages: Iterable[LLMMessage],
        *,
        tools: Iterable[Mapping[str, Any]] = (),
        settings: LLMSettings | None = None,
    ) -> LLMResponse:
        # BLK-4: freeze iterables on entry. ``_require_capability_for_messages``
        # iterates ``messages`` (any() over image parts) and ``_build_kwargs``
        # iterates both again. A one-shot generator would be empty on the
        # second pass, sending messages=[] to the SDK → 400 / empty reply.
        # tuple() is O(n) memory and removes the whole class of bugs.
        messages = tuple(messages)
        tools = tuple(tools)
        self._require_capability_for_messages(messages, settings, tools, stream=False)
        kwargs = self._build_kwargs(messages, tools, settings, stream=False)
        _trace_llm_request(
            messages, tools, provider=self.name, stream=False, thinking=_thinking_label(kwargs)
        )
        try:
            resp = await self._client.chat.completions.create(**kwargs)
        except Exception as exc:  # noqa: BLE001 — convert to our domain errors
            raise _map_exception(exc, provider=self.name) from exc
        self._post_process_response(resp)
        if os.environ.get("ROBOT_LLM_VERBOSE", "1") == "1":
            import sys as _sys
            try:
                ch = resp.choices[0] if resp.choices else None
                msg = ch.message if ch else None
                content = msg.content if msg else ""
                _sys.stderr.write(
                    f"🔎 LLM RESPONSE: content={str(content)[:500]!r} "
                    f"finish={ch.finish_reason if ch else None} "
                    f"tool_calls={[(tc.function.name, str(tc.function.arguments)[:200]) for tc in (msg.tool_calls if msg and msg.tool_calls else [])]!r}\n"
                )
                _sys.stderr.flush()
            except Exception as exc:  # noqa: BLE001
                _sys.stderr.write(f"🔎 LLM RESPONSE (log failed): {exc}\n")

        choice = resp.choices[0] if resp.choices else None
        content = choice.message.content if choice and choice.message else ""
        tool_calls: tuple[ToolCall, ...] = ()
        # Issue #1899: reset the verdict BEFORE we start parsing so a
        # non-streaming ``complete()`` call after a streaming one cannot
        # inherit a stale True from the previous turn.
        global _LAST_SAFE_JSON_TRUNCATED
        _LAST_SAFE_JSON_TRUNCATED = False
        if choice and choice.message and choice.message.tool_calls:
            tool_calls = tuple(
                ToolCall(
                    id=tc.id,
                    name=tc.function.name,
                    arguments=_safe_json(tc.function.arguments),
                )
                for tc in choice.message.tool_calls
                if tc.function
            )
        finish = choice.finish_reason if choice else None
        return LLMResponse(
            content=content or "",
            tool_calls=tool_calls,
            finish_reason=finish,
            usage=self._usage_from(resp),
            raw=resp,
            truncated_tool_args=_LAST_SAFE_JSON_TRUNCATED,
        )

    # -- stream ------------------------------------------------------------

    async def stream(
        self,
        messages: Iterable[LLMMessage],
        *,
        tools: Iterable[Mapping[str, Any]] = (),
        settings: LLMSettings | None = None,
    ) -> AsyncIterator[LLMChunk]:
        # BLK-4: see note in ``complete()`` — iterables are consumed twice
        # (_require_capability_for_messages then _build_kwargs), so a
        # generator would be empty on the second pass.
        messages = tuple(messages)
        tools = tuple(tools)
        self._require_capability_for_messages(messages, settings, tools, stream=True)
        kwargs = self._build_kwargs(messages, tools, settings, stream=True)
        _trace_llm_request(
            messages, tools, provider=self.name, stream=True, thinking=_thinking_label(kwargs)
        )
        try:
            stream_obj = await self._client.chat.completions.create(**kwargs)
        except Exception as exc:  # noqa: BLE001
            raise _map_exception(exc, provider=self.name) from exc

        # 🔴 FIX (live 06.08): streaming tool-call aggregation (DeepSeek/
        # MiniMax OpenAI-compatible APIs stream tool arguments token-by-token,
        # e.g. '{"lo' + 'cat' + 'ion": "Tok' + 'yo"} — MUST concatenate before
        # json.loads). Also ignore delta.reasoning_content (thinking models
        # stream inner thoughts first). Previously streaming_tools=False —
        # callers had to use complete() and lost ~20s latency on the first
        # turn (MiniMax cold start + full non-streamed response).
        pending: dict[int, dict] = {}  # index -> {id, name, arguments}
        # ``usage`` прилетает ОТДЕЛЬНЫМ финальным чанком уже ПОСЛЕ чанка с
        # finish_reason, и у него ``choices == []``. Поэтому на finish
        # нельзя делать return — иначе учёт токенов теряется всегда.
        # Дочитываем поток до конца и отдаём терминальный чанк после цикла.
        finish_reason: str | None = None
        usage: dict[str, int] = {}
        async for event in stream_obj:
            self._post_process_response(event)
            event_usage = self._usage_from(event)
            if event_usage:
                usage = event_usage
            choice = event.choices[0] if event.choices else None
            delta = choice.delta if choice else None
            finish = getattr(choice, "finish_reason", None)
            if delta is not None:
                text_chunk = _content_chunk(delta)
                if text_chunk is not None:
                    yield text_chunk
                # Aggregate tool-call deltas by index (OpenAI wire format).
                dtool_calls = getattr(delta, "tool_calls", None)
                if dtool_calls:
                    for tc in dtool_calls:
                        idx = getattr(tc, "index", 0) or 0
                        slot = pending.setdefault(idx, {"id": "", "name": "", "arguments": ""})
                        if getattr(tc, "id", None):
                            slot["id"] = tc.id
                        fn = getattr(tc, "function", None)
                        if fn is not None:
                            if getattr(fn, "name", None):
                                slot["name"] += fn.name
                            if getattr(fn, "arguments", None):
                                slot["arguments"] += fn.arguments
            if finish and finish_reason is None:
                finish_reason = finish
                # Issue #1899: reset the verdict right before we start
                # emitting tool-call deltas so we only flag truncations
                # detected WITHIN this stream (not stale values from
                # earlier turns).
                global _LAST_SAFE_JSON_TRUNCATED
                _LAST_SAFE_JSON_TRUNCATED = False
                # Emit fully-assembled tool calls; the terminal chunk waits
                # until the stream is drained so it can carry ``usage``.
                for idx in sorted(pending):
                    slot = pending[idx]
                    name = slot["name"]
                    if not name:
                        continue
                    args = _safe_json(slot["arguments"])
                    yield LLMChunk(
                        content_delta="",
                        tool_call_delta=ToolCall(id=slot["id"] or f"call_{idx}", name=name, arguments=args),
                        finish_reason=None,
                    )
        if finish_reason is not None:
            yield LLMChunk(
                content_delta="",
                finish_reason=finish_reason,
                usage=usage or None,
                # Issue #1899: surface the truncation verdict on the
                # terminal chunk so ``agent_core._stream_response`` can
                # aggregate it into ``LLMResponse.truncated_tool_args``.
                # Without this, the broken ``{}`` arguments would reach
                # the executor and trigger ``ToolValidationError`` plus
                # a +6 s redundant agent-loop retry.
                truncated_tool_args=_LAST_SAFE_JSON_TRUNCATED,
            )
        return

    async def aclose(self) -> None:
        # Idempotent — safe to call multiple times from ``finally`` blocks.
        # The underlying client exposes either ``is_closed`` (real
        # AsyncOpenAI) or ``closed`` (fake / test doubles). Without the
        # guard, a second ``aclose()`` after the client has already been
        # closed raises RuntimeError, which masks the real exception in
        # teardown paths.
        already_closed: bool = (
            getattr(self._client, "is_closed", False)
            or getattr(self._client, "closed", False)
        )
        if not already_closed:
            await self._client.close()


def _thinking_label(kwargs: Mapping[str, Any]) -> str:
    """Что ушло в запросе про thinking — для строки ``LLM REQUEST START`` (#3220).

    ``model-default`` — поля нет (MiniMax думает сам, adaptive).
    """
    body = kwargs.get("extra_body") or {}
    parts: list[str] = []
    if "thinking" in body:
        parts.append(json.dumps(body["thinking"], ensure_ascii=False, sort_keys=True))
    elif "enable_thinking" in body:
        parts.append(f"enable_thinking={body['enable_thinking']}")
    # Глубина рассуждения (MiniMax-M3.1-Flash, у которой thinking не выключить):
    # без неё в логе «model-default» врал бы про дефолт модели — max.
    if "reasoning_effort" in body:
        parts.append(f"reasoning_effort={body['reasoning_effort']}")
    return " ".join(parts) or "model-default"


def _content_chunk(delta: Any) -> Optional[LLMChunk]:
    """Текстовый чанк стрима из дельты или ``None``.

    Issue #3220: рассуждение в отдельном поле (``reasoning_content`` /
    ``reasoning_details``) текстом не отдаём, но пустой чанк говорит
    «провайдер жив»: first-chunk-гуард #2718 иначе ждал бы первого слова
    ответа и рубил ход с thinking на 10-й секунде.
    """
    dcontent = getattr(delta, "content", None)
    if dcontent:
        return LLMChunk(content_delta=dcontent, finish_reason=None)
    if _is_reasoning_delta(delta):
        return LLMChunk(content_delta="", finish_reason=None)
    return None


def _is_reasoning_delta(delta: Any) -> bool:
    """Дельта несёт только рассуждение (``reasoning_content`` / ``reasoning_details``).

    Issue #3220. Строки и списки — да; всё прочее (``None``, моки) — нет.
    """
    for attr in ("reasoning_content", "reasoning_details"):
        value = getattr(delta, attr, None)
        if isinstance(value, (str, list)) and value:
            return True
    return False


def _safe_json(raw: Any) -> dict[str, Any]:
    """Parse a tool-call ``arguments`` JSON payload defensively.

    Issue #1899: the previous version returned ``{}`` on ANY parse error.
    For ``finish_reason="length"`` that is the worst possible outcome —
    the model was cut off mid-arguments JSON, ``{}`` reaches the tool
    executor as valid input, validation rejects it, and the agent loop
    spends ~6 s retrying with the same broken request.

    The heuristic distinguishes three cases:

    * **valid JSON**  → return the parsed dict.
    * **truncated**   → the input looks like an unfinished JSON object
      (most common shape: ends inside a string value or after a ``,``
      with no closing brace — typical of stream cut on ``max_tokens``).
      Return ``{}`` AND log a clearly-tagged warning so callers know
      the empty dict is the parser's last resort, not the model's
      intent.
    * **junk**        → the input is structurally broken in a way that
      cannot be a truncation (e.g. random garbage, a leaked prompt
      fragment with mismatched braces). Return ``{}`` with a normal
      warning — the caller cannot recover either way.

    To avoid leaking the new shape across the whole module while still
    letting ``stream``/``complete`` distinguish "truncated" from
    "junk", we expose the truncation verdict via a module-level
    "last call" sentinel — ``_LAST_SAFE_JSON_TRUNCATED``. Both call
    sites (``complete`` and ``stream``) read it right after invoking
    ``_safe_json`` and propagate the flag into the public
    ``LLMResponse``/``LLMChunk`` payload via ``truncated_tool_args``.
    This is intentionally narrow: only ONE thread/process hits the
    provider at a time per agent_core turn, and the verdict is read
    immediately after parsing on the same line.
    """
    # Issue #1899 — clear the verdict on every entry so a successful
    # parse on this call cannot inherit ``True`` from a previous one.
    global _LAST_SAFE_JSON_TRUNCATED
    _LAST_SAFE_JSON_TRUNCATED = False

    if isinstance(raw, dict):
        return raw
    if not isinstance(raw, str) or not raw:
        return {}
    import json

    # Fast path: well-formed JSON.
    try:
        return json.loads(raw)
    except Exception:  # noqa: BLE001 — re-classified below
        pass
    whole = _object_before_extra_closers(raw)
    if whole is not None:
        return whole

    # Truncation heuristic — apply only when the input is "JSON-ish"
    # (starts with ``{`` or ``[``) AND lacks a matching closer at the
    # end. This is the exact shape DeepSeek/MiniMax produce when the
    # stream is cut on ``max_tokens`` while still emitting arguments.
    stripped = raw.strip()
    looks_like_object = stripped.startswith("{")
    looks_like_array = stripped.startswith("[")
    has_closing_brace = stripped.endswith("}")
    has_closing_bracket = stripped.endswith("]")
    truncated = (looks_like_object and not has_closing_brace) or (
        looks_like_array and not has_closing_bracket
    )

    if truncated:
        _LAST_SAFE_JSON_TRUNCATED = True
        _log.warning(
            "TRUNCATED_TOOL_ARGS: tool-call arguments JSON cut off "
            "(finish_reason='length' likely). len=%d tail=%r",
            len(raw),
            raw[-80:],
        )
    else:
        _log.warning("Could not parse tool-call arguments JSON: %r", raw)
    return {}


def _object_before_extra_closers(raw: str) -> dict | None:
    """Целый JSON-объект, за которым только лишние закрывающие скобки (n903 марафона-9 04.11: DeepSeek закрыл
    ``expression`` на одну ``}`` больше — аргументы ``command`` стали ``{}``, ход «Не понял»). Объект уже закрыт
    сам, хвост из ``}``/``]`` ничего не значит; прочий хвост — не наш случай, ``None``."""
    try:
        obj, end = json.JSONDecoder().raw_decode(raw.lstrip())
    except ValueError:
        return None
    tail = raw.lstrip()[end:]
    if isinstance(obj, dict) and tail.strip() and not tail.strip().strip("}]").strip():
        _log.warning("tool-call arguments JSON: отброшены лишние закрывающие скобки %r", tail.strip())
        return obj
    return None


# Issue #1899 — module-level flag set by ``_safe_json`` when the input
# looked like a truncated JSON object/array. Cleared on every entry to
# ``_safe_json`` so a successful parse does NOT inherit a stale True
# from a previous turn. Read by the two call sites right after parsing.
_LAST_SAFE_JSON_TRUNCATED: bool = False


# ---------------------------------------------------------------------------
# Public provider classes
# ---------------------------------------------------------------------------


class DeepSeekProvider(_OpenAICompatibleProvider):
    """DeepSeek Chat (OpenAI-compatible).

    Default base URL: ``https://api.deepseek.com``.
    Default model:    ``deepseek-flash`` - постоянное имя DeepSeek для их текущей Flash (с 14.12.2026 -
    DeepSeek-V4.1-Flash-1214). Прежнее ``deepseek-v4-flash`` DeepSeek принимает лишь временно, переадресуя на неё же
    (api-docs.deepseek.com, «Models & Pricing»; rob_box_project, вопрос владельца 16.12.2026).
    """

    DEFAULT_BASE_URL = "https://api.deepseek.com"
    DEFAULT_MODEL = "deepseek-flash"

    #: Flash думает по умолчанию. ``enable_thinking: false`` её НЕ выключает (замер API 21.10, deepseek-v4-flash, #3798:
    #: ``reasoning_content`` есть), и тогда API отвечает 400 на ``tool_choice="required"`` и на второй запрос хода
    #: после тула («reasoning_content must be passed back»). Выключает ``thinking: {"type": "disabled"}``.
    _ALWAYS_BODY = MappingProxyType({"thinking": {"type": "disabled"}})  # тело JSON-ом: внутри обычный dict

    # ADR-0150 §4.5: DeepSeek honours ``tool_choice`` and ``json_object``
    # response_format (api-docs.deepseek.com). No JSON-schema structured
    # output; reasoning is switched off on every request (``_ALWAYS_BODY``), so ``thinking=False`` and
    # ``tool_choice=True`` are honest (#3798); 128K context.
    _CAPABILITIES = dataclasses.replace(
        _OpenAICompatibleProvider._CAPABILITIES,
        tool_choice=True,
        json_mode=True,
        max_context_tokens=128_000,
    )

    def __init__(
        self,
        *,
        base_url: str = DEFAULT_BASE_URL,
        api_key: Optional[str] = None,
        model: str = DEFAULT_MODEL,
        timeout: float = 30.0,
        client: Optional[AsyncOpenAI] = None,
    ) -> None:
        super().__init__(
            name="deepseek",
            base_url=base_url,
            default_model=model,
            api_key=api_key,
            timeout=timeout,
            client=client,
        )

"""rob_box_project#6719 — клиенты провайдеров держат простаивающее соединение 100 с, а не 5 с по умолчанию.

Проба 21.12.2026 с ПК владельца: новое соединение к ``api.deepseek.com`` — 6,6–10,8 с, к ``api.minimax.io`` —
10,7–14,6 с, переиспользованное после 130 с простоя — 0,3 с; сервер простаивающее соединение раньше 130 с не закрывает.
Проверяем, что срок доходит до пула соединений у каждого клиента: базовая озвучка, MiniMax TTS, MiniMax STT,
OpenAI-совместимые LLM (DeepSeek, MiMo) — и что без нужных имён в SDK провайдер строится, как до правки.
"""

from __future__ import annotations

import asyncio
import builtins

import pytest

from rob_box_llm import http_keepalive
from rob_box_llm.http_keepalive import DEFAULT_KEEPALIVE_EXPIRY_S, sdk_http_client
from rob_box_llm.providers.deepseek import DeepSeekProvider, _OpenAICompatibleProvider
from rob_box_llm.providers.minimax_tts import MiniMaxTTSProvider
from rob_box_llm.stt_providers.minimax_provider import MiniMaxSTTProvider
from rob_box_llm.tts_provider_base import BaseTTSProvider


def test_keepalive_is_well_below_what_the_servers_keep():
    """Серверы держат не меньше 130 с (проба 21.12.2026): срок клиента ниже, с запасом, и дольше паузы между репликами."""
    assert 30.0 <= DEFAULT_KEEPALIVE_EXPIRY_S <= 120.0


def test_minimax_tts_client_keeps_the_connection():
    provider = MiniMaxTTSProvider(api_key="test-key", group_id="g")
    client = provider._http_client_factory()
    try:
        assert client._transport._pool._keepalive_expiry == DEFAULT_KEEPALIVE_EXPIRY_S
    finally:
        asyncio.run(client.aclose())


def test_base_tts_default_client_keeps_the_connection():
    """Базовая фабрика — запасной путь для провайдера, который её не переопределил."""
    client = BaseTTSProvider._http_client_factory(MiniMaxTTSProvider(api_key="test-key", group_id="g"))
    try:
        assert client._transport._pool._keepalive_expiry == DEFAULT_KEEPALIVE_EXPIRY_S
    finally:
        asyncio.run(client.aclose())


def test_minimax_stt_client_keeps_the_connection():
    provider = MiniMaxSTTProvider(api_key="test-key")
    client = provider._get_client()
    try:
        assert client._transport._pool._keepalive_expiry == DEFAULT_KEEPALIVE_EXPIRY_S
    finally:
        provider.close()


def test_deepseek_client_keeps_the_connection_and_its_timeout():
    provider = DeepSeekProvider(api_key="x", timeout=30.0)
    try:
        assert provider._client._client._transport._pool._keepalive_expiry == DEFAULT_KEEPALIVE_EXPIRY_S
        assert provider._client.timeout == 30.0  # срок запроса — по-прежнему от провайдера
    finally:
        asyncio.run(provider._client.close())


def test_sdk_connection_limits_other_than_keepalive_are_the_sdks_own():
    from openai._constants import DEFAULT_CONNECTION_LIMITS

    client = sdk_http_client()
    try:
        pool = client._transport._pool
        assert pool._max_connections == DEFAULT_CONNECTION_LIMITS.max_connections
        assert pool._max_keepalive_connections == DEFAULT_CONNECTION_LIMITS.max_keepalive_connections
    finally:
        asyncio.run(client.aclose())


def test_explicit_client_is_used_as_is():
    """Переданный клиент (тесты, харнесс) провайдер не трогает."""
    marker = object()
    provider = _OpenAICompatibleProvider(name="mimo", base_url="http://x", default_model="m", client=marker)
    assert provider._client is marker


def test_sdk_without_the_needed_names_falls_back_to_the_sdk_default(monkeypatch):
    real_import = builtins.__import__

    def without_constants(name, *args, **kwargs):
        if name == "openai._constants":
            raise ImportError("нет в этой версии SDK")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", without_constants)
    assert http_keepalive.sdk_http_client() is None
    provider = DeepSeekProvider(api_key="x", timeout=30.0)  # строится, как до #6719
    try:
        assert provider._client._client._transport._pool._keepalive_expiry == pytest.approx(5.0)
    finally:
        asyncio.run(provider._client.close())

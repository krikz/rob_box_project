"""Сколько HTTP-клиенты провайдеров держат простаивающее соединение (rob_box_project#6719).

httpx по умолчанию закрывает соединение через 5 с простоя (``keepalive_expiry``), OpenAI SDK — тоже
(``openai._constants.DEFAULT_CONNECTION_LIMITS``). Между репликами робота обычно дольше 5 с, и почти каждая озвучка
и каждый ход модели заново делали TCP+TLS: в норме 0,1–0,4 с, а когда путь к иностранным хостам тормозит — 7–15 с
(проба 21.12.2026 с ПК владельца: новое соединение к ``api.deepseek.com`` 6,6–10,8 с, к ``api.minimax.io``
10,7–14,6 с; переиспользованное после 130 с простоя — 0,3 с). Серверы DeepSeek и MiniMax простаивающее соединение
не закрывают раньше 130 с; держим 100 с — с запасом ниже. Закроет сервер раньше — httpcore откроет новое, как прежде.
"""

from __future__ import annotations

from typing import Any, Optional

#: Сколько секунд клиент держит простаивающее соединение к провайдеру.
DEFAULT_KEEPALIVE_EXPIRY_S: float = 100.0


def sdk_http_client() -> Optional[Any]:
    """HTTP-клиент OpenAI SDK с долгим keep-alive или ``None`` — тогда SDK строит свой, как до #6719.

    ``Limits`` — того же HTTP-пакета, на котором стоит установленный SDK (``httpx`` у SDK 1–2, ``httpx2`` у SDK 3:
    чужой тип он отвергает, см. ``providers.deepseek.sdk_timeout``), поэтому берём тип у его же
    ``DEFAULT_CONNECTION_LIMITS``; лимиты соединений — его же, меняется только срок простоя.
    """
    try:
        from openai import DefaultAsyncHttpxClient
        from openai._constants import DEFAULT_CONNECTION_LIMITS as sdk_limits
    except ImportError:
        return None
    limits = type(sdk_limits)(
        max_connections=sdk_limits.max_connections,
        max_keepalive_connections=sdk_limits.max_keepalive_connections,
        keepalive_expiry=DEFAULT_KEEPALIVE_EXPIRY_S,
    )
    return DefaultAsyncHttpxClient(limits=limits)

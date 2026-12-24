"""Закреплённый исходник чужого репозитория для тестов tests/unit: одна загрузка на всех, с повтором.

Часть тестов сверяет наш патч или конфиг с исходником Nav2/geometry2 на закреплённом коммите и берёт файл с
raw.githubusercontent.com. Файл не меняется, а сеть раннера моргает: разовый 5xx, 429 или обрыв красил весь прогон
CI. Здесь три попытки с паузой. Ответ «такого файла нет» (404 и прочие 4xx) повтора не ждёт: это опечатка в пути или
в коммите. Источник недоступен - отказ, а не пропуск: сверка обязана пройти.

Импорт: ``from tests.unit.pinned_source import pinned_bytes, pinned_text``.
"""

from __future__ import annotations

import http.client
import itertools
import time
import urllib.error
import urllib.request

import pytest

ATTEMPTS = 3
PAUSE_S = 3.0
TIMEOUT_S = 30
#: 4xx, которые проходят сами: сервер не дождался запроса; с адреса раннера слишком много запросов.
PASSING_CODES = frozenset({408, 429})


def _worth_another_try(exc: Exception) -> bool:
    if isinstance(exc, urllib.error.HTTPError):
        return exc.code >= 500 or exc.code in PASSING_CODES
    return True


def pinned_bytes(url: str) -> bytes:
    """Файл по закреплённому адресу; недоступен - ``pytest.fail`` с адресом и причиной."""
    for attempt in itertools.count(1):
        try:
            with urllib.request.urlopen(url, timeout=TIMEOUT_S) as response:
                return response.read()
        except (OSError, http.client.HTTPException) as exc:
            if attempt == ATTEMPTS or not _worth_another_try(exc):
                pytest.fail(f"could not fetch pinned source {url} (attempt {attempt}): {exc!r}")
        time.sleep(PAUSE_S * attempt)


def pinned_text(url: str) -> str:
    return pinned_bytes(url).decode("utf-8")

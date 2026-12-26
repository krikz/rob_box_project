"""Закреплённый исходник чужого репозитория для тестов tests/unit: одна загрузка на всех, с повтором.

Часть тестов сверяет наш патч или конфиг с исходником Nav2/geometry2 на закреплённом коммите и берёт файл с
raw.githubusercontent.com. Файл не меняется, а сеть раннера моргает: разовый 5xx, 429 или обрыв красил весь прогон
CI. Здесь несколько попыток с растущей паузой, каждая вторая - с зеркала jsDelivr: там тот же файл того же коммита.
Ответ GitHub «такого файла нет» (404 и прочие 4xx) повтора не ждёт: это опечатка в пути или в коммите. Источник
недоступен - отказ, а не пропуск: сверка обязана пройти.

Импорт: ``from tests.unit.pinned_source import pinned_bytes, pinned_text``.
"""

from __future__ import annotations

import http.client
import itertools
import re
import time
import urllib.error
import urllib.request

import pytest

#: Паузы между попытками, с. Девяти секунд на всё мало: 25.12.2026 «503 Backend.max_conn reached» длился дольше и за
#: вечер покрасил два чужих PR (#7191, #7205). Больше минуты нельзя: без сети каждый такой тест ждёт весь срок.
#: 26.12.2026 тот же 503 пережил и все четыре попытки (#7231) - с тех пор каждая вторая идёт на зеркало.
PAUSES_S = (3.0, 10.0, 30.0)
ATTEMPTS = len(PAUSES_S) + 1
TIMEOUT_S = 30
#: 4xx, которые проходят сами: сервер не дождался запроса; с адреса раннера слишком много запросов.
PASSING_CODES = frozenset({408, 429})
_GITHUB = re.compile(r"https://raw\.githubusercontent\.com/([^/]+)/([^/]+)/([^/]+)/")
_MIRROR = r"https://cdn.jsdelivr.net/gh/\1/\2@\3/"


def _worth_another_try(exc: Exception) -> bool:
    if isinstance(exc, urllib.error.HTTPError):
        return exc.code >= 500 or exc.code in PASSING_CODES
    return True


def pinned_bytes(url: str) -> bytes:
    """Файл по закреплённому адресу; недоступен - ``pytest.fail`` с адресом и причиной."""
    for attempt in itertools.count(1):
        source = url if attempt % 2 else _GITHUB.sub(_MIRROR, url)
        try:
            with urllib.request.urlopen(source, timeout=TIMEOUT_S) as response:
                return response.read()
        except (OSError, http.client.HTTPException) as exc:
            wrong = source == url and not _worth_another_try(exc)  # отказ зеркала о самом файле не говорит
            if attempt == ATTEMPTS or wrong:
                pytest.fail(f"could not fetch pinned source {source} (attempt {attempt}): {exc!r}")
        time.sleep(PAUSES_S[attempt - 1])


def pinned_text(url: str) -> str:
    return pinned_bytes(url).decode("utf-8")

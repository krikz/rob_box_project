#!/usr/bin/env python3
"""Observability — Prometheus metrics for the Telegram bot (issue #1160).

Lёгкий автономный аналог ``rob_box_voice.observability``: telegram-bot —
отдельный контейнер (см. ``docker/sound/telegram_bot/Dockerfile``), он
не должен тянуть ``rob_box_voice``. Здесь только то, что нужно для
``telegram_message_total``.

Принципы совпадают с voice-модулем:

* **Optional dep.** ``prometheus_client`` — optional; если пакета нет
  (минимальный CI, юнит-тесты), все функции — no-op и
  ``start_metrics_server()`` возвращает ``False``.
* **Idempotent registration.** Метрика создаётся один раз (singleton).
* **Lazy HTTP server.** ``start_metrics_server(port)`` запускает сервер
  ровно один раз на порт; повторный вызов — no-op (``True``).

Endpoints (per issue #1160): ``9101`` — telegram-bot.

Здесь же журнал бота — :func:`journal_package_lines`: без него INFO модулей
пакета до журнала контейнера не доходит.
"""

from __future__ import annotations

import logging
import threading
from typing import Any, Dict, Optional, TextIO, TYPE_CHECKING

from rob_box_core.metrics_server import start_metrics_http_server

if TYPE_CHECKING:
    from prometheus_client import Counter as _Counter  # noqa: F401

try:
    from prometheus_client import Counter, start_http_server
except ImportError:  # pragma: no cover — exercised via unit tests
    Counter = None  # type: ignore[assignment,misc]
    start_http_server = None  # type: ignore[assignment]

_log = logging.getLogger(__name__)

PACKAGE_LOGGER = "rob_box_telegram"
#: Как у строк rclpy: уровень и источник в квадратных скобках. Время ставит docker.
JOURNAL_FORMAT = "[%(levelname)s] [%(name)s]: %(message)s"
JOURNAL_HANDLER = "rob_box_telegram.journal"

_metric_registry: Dict[str, Any] = {}
_registry_lock = threading.Lock()
_http_server_started: set[int] = set()
_http_server_lock = threading.Lock()


class _NoopMetric:
    """No-op singleton для Counter, когда prometheus_client недоступен."""

    __slots__ = ()

    def labels(self, *args: Any, **kwargs: Any) -> "_NoopMetric":
        return self

    def inc(self, amount: float = 1.0) -> None:
        return None

    def __getattr__(self, name: str) -> Any:
        return self


def journal_package_lines(stream: Optional[TextIO] = None) -> None:
    """Строки ``logging`` модулей бота от INFO и выше - в stderr контейнера; зовёт точка входа узла один раз.

    rclpy настраивает только свои логгеры, поэтому INFO обработчиков, отправщика и рации не выводилось вовсе (#5542:
    отправленную песню в журнале было не отличить от потерянной). Корневой логгер не трогаем: ``httpx`` пишет на INFO
    адрес каждого запроса, а в адресе Bot API лежит токен. Так же устроен журнал консоли - ``rob_box_quest.log_setup``.
    """
    logger = logging.getLogger(PACKAGE_LOGGER)
    if any(handler.get_name() == JOURNAL_HANDLER for handler in logger.handlers):
        return
    handler = logging.StreamHandler(stream)
    handler.set_name(JOURNAL_HANDLER)
    handler.setFormatter(logging.Formatter(JOURNAL_FORMAT))
    logger.addHandler(handler)
    logger.setLevel(logging.INFO)
    logger.propagate = False


def is_metrics_enabled() -> bool:
    return Counter is not None and start_http_server is not None


def start_metrics_server(port: int) -> bool:
    """Запускает ``prometheus_client.start_http_server(port)``.

    Идемпотентно: повторный вызов с тем же портом — no-op (``True``).
    """
    if not is_metrics_enabled():
        return False
    # architecture audit 2026-09-29, ADR-0145: тело — в rob_box_core.metrics_server.
    return start_metrics_http_server(
        port,
        start_http_server=start_http_server,  # type: ignore[arg-type]
        started=_http_server_started,
        lock=_http_server_lock,
        log=_log,
    )


def _get_counter(name: str, documentation: str, labelnames: tuple[str, ...]) -> Any:
    if not is_metrics_enabled():
        return _NoopMetric()
    key = f"counter:{name}"
    with _registry_lock:
        existing = _metric_registry.get(key)
        if existing is not None:
            return existing
        metric = Counter(name, documentation, labelnames=labelnames)  # type: ignore[misc]
        _metric_registry[key] = metric
        return metric


def record_telegram_message(direction: str, *, message_type: str = "text") -> None:
    """Учёт telegram-сообщения.

    :param direction: ``"in"`` (входящее от юзера) или ``"out"``
        (исходящее от бота).
    :param message_type: ``"text"`` / ``"voice"`` / ``"command"`` /
        ``"callback"``.
    """
    counter = _get_counter(
        "telegram_message_total",
        "Telegram bot messages, labelled by direction and type.",
        ("direction", "type"),
    )
    counter.labels(direction=direction, type=message_type).inc()


def record_avatar_state_decode_error(reason: str) -> None:
    """Учёт ошибок декодирования ``/avatar/state`` (AV-14, issue #1906).

    Метрика не имеет labelnames — нас интересует только сам факт, что
    бот получил битый/несовместимый payload. Reason (``"transport"``,
    ``"version"``, ``"missing_msgpack"``, ``"other"``) живёт только в
    логе (rate-limited WARN в ``supervisor_client._on_state_msg``), а
    не в label — иначе cardinality метрики взлетит.

    :param reason: категория ошибки. В Prometheus не попадает (см. выше),
        но пригодится в логах / unit-тестах, чтобы различать сценарии.
    """
    counter = _get_counter(
        "avatar_state_decode_errors_total",
        "Count of /avatar/state payloads the bot failed to decode " "(AV-14, issue #1906).",
        (),
    )
    counter.inc()
    # Side-effect: лог на DEBUG, чтобы причина была видна при включении
    # подробного логирования (без засорения INFO-уровня).
    _log.debug("avatar_state_decode_error reason=%s", reason)


__all__ = [
    "is_metrics_enabled",
    "journal_package_lines",
    "record_telegram_message",
    "record_avatar_state_decode_error",
    "start_metrics_server",
]

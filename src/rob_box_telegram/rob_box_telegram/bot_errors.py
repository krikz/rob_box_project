"""Ошибки бота Telegram в журнале: сеть — предупреждение, остальное — ошибка (#7185).

Обрыв связи с Telegram бот переживает сам: библиотека повторяет запрос с растущей
паузой. Но писала она о нём ERROR с трассой на сотню строк, и проверка после
выкатки приняла один обрыв за поломку бота (прогон 51776632187). Уровень решается
здесь по типу исключения, а не по словам в тексте.

Фраза ``UNREACHABLE`` начинает каждую строку о сети. На неё смотрит
``scripts/ci/deployment_issue_dedup.py``, менять их только вместе.

Токен бота в журнал не попадает: библиотека вписывает его в текст ошибки входа, а
журнал уходит в Loki и в карточку выкатки.
"""

import logging
import re
import traceback

UNREACHABLE = "Telegram is unreachable"

_NETWORK_ERRORS = {"TimedOut", "NetworkError", "TimeoutError", "ConnectionError"}
_TOKEN = re.compile(r"(?<!\d)\d{5,}:[\w-]{20,}|(?<=token `)[^`]+")
_CAUSE_MAX = 300


def is_network_trouble(exc: BaseException) -> bool:
    """Сетевой сбой (таймаут, обрыв связи), а не отказ Telegram по существу: повтор имеет смысл. ``telegram.error``
    не импортируем (тесты идут без библиотеки): смотрим имена в MRO - ``BadRequest`` наследует ``NetworkError`` в
    python-telegram-bot, но это отказ сервера (битая разметка, чужое сообщение), его повторять нечего."""
    names = {cls.__name__ for cls in type(exc).__mro__}
    return "BadRequest" not in names and bool(names & _NETWORK_ERRORS)


def _without_token(text: str) -> str:
    return _TOKEN.sub("<token>", text)


def cause_of(exc: BaseException) -> str:
    """``Тип: текст`` одной строкой. Текст бывает пустым (``httpx.ConnectError: ``) - тогда без хвоста."""
    text = _without_token(" ".join(str(exc).split())).rstrip(": ")
    name = type(exc).__name__
    return (f"{name}: {text}" if text else name)[:_CAUSE_MAX]


def trace_of(exc: BaseException) -> str:
    """Трасса целиком - для ошибок, которые надо чинить."""
    return _without_token("".join(traceback.format_exception(type(exc), exc, exc.__traceback__)))


def handler_error_reporter(log):
    """Обработчик для ``Application.add_error_handler``. Само обновление не печатаем: в нём переписка."""

    async def report(_update, context) -> None:
        exc = context.error
        if is_network_trouble(exc):
            log.warning(f"{UNREACHABLE} ({cause_of(exc)}): the answer did not reach the chat")
        else:
            log.error(f"Telegram handler failed: {trace_of(exc)}")

    return report


def _not_a_retry_duplicate(record: logging.LogRecord) -> bool:
    return not (record.levelno >= logging.ERROR and record.getMessage().startswith("Network Retry Loop"))


def mute_retry_duplicates() -> None:
    """Цикл повторов библиотеки пишет ERROR с трассой и тут же бросает то же исключение. Его называет одной
    строкой ``polling_guard.report_restart``, второй раз в журнале оно не нужно."""
    logging.getLogger("telegram.ext").addFilter(_not_a_retry_duplicate)

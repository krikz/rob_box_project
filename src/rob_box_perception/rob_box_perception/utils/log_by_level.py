"""Журнал узла, где важность — аргумент: ``log("warning", строка)``.

rclpy держит важность за местом вызова (файл, функция, строка) и на вызов с другой важностью с той же строки бросает
``ValueError: Logger severity cannot be changed between calls``. Метод логгера, взятый по имени важности, так и ронял
узлы (#6978): первая строка INFO проходит, первая WARNING — падение. Здесь у каждой важности свой вызов.

Модуль без ROS: логгер узел передаёт сам.
"""

from __future__ import annotations

from typing import Any, Callable


def log_by_level(logger: Any) -> Callable[[str, str], None]:
    """``log(уровень, строка)`` поверх логгера узла: ``error``, ``warning``, всё остальное — ``info``."""

    def log(level: str, line: str) -> None:
        if level == "error":
            logger.error(line)
        elif level == "warning":
            logger.warning(line)
        else:
            logger.info(line)

    return log

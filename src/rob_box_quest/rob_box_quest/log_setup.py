"""Журнал узла: строки ``logging`` пакета ``rob_box_quest`` — в stderr контейнера.

rclpy настраивает только свои логгеры. Сервер консоли (``server/``, ``streams/``,
``nav2_goal``) пишет через стандартный ``logging`` — эти модули работают и
тестируются без ROS. Пока ``logging`` никто не настроил, строки уровня INFO
никуда не выводятся, а WARNING и выше идут в stderr голым текстом
(``logging.lastResort``). Поэтому в журнале робота не было ни входа оператора
(``quest: WELCOME …``), ни закрытия сеанса, ни создания и снятия подписок
ROS по требованию — только срабатывания сторожа (issue #5579).

``configure_package_logging`` вызывается один раз из точки входа узла
(``quest_node.main``). Настраивается только логгер пакета: корневой логгер
и логгеры чужих пакетов остаются как были.
"""

from __future__ import annotations

import logging
from typing import Optional, TextIO

PACKAGE_LOGGER = "rob_box_quest"
# Как у строк rclpy: уровень и источник в квадратных скобках. Время ставит docker.
LOG_FORMAT = "[%(levelname)s] [%(name)s]: %(message)s"
HANDLER_NAME = "rob_box_quest.journal"


def configure_package_logging(
    level: int = logging.INFO, stream: Optional[TextIO] = None
) -> logging.Logger:
    """Вывести строки логгеров ``rob_box_quest.*`` от ``level`` и выше в ``stream``.

    ``stream`` по умолчанию — ``sys.stderr``. Повторный вызов второго
    обработчика не добавляет. Строки пакета дальше, к корневому логгеру, не
    идут: иначе они печатались бы дважды, если корневой логгер кто-то настроит.
    """
    logger = logging.getLogger(PACKAGE_LOGGER)
    logger.setLevel(level)
    if any(handler.get_name() == HANDLER_NAME for handler in logger.handlers):
        return logger
    handler = logging.StreamHandler(stream)
    handler.set_name(HANDLER_NAME)
    handler.setFormatter(logging.Formatter(LOG_FORMAT))
    logger.addHandler(handler)
    logger.propagate = False
    return logger

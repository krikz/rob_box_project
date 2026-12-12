"""Ответы типизированных сервисов арбитра: заполнение по полям ``.srv`` и защита узла от ошибки обработчика.

Вынесено из ``arbiter_node.AvatarArbiter`` (ADR-0145: большой класс не растёт). Модуль не импортирует rclpy.

Поля ответов — ровно те, что в ``rob_box_supervisor_msgs/srv/*.srv``. Класс rosidl объявляет их через
``__slots__`` и чужое поле не принимает: запись ``response.success`` в ответ ``AcquireFloor`` (такого поля в
``.srv`` нет) завершала ``avatar_arbiter`` на каждой заявке на руль (#5594).
"""

from __future__ import annotations

import functools
import traceback
from typing import Any, Callable


def fill_acquire_floor_response(response: Any, body: dict) -> Any:
    """``AcquireFloor.Response``: ``granted``, ``held_by``, ``reason``, ``applied``.

    Ключ ``success`` в ``body`` нужен только запасному ответу ``std_srvs/Trigger``; в этом ответе поля нет.
    """
    response.granted = bool(body["granted"])
    response.held_by = str(body.get("held_by", ""))
    response.reason = str(body.get("reason", ""))
    response.applied = bool(body.get("applied", False))
    return response


def fill_release_floor_response(response: Any, body: dict) -> Any:
    """``ReleaseFloor.Response``: ``success``, ``reason``, ``applied``."""
    response.success = bool(body["success"])
    response.reason = str(body.get("reason", ""))
    response.applied = bool(body.get("applied", False))
    return response


def fill_set_avatar_mode_response(response: Any, body: dict) -> Any:
    """``SetAvatarMode.Response``: ``success``, ``mode``, ``reason``, ``applied``."""
    response.success = bool(body["success"])
    response.mode = str(body.get("mode", ""))
    response.reason = str(body.get("reason", ""))
    response.applied = bool(body.get("applied", False))
    return response


def survives_handler_error(service_name: str) -> Callable[[Callable[..., Any]], Callable[..., Any]]:
    """Декоратор обработчика сервиса ``(self, request, response)``: его ошибка не завершает узел.

    Исключение из обратного вызова сервиса выходит из ``rclpy.spin`` и завершает процесс. Арбитр — единственный
    владелец руля и замка ``/teleop_lock``: вместе с процессом пропадают держатели. Об ошибке пишется строка
    со стеком в журнал узла (``self._log``), вызвавший получает ответ с умолчаниями типа: «не выдано»,
    «не применено».
    """

    def decorate(handler: Callable[..., Any]) -> Callable[..., Any]:
        @functools.wraps(handler)
        def guarded(node: Any, request: Any, response: Any) -> Any:
            try:
                return handler(node, request, response)
            except Exception:  # noqa: BLE001 — узел обязан пережить ошибку своего обработчика
                node._log.error(
                    f"{service_name}: обработчик сервиса упал, клиент получает ответ по умолчанию\n"
                    f"{traceback.format_exc()}"
                )
                return response

        return guarded

    return decorate

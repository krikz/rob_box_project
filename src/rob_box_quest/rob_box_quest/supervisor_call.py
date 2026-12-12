"""Вызов ``/supervisor/execute`` из узла консоли и разбор ответа — без зависимостей от ROS.

Команды консоли «взять руль», «отпустить руль», «сменить режим» идут супервизору сервисом ``ExecuteCommand``
(ADR-0051 §2.1); супервизор передаёт их арбитру. Узел обязан дождаться ответа и отдать клиенту настоящий исход.

До #5594 ответа не получал никто. Узел планировал корутину на цикл asyncio текущего потока и 50 мс ждал её
результат в том же потоке: пока поток ждал, корутина начаться не могла. Срок выходил на каждом вызове, клиент
получал отказ с пустой причиной, а сам запрос уходил супервизору уже после отказа.

Модуль не импортирует rclpy: запрос и клиент приходят готовыми, поэтому ожидание и разбор проверяются тестами
на машине без ROS.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, Optional

# Сколько узел консоли ждёт ответ супервизора на команду. Супервизор сам ждёт арбитр до 0,3 с
# (``ARBITER_REPLY_TIMEOUT_S`` в supervisor_node). Срок покрывает это ожидание и путь запроса и ответа,
# в том числе через линк площадки (ADR-0178).
SUPERVISOR_EXECUTE_TIMEOUT_S: float = 0.8


def execute_response_to_dict(response: Any) -> dict:
    """``ExecuteCommand.Response`` → dict для сервера WebSocket.

    ``response.response`` — вложенный ``Response.msg`` с полями ``accepted``, ``applied``, ``reason``, ``held_by``,
    ``actual_mode``, ``contacted_service`` (``rob_box_supervisor_msgs/msg/Response.msg``).

    Ключи результата:

    * ``applied`` — команда дошла до владельца (арбитра) и разобрана;
    * ``granted`` — команда исполнена: ``accepted`` и ``applied``. Заявку на руль, которую арбитр разобрал
      и отклонил («держит другой»), фасад отдаёт как ``applied=True, accepted=False``; по одному ``applied``
      отказ выглядел бы выдачей (#5594);
    * ``success`` — то же, что ``granted``;
    * ``reason``, ``held_by``, ``mode`` (из ``actual_mode``), ``contacted_service`` — как в ответе.
    """
    outer = getattr(response, "response", response)
    applied = bool(getattr(outer, "applied", False))
    granted = applied and bool(getattr(outer, "accepted", False))
    return {
        "success": granted,
        "applied": applied,
        "granted": granted,
        "reason": _text(getattr(outer, "reason", "")),
        "held_by": _text(getattr(outer, "held_by", "")),
        "mode": _text(getattr(outer, "actual_mode", "")),
        "contacted_service": _text(getattr(outer, "contacted_service", "")),
    }


def call_supervisor(
    client: Any,
    request: Any,
    service_name: str,
    *,
    warn: Callable[[str], None],
    timeout_s: Optional[float] = None,
) -> dict:
    """Отправить ``request`` клиентом сервиса ``client`` и дождаться ответа не дольше срока.

    Блокирует вызвавший поток, поэтому зовётся из рабочего потока сервера WebSocket, а не из его цикла. Ответ
    сервиса разбирает исполнитель rclpy в потоке ``rclpy.spin`` и ставит запросу результат; здесь ждём событие
    готовности. Отказ любого вида возвращается словарём с причиной, а не исключением:

    * ``supervisor_service_timeout:<имя>`` — ответа нет за срок (запрос из ожидающих у клиента убирается);
    * ``supervisor_service_failed:<имя>:<класс>: <текст>`` — вызов или разбор ответа подняли исключение.
    """
    wait_s = SUPERVISOR_EXECUTE_TIMEOUT_S if timeout_s is None else timeout_s
    try:
        future = client.call_async(request)
        if not future.done():
            answered = threading.Event()
            future.add_done_callback(lambda _future: answered.set())
            if not answered.wait(wait_s):
                # Ответ после срока никому не нужен: без этого запрос остался бы у клиента навсегда.
                forget = getattr(client, "remove_pending_request", None)
                if callable(forget):
                    forget(future)
                warn(f"supervisor_execute:{service_name}: нет ответа за {wait_s:g} с")
                return _refusal(f"supervisor_service_timeout:{service_name}")
        return execute_response_to_dict(future.result())
    except Exception as exc:  # noqa: BLE001 — отказ сервиса не должен ронять обработчик команды
        cause = f"{type(exc).__name__}: {exc}"
        warn(f"supervisor_execute:{service_name} failed: {cause}")
        return _refusal(f"supervisor_service_failed:{service_name}:{cause}")


def _refusal(reason: str) -> dict:
    return {"applied": False, "granted": False, "reason": reason}


def _text(value: Any) -> str:
    """Строковое поле ответа; у подмены без поля (MagicMock) — пустая строка, а не её repr."""
    return value if isinstance(value, str) else ""

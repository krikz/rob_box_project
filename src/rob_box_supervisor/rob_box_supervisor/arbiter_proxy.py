"""Фасад ``/supervisor/execute`` → арбитр: ожидание ответа и перевод его в поля ответа фасада.

Вынесено из ``supervisor_node.AvatarSupervisor`` (ADR-0145: большой класс не растёт). Модуль не импортирует
rclpy на уровне модуля и проверяется тестами без ROS.

До #5594 фасад ответа арбитра не ждал. Он звал ``future.result(timeout=0.05)``; у ``rclpy.task.Future.result()``
в Humble нет ни ожидания, ни аргумента ``timeout``, ветка ``TypeError`` звала ``result()`` и получала ``None``.
Клиент на каждую заявку получал ``arbiter_timeout`` — в том числе на выданную.
"""

from __future__ import annotations

import threading
from typing import Any, Optional

# Сколько фасад ждёт ответ арбитра на заявку. Арбитр отвечает без ввода-вывода; срок — запас на путь запроса
# и ответа через роутер zenoh. Узел консоли ждёт фасад дольше (``SUPERVISOR_EXECUTE_TIMEOUT_S`` в rob_box_quest).
ARBITER_REPLY_TIMEOUT_S: float = 0.3

# Причина в ответе фасада, когда арбитр не ответил за срок.
ARBITER_TIMEOUT_REASON: str = "arbiter_timeout"


def reentrant_client_group() -> dict:
    """Аргументы ``create_client`` для клиентов арбитра: своя реентерабельная группа обратных вызовов.

    Фасад ждёт ответ арбитра внутри обработчика ``/supervisor/execute``, а ответ исполнитель разбирает в другом
    потоке (узел крутит ``MultiThreadedExecutor``, ADR-0113). В общей взаимоисключающей группе узла ответ не был бы
    разобран, пока обработчик не вернётся, и ожидание всегда кончалось бы сроком. Без rclpy (unit-окружение) — пусто.
    """
    try:
        from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: PLC0415
    except ImportError:
        return {}
    return {"callback_group": ReentrantCallbackGroup()}


def wait_for_arbiter_reply(client: Any, future: Any, srv_name: str, timeout_s: Optional[float] = None) -> Any:
    """Дождаться ответа арбитра не дольше ``timeout_s`` (умолчание — ``ARBITER_REPLY_TIMEOUT_S``).

    Ждём событием, которое ставит обратный вызов готовности запроса, — тот же приём, что у ``_DialogControlClient``
    в supervisor_node. Вышел срок — запрос убирается из ожидающих у ``client`` (ответ после срока никому не нужен)
    и поднимается ``TimeoutError``.
    """
    if getattr(future, "result", None) is None:
        raise RuntimeError(f"future {future!r} has no .result()")
    if not future.done():
        wait_s = ARBITER_REPLY_TIMEOUT_S if timeout_s is None else timeout_s
        answered = threading.Event()
        future.add_done_callback(lambda _future: answered.set())
        if not answered.wait(wait_s):
            forget = getattr(client, "remove_pending_request", None)
            if callable(forget):
                forget(future)
            raise TimeoutError(f"{srv_name}: нет ответа за {wait_s:g} с")
    return future.result()


def arbiter_reply_fields(response: Any, srv_name: str, *, kind_hint: str, client_id: str) -> dict:
    """Ответ сервиса арбитра → поля ``Response`` фасада (``accepted``, ``applied``, ``reason``, …).

    ``kind_hint``:

    * ``"acquire"`` — ``AcquireFloor``: ``accepted`` = руль выдан (``applied`` и ``granted``). Отказ «держит
      другой» — это ``applied=True, granted=False``: заявка дошла до ``LockManager``, руль не выдан; ``held_by``
      называет держателя.
    * ``"release"`` — ``ReleaseFloor``: поля ``granted`` в ответе нет, ``accepted`` = ``applied``.
    * ``"set_mode"`` — ``SetAvatarMode``: ``accepted`` = ``applied``, ``mode`` → ``actual_mode``.

    Поля читаются через ``getattr``: у ответа ровно те поля, что в его ``.srv``.
    """
    if response is None:
        return {
            "accepted": False,
            "applied": False,
            "reason": ARBITER_TIMEOUT_REASON,
            "held_by": client_id,
            "contacted_service": srv_name,
        }
    applied = bool(getattr(response, "applied", False))
    reason = _text(getattr(response, "reason", ""))
    if kind_hint == "set_mode":
        return {
            "accepted": applied,
            "applied": applied,
            "reason": reason,
            "actual_mode": _text(getattr(response, "mode", "")),
            "contacted_service": srv_name,
        }
    if kind_hint == "release":
        return {
            "accepted": applied,
            "applied": applied,
            "reason": reason,
            "held_by": "",
            "contacted_service": srv_name,
        }
    # acquire: держателя называет арбитр; пустая строка — руль свободен, чужое имя сюда не подставляем.
    accepted = applied and bool(getattr(response, "granted", False))
    return {
        "accepted": accepted,
        "applied": applied,
        "reason": reason,
        "held_by": _text(getattr(response, "held_by", "")) or (client_id if accepted else ""),
        "contacted_service": srv_name,
    }


def _text(value: Any) -> str:
    """Строковое поле ответа; у подмены без поля (MagicMock) — пустая строка, а не её repr."""
    return value if isinstance(value, str) else ""

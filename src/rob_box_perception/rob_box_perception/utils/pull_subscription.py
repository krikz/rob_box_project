"""Подписка по требованию: сообщения ждут в очереди, узел берёт их, когда они нужны (#6925).

Зачем. Детектор зрения смотрит на кадр два раза в секунду, а обычные подписки будят узел на каждое сообщение: кадр
2.8 МБ и глубина 1.8 МБ по пять раз в секунду, ``/tf`` - 125 раз. Замер на Vision Pi 22.12.2026, один узел, только
приём, доля одного ядра: обычные подписки - 37.9 %, очередь по требованию - 16 %.

Как. У подписки группа-ворота (``rob_box_core.message_gate``, #5301), которые никто не открывает: исполнитель rclpy
такую подписку в ожидание не кладёт. Очередь держит rmw, лишнее вытесняется нераспакованным, а остаток узел забирает
сам - из своего таймера или потока (так же берёт сообщение ``rclpy.wait_for_message``)::

    group = pull_group()
    self._color = PullQueue(node, node.create_subscription(Image, topic, never_called, 1, callback_group=group))
    ...
    message = self._color.newest()

``create_subscription`` зовёт сам узел, а не этот модуль: по этому вызову проверки швов видят, кто читает тему.

Модуль без rclpy на уровне импорта, как и ``gaze.py``.
"""

from __future__ import annotations

from typing import Any, Iterator, Optional

#: Больше за один заход не берём: издатель быстрее разбора не должен держать узел вечно.
MAX_DRAIN = 1024


def pull_group() -> Any:
    """Группа обратных вызовов, которую исполнитель не крутит: ворота, которые никто не открывает."""
    from rclpy.callback_groups import CallbackGroup  # noqa: PLC0415 - модуль без rclpy на импорте
    from rob_box_core.message_gate import gated_callback_group  # noqa: PLC0415

    return gated_callback_group(CallbackGroup)


def never_called(_message: Any) -> None:
    """Обратный вызов подписки по требованию. Позвали - значит, исполнитель не спрашивает группу.

    Таков ``rclpy.experimental.EventsExecutor``: он разбирал бы каждое сообщение и отнимал кадры у узла. Громкая
    ошибка на первом же сообщении лучше, чем слепой детектор.
    """
    raise RuntimeError(
        "подписку по требованию разбирает исполнитель: он не смотрит на can_execute группы (EventsExecutor?), "
        "узлу нужен SingleThreadedExecutor или MultiThreadedExecutor"
    )


class PullQueue:
    """Очередь подписки, из которой узел берёт сообщения сам."""

    def __init__(self, node: Any, subscription: Any) -> None:
        self._node = node
        self._subscription = subscription

    def take(self) -> Optional[Any]:
        """Самое старое сообщение очереди; ``None`` - пусто, подписка снята или ROS остановлен."""
        subscription = self._subscription
        if subscription is None:
            return None
        try:
            with subscription.handle:
                item = subscription.handle.take_message(subscription.msg_type, subscription.raw)
        except Exception:
            # Остановка посреди чтения - не авария: подписку сняли из другого потока или контекст уже закрыт.
            if self._subscription is None or not self._node.context.ok():
                return None
            raise
        return None if item is None else item[0]

    def drain(self) -> Iterator[Any]:
        """Накопленные сообщения от старого к новому."""
        for _ in range(MAX_DRAIN):
            message = self.take()
            if message is None:
                return
            yield message

    def newest(self) -> Optional[Any]:
        """Самое свежее из накопленных; старшие забыты."""
        newest = None
        for message in self.drain():
            newest = message
        return newest

    def close(self) -> None:
        """Снять подписку. Дальше очередь пуста."""
        subscription, self._subscription = self._subscription, None
        if subscription is not None:
            self._node.destroy_subscription(subscription)

"""Буфер tf2, который разбирает ``/tf``, только когда его спрашивают (#6925).

``tf2_ros.TransformListener`` в Python-узле распаковывает каждое сообщение ``/tf`` - на роботе их 125 в секунду, - а
наблюдению нужна поза на момент одного кадра, и только когда на кадре кто-то есть. :class:`PullTfBuffer` держит
сообщения нераспакованными в очереди подписки и разбирает накопленное перед ответом::

    lookup = Tf2Lookup(PullTfBuffer(node))  # вместо tf2_ros.Buffer() + TransformListener(buffer, ...)

Отдельный узел со своим потоком не нужен: ожидание с таймаутом (``lookup_transform(..., timeout)``) спрашивает буфер
каждые 20 мс, и каждый вопрос забирает из очереди то, что успело прийти, - хоть из обратного вызова таймера.

Что надо знать:

* разбирают очередь ``can_transform*`` и ``lookup_transform*``; обзор кадров (``all_frames_as_yaml``) показывает
  буфер, каким его оставил последний вопрос;
* ``wait_for_transform_async`` не дождётся: пока никто не спрашивает, новых данных в буфере нет;
* история ``/tf`` между вопросами - последние ``TF_QUEUE`` сообщений. Кадр, который перестали издавать раньше, для
  такого буфера не существует (``no_transform``), а не устарел.
"""

from __future__ import annotations

import threading
from typing import Any, Callable

import tf2_ros
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

from rob_box_perception.utils.pull_subscription import PullQueue, never_called, pull_group

#: Очередь ``/tf`` между вопросами: при 125 сообщениях в секунду это 4 с, а кадру детектора - десятые доли секунды.
TF_QUEUE = 512
#: Как у ``tf2_ros.TransformListener``.
TF_STATIC_QUEUE = 100
_AUTHORITY = "pull_tf"


class PullTfBuffer(tf2_ros.Buffer):
    """``tf2_ros.Buffer``, который сам забирает ``/tf`` и ``/tf_static`` перед каждым ответом."""

    def __init__(self, node: Any) -> None:
        super().__init__()
        self._drain_lock = threading.RLock()
        self._draining = False
        tf_qos = QoSProfile(depth=TF_QUEUE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
        static_qos = QoSProfile(
            depth=TF_STATIC_QUEUE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST
        )
        self._dynamic = PullQueue(
            node, node.create_subscription(TFMessage, "/tf", never_called, tf_qos, callback_group=pull_group())
        )
        # Статику разбирает и исполнитель: приходит она единицы раз за запуск, а потерянную второй раз не пришлют.
        # Вопрос забирает её тоже: из обратного вызова таймера он сам занимает исполнитель.
        self._static = PullQueue(node, node.create_subscription(TFMessage, "/tf_static", self._on_static, static_qos))

    def close(self) -> None:
        """Снять подписки: буфер, который нужен на один вопрос, не должен держать ``/tf`` дальше."""
        self._dynamic.close()
        self._static.close()

    def _on_static(self, message: Any) -> None:
        with self._drain_lock:
            self._store(message, self.set_transform_static)

    @staticmethod
    def _store(message: Any, setter: Callable[[Any, str], None]) -> None:
        for transform in message.transforms:
            setter(transform, _AUTHORITY)

    def _drain(self) -> None:
        """Разобрать накопленное. Второй поток ждёт и отвечает уже по разобранному."""
        with self._drain_lock:
            if self._draining:  # вопрос из обратного вызова самого буфера, посреди разбора
                return
            self._draining = True
            try:
                for message in self._static.drain():
                    self._store(message, self.set_transform_static)
                for message in self._dynamic.drain():
                    self._store(message, self.set_transform)
            finally:
                self._draining = False

    def can_transform_core(self, *args: Any, **kwargs: Any) -> Any:
        """На нём стоят ``can_transform`` и ``lookup_transform``: сначала забрать накопленное."""
        self._drain()
        return super().can_transform_core(*args, **kwargs)

    def can_transform_full_core(self, *args: Any, **kwargs: Any) -> Any:
        """То же для ``can_transform_full`` и ``lookup_transform_full``."""
        self._drain()
        return super().can_transform_full_core(*args, **kwargs)

"""ear_feed.py - последнее слово уха (``/audio/heard``, #7608) для тулов: подписка одна на всех.

Отрезок годится, когда начался после нужного мига: в прежнем звучит вопрос человека или колёса самого робота.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, Optional

from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus


class EarFeed:
    """Что слышит ухо робота."""

    def __init__(self, node: Any) -> None:
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        self._node = node
        self._news = threading.Condition()
        self._last: Optional[HeardStatus] = None
        node.create_subscription(String, heard_status.TOPIC, lambda message: self.on_heard(message.data), 5)

    def on_heard(self, text: str) -> None:
        """Сообщение ``/audio/heard``."""
        status = heard_status.parse(text)
        if status is not None:
            with self._news:
                self._last = status
                self._news.notify_all()

    def works(self) -> bool:
        """Включено ли ухо."""
        return self._node.count_publishers(heard_status.TOPIC) > 0

    def after(
        self, moment: float, wait_s: float, good: Callable[[HeardStatus], bool] = lambda status: True
    ) -> Optional[HeardStatus]:
        """Первый отрезок, который начался не раньше ``moment`` и годится; не дождались - ``None``."""
        with self._news:
            fits = self._news.wait_for(
                lambda: self._last is not None and self._last.ended - self._last.seconds >= moment and good(self._last),
                timeout=wait_s,
            )
            return self._last if fits else None

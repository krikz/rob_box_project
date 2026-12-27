#!/usr/bin/env python3
"""Кто сейчас рулит — и поедет ли робот от кнопки в чате (ADR-0081).

В лестнице ``twist_mux`` бот стоит на 50, и его глушат два замка: ``/teleop_lock`` (90) — руль у человека в шлеме,
``/joystick_lock`` (51) — включён пульт. Поднят хоть один — кнопка робота не сдвинет, и бот говорит, кто рулит. Сам бот
прав ни у кого не просит: порядок и так держит лестница.

Оба замка шлют 20 раз в секунду, а обратный вызов rclpy на плате стоит около миллисекунды (#5473). Поэтому слушаем их,
только пока о руле спрашивают: подписка появляется по первому вопросу и снимается через ``linger_s`` после последнего.
"""

from __future__ import annotations

import asyncio
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Optional

#: Замок → кто рулит, пока он поднят. Шлем первым: его замок старше.
LOCKS = {
    "/teleop_lock": "рулит человек в шлеме",
    "/joystick_lock": "рулят с пульта",
}


@dataclass(frozen=True)
class Wheel:
    """Что известно о руле: ``who`` — кто рулит словами (``None`` — никто), ``heard`` — слышно ли оба замка."""

    who: Optional[str]
    heard: bool = True

    def text(self) -> str:
        """Ответ на ``/avatar``."""
        if self.who:
            return f"🛞 Сейчас {self.who}. Кнопки в чате не действуют, пока руль занят."
        if self.heard:
            return "🛞 Руль свободен. Кнопки движения — /control."
        return "❓ Кто рулит, не знаю: робот об этом молчит. Кнопки можно попробовать — /control."


class WheelLocks:
    """Замки руля по запросу. ``look`` блокирует — обработчики чата зовут его через :func:`look_at_wheel`."""

    def __init__(
        self,
        node: Any,
        msg_type: Any,
        qos: Any,
        callback_group: Any = None,
        *,
        wait_s: float = 1.0,
        linger_s: float = 15.0,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._node, self._msg_type, self._qos, self._callback_group = node, msg_type, qos, callback_group
        self._wait_s, self._linger_s, self._clock = wait_s, linger_s, clock
        self._heard = threading.Condition()
        self._subs: list = []
        self._values: dict[str, bool] = {}
        self._opened_at = self._asked_at = 0.0

    def look(self) -> Wheel:
        """Кто рулит сейчас. Первый вопрос ждёт замки не дольше ``wait_s``, следующие отвечают сразу."""
        with self._heard:
            self._asked_at = self._clock()
            if not self._subs:
                self._values.clear()
                self._opened_at = self._asked_at
                self._subs = [self._listen(topic) for topic in LOCKS]
            while len(self._values) < len(LOCKS) and not any(self._values.values()):
                left = self._opened_at + self._wait_s - self._clock()
                if left <= 0 or not self._heard.wait(left):
                    break
            who = next((words for topic, words in LOCKS.items() if self._values.get(topic)), None)
            return Wheel(who, heard=len(self._values) == len(LOCKS))

    def reap(self) -> None:
        """Таймер узла: о руле давно не спрашивали — подписки снять."""
        with self._heard:
            if not self._subs or self._clock() - self._asked_at <= self._linger_s:
                return
            subs, self._subs = self._subs, []
        for sub in subs:
            self._node.destroy_subscription(sub)

    def _listen(self, topic: str) -> Any:
        def on_lock(msg: Any) -> None:
            with self._heard:
                self._values[topic] = bool(msg.data)
                self._heard.notify_all()

        return self._node.create_subscription(
            self._msg_type, topic, on_lock, self._qos, callback_group=self._callback_group
        )


async def look_at_wheel(node: Any) -> Wheel:
    """:meth:`WheelLocks.look` из цикла бота: ожидание замков идёт в отдельном потоке."""
    return await asyncio.get_running_loop().run_in_executor(None, node.wheel.look)

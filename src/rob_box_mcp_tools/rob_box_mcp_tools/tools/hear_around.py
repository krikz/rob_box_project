#!/usr/bin/env python3
"""hear_around.py - тул ``hear_around``: «что ты слышишь?», «откуда звук?» (#7608).

Слушает ухо робота (``ear_node``, тема ``/audio/heard``); фразу строит ``core.hear_around``. Годится только отрезок, который начался
после вопроса: в прежнем звучит сам вопрос.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, List, Optional

from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import board_turn, hear_around

#: Сколько ждать, с: робот договорит «прислушаюсь», ухо услышит четыре секунды и ответит в свой черёд, раз в пять.
WAIT_S = 16.0

#: Почему не ответил - ``reason`` данных.
NO_EAR = "ear_off"
NOT_HEARD = "not_heard"


class HearAroundTool(MCPTool):
    """Прислушаться и сказать, что звучит вокруг и с какой стороны."""

    event_source = "topic:/audio/heard"

    def __init__(
        self,
        node: Any,
        turn: Callable[[], Optional[board_turn.Turn]] = board_turn.known,
        clock: Callable[[], float] = time.time,
    ) -> None:
        super().__init__(node)
        self._turn = turn
        self._clock = clock
        self._news = threading.Condition()
        self._heard: Optional[HeardStatus] = None
        self._listen()

    def _listen(self) -> None:
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        self.node.create_subscription(String, heard_status.TOPIC, lambda message: self.on_heard(message.data), 5)

    def on_heard(self, text: str) -> None:
        """Сообщение ``/audio/heard``."""
        status = heard_status.parse(text)
        if status is not None:
            with self._news:
                self._heard = status
                self._news.notify_all()

    @property
    def name(self) -> str:
        return "hear_around"

    @property
    def description(self) -> str:
        return (
            "Прислушаться и сказать, что звучит вокруг робота, с какой стороны и насколько громко: вода, лай, стук, писк, храп, "
            "пылесос, гул. Звать на «что ты слышишь?», «откуда звук?», «что там шумит?», «прислушайся», «тихо ли тут?». Слушает "
            "секунд десять. Не о музыке, которую играет сам робот (get_music_state), и не о словах людей."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    @property
    def read_only(self) -> bool:
        return True

    @property
    def destructive(self) -> bool:
        return False

    def execute(self) -> MCPToolResult:
        if self.node.count_publishers(heard_status.TOPIC) == 0:
            return _refused(NO_EAR, "Не могу прислушаться: слух сейчас выключен")
        asked = self._clock()
        with self._news:
            if not self._news.wait_for(lambda: self._after(asked), timeout=WAIT_S):
                return _refused(NOT_HEARD, "Не расслышал: сам говорил или играла музыка")
            message, data = hear_around.told(self._heard, self._turn())
        self.log_info(f"👂 {message}")
        return MCPToolResult(success=True, message=message, data=data)

    def _after(self, asked: float) -> bool:
        return self._heard is not None and self._heard.ended - self._heard.seconds >= asked


def _refused(reason: str, message: str) -> MCPToolResult:
    return MCPToolResult(success=False, error=reason, message=message, data={"reason": reason, "summary": f"{message}."})

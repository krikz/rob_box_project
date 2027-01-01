#!/usr/bin/env python3
"""hear_around.py - тул ``hear_around``: «что ты слышишь?», «откуда звук?» (#7608).

Слушает ухо робота (``ear_feed``); фразу строит ``core.hear_around``. Годится только отрезок, который начался после вопроса: в прежнем
звучит сам вопрос.
"""

from __future__ import annotations

import time
from typing import Any, Callable, List, Optional

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import board_turn, hear_around
from ..ear_feed import EarFeed

#: Сколько ждать, с: робот договорит «прислушаюсь», кончится начатый отрезок, и ухо выслушает свой, по пять секунд.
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
        ear: EarFeed,
        turn: Callable[[], Optional[board_turn.Turn]] = board_turn.known,
        clock: Callable[[], float] = time.time,
    ) -> None:
        super().__init__(node)
        self._ear = ear
        self._turn = turn
        self._clock = clock

    @property
    def name(self) -> str:
        return "hear_around"

    @property
    def description(self) -> str:
        return (
            "Прислушаться и сказать, что звучит вокруг робота, с какой стороны и насколько громко: вода, речь, музыка, лай, стук, писк, "
            "пылесос, дрель, птицы, гул. Звать на «что ты слышишь?», «откуда звук?», «что там шумит?», «прислушайся», «тихо ли тут?». Слушает "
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
        if not self._ear.works():
            return _refused(NO_EAR, "Не могу прислушаться: слух сейчас выключен")
        heard = self._ear.after(self._clock(), WAIT_S)
        if heard is None:
            return _refused(NOT_HEARD, "Не расслышал: сам говорил или играла музыка")
        message, data = hear_around.told(heard, self._turn())
        self.log_info(f"👂 {message}")
        return MCPToolResult(success=True, message=message, data=data)


def _refused(reason: str, message: str) -> MCPToolResult:
    return MCPToolResult(success=False, error=reason, message=message, data={"reason": reason, "summary": f"{message}."})

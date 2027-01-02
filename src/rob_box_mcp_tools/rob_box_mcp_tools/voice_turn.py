"""voice_turn.py - «подойди ко мне» из-за спины: повернуться туда, откуда позвали (#7608).

Подъезжает робот к тому, кого видит, а зовут его и сбоку, и сзади. Ухо помнит, с какой стороны только что говорили
(``ear_feed.EarFeed.caller``): повернулся туда - и увидел. Уха нет или плата микрофонов ещё не узнана - всё как раньше.
"""

from __future__ import annotations

import math
from typing import Any, Callable, Optional

from .base import MCPToolResult

#: Ближе к носу поворачиваться незачем: там камера и так смотрит, рад.
IN_VIEW_RAD = math.radians(25.0)
#: На сколько повернулся - в данных исхода.
TURNED_FIELD = "turned_to_voice_deg"


class VoiceTurn:
    """Повернуться на месте к тому, кто позвал."""

    def __init__(
        self, node: Any, caller: Callable[[], Optional[float]], spin: Optional[Callable[[float], MCPToolResult]] = None
    ) -> None:
        self._node = node
        self._caller = caller
        self._spin = spin

    def __call__(self) -> Optional[MCPToolResult]:
        """Исход поворота; поворачиваться некуда - ``None``."""
        side = self._caller()
        if side is None or abs(side) <= IN_VIEW_RAD:
            return None
        degrees = round(math.degrees(side))
        self._node.get_logger().info(f"👂 никого не вижу, а позвали {'слева' if side > 0 else 'справа'}: поворачиваюсь на {abs(degrees)}°")
        result = self._turn(side)
        result.data = {**(result.data or {}), TURNED_FIELD: degrees}
        return result

    def _turn(self, side: float) -> MCPToolResult:
        if self._spin is None:
            from .tools.nav_behaviors import BehaviorRunner  # noqa: PLC0415 - действия Nav2 нужны только в рантайме ноды

            self._spin = BehaviorRunner(self._node).spin
        return self._spin(side)

"""Команда ``head_pose``: куда повёрнута голова оператора в шлеме, туда смотрят глаза робота.

Ответа у неё нет: сообщение идёт до десяти раз в секунду, и потерянное тут же заменит следующее. К движению робота
она отношения не имеет: ни руль, ни сторожа связи (``feed_client_alive``) не трогает.

Вынесено из ``WSSServer`` (ADR-0145: большой класс не растёт).
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Optional

from .session import ErrorCode


def parse_head_pose(payload: Mapping[str, Any]) -> Optional[tuple[float, float]]:
    """``(влево, вверх)`` в градусах; ``None`` — чисел нет или они не числа. Оборот сводится к ±180, наклон к ±90."""
    left, up = payload.get("left_deg"), payload.get("up_deg")
    for value in (left, up):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
    return (float(left) + 180.0) % 360.0 - 180.0, max(-90.0, min(90.0, float(up)))


async def json_cmd_head_pose(server: Any, ws: Any, session: Any, payload: Mapping[str, Any]) -> None:
    """Передать поворот головы лицу робота, если глаза ведёт этот сеанс (``head_relay.HeadLead``)."""
    pose = parse_head_pose(payload)
    if pose is None:
        await server._send_error(ws, 0, ErrorCode.BAD_PAYLOAD, "head_pose: left_deg and up_deg must be finite numbers")
        return
    relay = getattr(server.bridge, "head", None)
    if relay is None:  # тестовый мост: лица нет
        return
    holder = server._arbiter_floor.holder_hint(server._avatar_arbiter.floor_holder)
    relay.turn(session.server_client_id or session.session_id, holder, *pose)

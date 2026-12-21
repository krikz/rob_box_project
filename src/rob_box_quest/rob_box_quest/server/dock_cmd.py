"""Команды плитки «СТАНЦИЯ» (#6302): ``dock`` {``action``: ``dock`` | ``undock``} и ``dock_cancel``.

Гейт ``dock`` — тот же, что у ``nav_goal`` (#3151): ведёт робота только держатель руля (``teleop_floor``), аварийный
замок проверяют цели консоли (``drive_goals.DriveGoals``, у моста узла — ``bridge.goals``, как ``bridge.faces`` у
экрана «ЛИЦА»). ``dock_cancel`` гейта не имеет — как ``nav_cancel`` и
``stop_emergency``: отмена движения не должна упираться в то, у кого руль. Ответы — ``dock_ack`` / ``dock_nack`` /
``dock_cancel_ack`` тому же сокету; ход и итог стыковки — событием ``dock_status`` всем сеансам (``dock_bridge.py``).

Вынесено из ``WSSServer`` (ADR-0145: большой класс не растёт). Гейт руля живёт в ``ws_server`` и приходит сюда
аргументом фабрики, чтобы модули не импортировали друг друга по кругу.
"""

from __future__ import annotations

import logging
import time
from typing import Any, Awaitable, Callable, Mapping, Optional

from ..core.dock import NACK_BAD_PAYLOAD, NACK_DOCK_UNAVAILABLE, parse_dock_command
from ..core.nav_goal import NACK_FLOOR_HELD
from ..protocol.frame import FrameType

log = logging.getLogger(__name__)

Handler = Callable[[Any, Any, Any, Mapping[str, Any]], Awaitable[None]]


def _now_ms() -> int:
    return int(time.time() * 1000)


async def _send(server: Any, ws: Any, body: dict[str, Any]) -> None:
    await server._send(ws, FrameType.JSON_EVENT, 0, body)


async def _send_dock_nack(server: Any, ws: Any, seq: Optional[int], reason: str) -> None:
    body: dict[str, Any] = {"type": "dock_nack", "reason": reason, "ts_ms": _now_ms()}
    if seq is not None:
        body["seq"] = seq
    await _send(server, ws, body)


def _goals(server: Any) -> Any:
    """Цели консоли у моста узла; у старого или тестового моста их нет — ``None``."""
    return getattr(server.bridge, "goals", None)


def _bridge_dock(server: Any, session: Any, seq: int, action: str) -> Optional[str]:
    """``bridge.goals.dock_request``; моста без целей — честный отказ, а не «принято»."""
    goals = _goals(server)
    if goals is None:
        return NACK_DOCK_UNAVAILABLE
    try:
        return goals.dock_request(session.server_client_id or "", seq, action)
    except Exception as exc:  # noqa: BLE001 — сбой моста = честный отказ
        log.warning("quest: dock bridge failed: %s", exc)
        return NACK_DOCK_UNAVAILABLE


def make_json_cmd_dock(holds_teleop_floor: Callable[[Any, Any], bool]) -> Handler:
    """Обработчик ``dock`` с гейтом руля ``holds_teleop_floor(server, session)`` из ``ws_server``."""

    async def json_cmd_dock(server: Any, ws: Any, session: Any, payload: Mapping[str, Any]) -> None:
        server.bridge.feed_client_alive()
        seq, action = parse_dock_command(payload)
        if action is None:
            await _send_dock_nack(server, ws, seq, NACK_BAD_PAYLOAD)
            return
        if not holds_teleop_floor(server, session):
            await _send_dock_nack(server, ws, seq, NACK_FLOOR_HELD)
            return
        reason = _bridge_dock(server, session, seq, action)
        if reason is not None:
            await _send_dock_nack(server, ws, seq, reason)
            return
        await _send(server, ws, {"type": "dock_ack", "seq": seq, "action": action, "ts_ms": _now_ms()})

    return json_cmd_dock


async def json_cmd_dock_cancel(server: Any, ws: Any, session: Any, payload: Mapping[str, Any]) -> None:
    """``dock_cancel`` → ``dock_cancel_ack{had_goal}``; итог отмены придёт как ``dock_status{canceled}``."""
    server.bridge.feed_client_alive()
    goals = _goals(server)
    had_goal = False
    if goals is not None:
        try:
            had_goal = bool(goals.dock_cancel(session.server_client_id or ""))
        except Exception as exc:  # noqa: BLE001
            log.warning("quest: dock_cancel bridge failed: %s", exc)
    await _send(server, ws, {"type": "dock_cancel_ack", "had_goal": had_goal, "ts_ms": _now_ms()})

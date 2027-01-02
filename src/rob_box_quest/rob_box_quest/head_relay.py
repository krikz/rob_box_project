"""Голова оператора в шлеме → глаза робота: тема ``/avatar/head_pose``.

Лицо робота (``rob_box_animations.face_node``) ведёт за ней зрачки, пока сообщения свежие (1,5 с). Команду клиента
``head_pose`` принимает ``server/head_cmd.py`` и берёт этот объект как ``bridge.head``. Отдельный класс — ADR-0145:
``QuestNode`` не растим.
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Optional

#: Столько секунд голова ведёт глаза без новых сообщений; столько же ждёт лицо (``face_director.LEAD_FRESH_S``).
LEAD_FRESH_S = 1.5
#: Чаще лицо всё равно не заметит, а тема идёт через линк площадки.
MIN_INTERVAL_S = 0.05


class HeadLead:
    """Чья голова ведёт глаза, когда шлемов несколько: того, у кого руль; руль ничей — кто начал и не замолчал."""

    def __init__(self, now: Callable[[], float] = time.monotonic) -> None:
        self._now = now
        self._leader: Optional[str] = None
        self._at = -math.inf

    def takes(self, client_id: str, floor_holder: Optional[str]) -> bool:
        """Пропустить ли поворот головы этого сеанса; ``False`` — ведёт другой или слишком часто."""
        now = self._now()
        if floor_holder:
            leads = floor_holder == client_id
        else:
            leads = self._leader in (None, client_id) or now - self._at > LEAD_FRESH_S
        if not leads or (self._leader == client_id and now - self._at < MIN_INTERVAL_S):
            return False
        self._leader, self._at = client_id, now
        return True


class HeadRelay:
    """Публикует поворот головы: углы вокруг осей корпуса, рад (REP-103: ``z`` — влево, ``y`` — вниз)."""

    def __init__(self, node: Any, now: Callable[[], float] = time.monotonic) -> None:
        from geometry_msgs.msg import Vector3  # noqa: PLC0415
        from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: PLC0415

        self._message = Vector3
        self._lead = HeadLead(now)
        # Потерянное сообщение тут же заменит следующее: ждать его незачем.
        self._pub = node.create_publisher(
            Vector3, "/avatar/head_pose", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )

    def turn(self, client_id: str, floor_holder: Optional[str], left_deg: float, up_deg: float) -> bool:
        """Голова сеанса ``client_id`` повёрнута на ``left_deg`` влево и ``up_deg`` вверх. ``True`` — ушло роботу."""
        if not self._lead.takes(client_id, floor_holder):
            return False
        message = self._message()
        message.y, message.z = math.radians(-up_deg), math.radians(left_deg)
        self._pub.publish(message)
        return True

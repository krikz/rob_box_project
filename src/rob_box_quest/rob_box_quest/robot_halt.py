"""«СТОП» и «ОТМЕНА» мостика останавливают робота, кто бы его ни вёл.

``goals.stop_all()`` снимает только цели самой консоли. Поездке, которую начали голос, ТАРС, Telegram, поиск предмета
или «за мной», от «СТОП» доставался один нулевой Twist: в twist_mux он держит 0,1 с, и робот ехал дальше. #7002 сделал
общий «стой» для голоса; здесь его же зовёт мостик — двумя независимыми дорогами:

* ``/dialog/intent`` с намерением «стой» — тот же сигнал, что у голосового «стой»: ``command_node`` снимает цели Nav2, а
  ``mcp_server`` кончает тул, который их ставил, — иначе поиск или обход отправил бы робота к следующей точке. Речь и
  музыку это намерение не трогает;
* отмена целей Nav2 прямо отсюда (``rob_box_nav_common.motion_halt``) — робот встанет и при упавшем голосовом стеке.

Сбой одной дороги другой не мешает. Сторож молчания шлема сюда не ходит: консоль пропала — снимаются её цели, а чужая
поездка от пропавшей связи с площадкой не зависит.

Тестируется без rclpy: издатель, намерение и отмена приходят снаружи (test/unit/test_robot_halt.py).
"""

from __future__ import annotations

import logging
from typing import Any, Callable, Optional

log = logging.getLogger(__name__)

#: Намерение диалога: его исполняют ``command_node`` и ``mcp_server`` (ADR-0150 §10.1).
INTENT_TOPIC = "/dialog/intent"
INTENT_QUEUE_DEPTH = 10


class RobotHalt:
    """``halt("СТОП с мостика")`` — «стой» всему, что везёт робота. ``True`` — ушла хотя бы одна дорога."""

    def __init__(
        self,
        *,
        send_intent: Optional[Callable[[str], Any]] = None,
        cancel_goals: Optional[Callable[[str], Any]] = None,
    ) -> None:
        self._roads = tuple(
            (name, road)
            for name, road in (("намерение «стой»", send_intent), ("отмена целей Nav2", cancel_goals))
            if road is not None
        )

    def __call__(self, reason: str) -> bool:
        sent = []
        for name, road in self._roads:
            try:
                road(reason)
            except Exception as exc:  # noqa: BLE001 — сбой одной дороги не должен оставить робота ехать
                log.error("quest halt: %s: %s — не ушло: %s", reason, name, exc)
            else:
                sent.append(name)
        if sent:
            log.warning("quest halt: %s → %s", reason, ", ".join(sent))
        else:
            log.error("quest halt: %s — ни одна дорога не сработала, чужая поездка не остановлена", reason)
        return bool(sent)


def halt_robot(bridge: Any, reason: str) -> bool:
    """Общий «стой» моста, если он есть: у мостов тестов и симулятора его нет — тогда ``False``."""
    halt = getattr(bridge, "robot_halt", None)
    return bool(halt(reason)) if callable(halt) else False


def _stop_intent_road(node: Any) -> Optional[Callable[[str], None]]:
    """«Стой» в ``/dialog/intent``; ``None`` — в образе нет сообщений диалога или его ядра."""
    try:
        from rob_box_dialog_host.command_intent import fill_intent  # noqa: PLC0415
        from rob_box_dialog_host.command_parser import Command, IntentType  # noqa: PLC0415
        from rob_box_dialog_msgs.msg import Intent  # noqa: PLC0415
    except ImportError as exc:
        log.warning("quest halt: намерения «стой» не будет (%s)", exc)
        return None
    publisher = node.create_publisher(Intent, INTENT_TOPIC, INTENT_QUEUE_DEPTH)

    def send(reason: str) -> None:
        command = Command(intent=IntentType.STOP, text=reason, entities={}, confidence=1.0)
        publisher.publish(fill_intent(Intent(), command, epoch=0))

    return send


def _cancel_goals_road(node: Any) -> Optional[Callable[[str], None]]:
    """Отмена целей всех действий движения Nav2; ``None`` — в образе нет ``action_msgs`` или общего «стой»."""
    try:
        from action_msgs.srv import CancelGoal  # noqa: PLC0415
        from rob_box_nav_common.motion_halt import MotionHalt  # noqa: PLC0415
    except ImportError as exc:
        log.warning("quest halt: прямой отмены целей Nav2 не будет (%s)", exc)
        return None
    return MotionHalt(node, CancelGoal)


def create_robot_halt(node: Any) -> RobotHalt:
    """Обе дороги — вместе с узлом: издатель и клиенты, созданные в миг остановки, робота ещё не видят."""
    return RobotHalt(send_intent=_stop_intent_road(node), cancel_goals=_cancel_goals_road(node))

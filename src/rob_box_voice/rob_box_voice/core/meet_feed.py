"""Кого робот видит и слышит - делам «когда придёт Маша…», «когда увидишь кошку…» (ADR-0182).

События лица, человека и предмета в кадре и узнанный голос - в ``MeetWatch`` ядра; он решает, кто пришёл, и пока в списке есть дело до
встречи, говорит об этом тулу ``later`` темой ``meet_watch.TOPIC``. Молчит, когда самому заговорить нельзя: робот занят, рот заклеен, руль у
оператора или только что был тихий старт (#5725) - человек ещё здесь, скажет через несколько секунд.
"""

from __future__ import annotations

from typing import Any, Optional

from rob_box_dialog.address import ASK_REPLY, Addressed
from rob_box_dialog.later_meet import ANYONE
from rob_box_dialog.later_wait import Seen
from rob_box_dialog.meeting import MeetingMarker
from rob_box_dialog_host.meet_watch import TOPIC, MeetWatch

from . import quiet_start

#: Как часто смотреть, не освободился ли робот, с.
TICK_S = 1.0


def watch(node: Any) -> MeetWatch:
    """Наблюдатель хоста: тема, таймер и всё, что он спрашивает у ноды."""
    from std_msgs.msg import String  # noqa: PLC0415 - модуль без ROS в тестах

    publisher = node.create_publisher(String, TOPIC, 10)

    def tell(seen: Any) -> None:
        message = String()
        message.data = seen.wire()
        publisher.publish(message)
        node.get_logger().debug(f"👋 [later] рядом {seen.name or 'кто-то'}: не было {seen.away:.0f} с, здесь {seen.here:.0f} с")

    meets = MeetWatch(tell, node._later_plan.waiting, lambda: node._later.ready() and not quiet_start.read().quiet, node._people.called)
    node.create_timer(TICK_S, meets.tick)
    return meets


def on_event(meets: MeetWatch, msg: Any, marker: Optional[MeetingMarker]) -> None:
    """``VisionEvent``: лицо - с именем, если узнали (``marker`` - начало Встречи: оно по многим кадрам), человек, лица которого не видно,
    или предмет - кошка, мяч. Кличку безымянного знает только маркер."""
    kind, sure = getattr(msg, "event_type", ""), float(getattr(msg, "confidence", 0.0) or 0.0)
    if kind == "face":
        name = marker.name if marker is not None else getattr(msg, "display_name", "")
        meets.face((name or "").strip(), marker.epithet if marker is not None else "", marker is not None)
    elif kind == "person":
        meets.body(sure)
    elif kind == "object":
        meets.thing(getattr(msg, "class_name", ""), sure)


def on_reply(node: Any, decision: Addressed) -> None:
    """«Спроси у Степаныча, где ключи» - «у вахтёра»: ответ без имени робота в окне после вопроса - тому, кто просил."""
    due = node._later.answered(decision.text, node._wake) if decision.source == ASK_REPLY else None
    if due is not None:
        node._meets.tell(Seen("" if due.met == ANYONE else due.met, said=decision.text))


__all__ = ["TICK_S", "on_event", "on_reply", "watch"]

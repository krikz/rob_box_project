"""hand_look.py - смотреть на людей, пока дело на потом ждёт поднятой руки (#7602, ADR-0182).

«Когда подниму руку, подъезжай»: позу людей считает ускоритель на Vision Pi, и только пока её слушают, - поэтому слушаем, лишь пока в
списке есть такое дело. Поднял - говорим темой ``hand_up.TOPIC`` диалогу: он знает, свободен ли робот, и отдаёт знак списку дел
(``rob_box_dialog_host.meet_watch``). Где этот человек в кадре, помним ещё :data:`FRESH_S` секунд: подъезжать надо к нему, а не к
ближайшему (``tools.approach``).
"""

from __future__ import annotations

import time
from typing import Any, Callable, Optional

from rob_box_nav_common import hand_up, people_pose

#: Столько помним, кто поднял руку: модель думает над просьбой несколько секунд.
FRESH_S = 20.0


class HandLook:
    """``wanted`` - ждёт ли хоть одно дело знака (``Later.looks``)."""

    def __init__(self, node: Any, wanted: Callable[[], bool], clock: Callable[[], float] = time.monotonic) -> None:
        self._node, self._wanted, self._clock = node, wanted, clock
        self._watch = hand_up.HandWatch()
        self._eyes: Any = None
        self._out: Any = None
        self._raised: Optional[float] = None
        self._raised_at = 0.0

    def able(self) -> bool:
        """Считает ли кто-нибудь позу: выключена - издателя у темы нет."""
        return self._node is not None and self._node.count_publishers(people_pose.TOPIC) > 0

    def tick(self) -> None:
        """Раз в секунду: смотреть или уже незачем."""
        if self._wanted() and self._eyes is None:
            from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме узла

            self._out = self._out or self._node.create_publisher(String, hand_up.TOPIC, 5)
            self._watch = hand_up.HandWatch()
            self._eyes = self._node.create_subscription(String, people_pose.TOPIC, self.on_poses, 5)
        elif self._eyes is not None and not self._wanted():
            self._node.destroy_subscription(self._eyes)
            self._eyes = None

    def on_poses(self, message: Any) -> None:
        frame = people_pose.parse(message.data)
        person = self._watch.see(frame) if frame is not None else None
        if person is None:
            return
        self._raised, self._raised_at = hand_up.place(frame, person), self._clock()
        self._out.publish(type(message)(data=hand_up.payload(self._raised)))

    def place(self) -> Optional[float]:
        """Где в кадре тот, кто только что поднял руку: -1 - слева, 1 - справа; давно - ``None``."""
        return self._raised if self._clock() - self._raised_at <= FRESH_S else None


__all__ = ["FRESH_S", "HandLook"]

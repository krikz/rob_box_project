"""Темы режима «наедине» (rob_box_project#5972): защёлкнутый JSON по кадру ``Alone`` сессии агента.

У ТАРС - :data:`TARS_TOPIC` (издатель - супервизор, ``operator_turns.wire_alone_mode``; читатели - stt_node: фразы
шлема без слова вызова, ``core.operator_wake``, и мостик). У Личности - :data:`PERSONALITY_TOPIC` (издатель -
dialog_node; читатель - мостик, блок «КОНТЕКСТ» ТАРС 1). Слово вызова у Личности снимает само ядро
(``address.decide_in_session``), тема - только чтобы оператор видел режим.

Сообщение - JSON ``{"on": bool, "until": unix_s | null, "ts": unix_s}``; ``until`` - по часам сессии (``time.time``
на той же плате). Издаётся только на смену: вход, продление (новый срок), выход и когда срок вышел сам - у ТАРС по
тику хоста (``Session.expire`` хост ТАРС не зовёт), у Личности по ``Session.expire`` хоста (раз в секунду).
Издатель создаёт хост с константой темы - гард владельцев тем видит его в коде (``scripts/lint/ownership_check.py``).
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Optional, Tuple

TARS_TOPIC = "/avatar/alone_mode"
PERSONALITY_TOPIC = "/dialog/alone_mode"


def latched_qos() -> Any:
    """Профиль защёлкнутой темы: подписчик, пришедший позже (перезапуск stt_node, шлюз площадки), видит режим сразу."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415 - модуль без ROS в тестах

    return QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class AloneFeed:
    """Издатель темы режима по снимку сессии: шлёт только смену (вкл/выкл или новый срок)."""

    def __init__(self, session: Any, publish: Callable[[str], None], wall: Callable[[], float] = time.time) -> None:
        self._session = session
        self._publish = publish
        self._wall = wall
        self._last: Optional[Tuple[bool, Optional[float]]] = None

    def update(self, *_event: Any) -> None:
        """Слушатель сессии (``Session.subscribe``) и тик хоста: изменилось - издать."""
        from rob_box_dialog import alone  # noqa: PLC0415 - ядро ≥ 0.7.89

        until = alone.until(self._session.snapshot, self._session.now())
        state = (until is not None, None if until is None else round(until, 1))
        if state == self._last:
            return
        self._last = state
        self._publish(json.dumps({"on": state[0], "until": until, "ts": self._wall()}, ensure_ascii=False))


def to_topic(publisher: Any, message_type: Any) -> Callable[[str], None]:
    """Строку JSON - в тему ``std_msgs/String`` издателя хоста (``message_type`` - класс сообщения узла)."""
    return lambda data: publisher.publish(message_type(data=data))


def follow(session: Any, publish: Callable[[str], None]) -> AloneFeed:
    """Лента режима по сессии: подписана на её события и сразу издаёт состояние - «выключен» после перезапуска
    хоста, а не прежнее «включён» из защёлки."""
    feed = AloneFeed(session, publish)
    session.subscribe(feed.update)
    feed.update()
    return feed


__all__ = ["AloneFeed", "PERSONALITY_TOPIC", "TARS_TOPIC", "follow", "latched_qos", "to_topic"]

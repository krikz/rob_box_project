"""Кого и что робот видит и слышит - делам «когда придёт Маша…», «когда увидишь кошку…», «когда залает собака…», «когда все уйдут…»
(ADR-0182).

События лица, человека и предмета в кадре и узнанный голос - в ``MeetWatch`` ядра; он решает, кто пришёл, и пока в списке есть дело до
встречи, говорит об этом тулу ``later`` темой ``meet_watch.TOPIC``. Молчит, когда самому заговорить нельзя: робот занят, рот заклеен, руль у
оператора или только что был тихий старт (#5725) - человек ещё здесь, скажет через несколько секунд.

Все ушли - десять минут ни человека в кадре, ни слова рядом. Что камера при этом жива, говорит она сама темой :data:`CLEAR_TOPIC`: кадр
прогнан, и людей в нём нет (ADR-0174).

Звуки называет ухо (``ear_node``, #7608): стекло, плач и стук - сразу, остальные - раз в пять секунд; ухо выключено - тем нет. О писке
датчика, разбитом стекле и незакрытой воде робот скажет и сам (``sound_alarm``). О руке выше головы - «когда подниму руку, подъезжай» -
говорит владелец списка дел (``hand_up.TOPIC``, #7602): он смотрит на людей, только пока такое дело есть.

Условное слово - «когда я скажу „вечеринка“, включи музыку» - диалог узнаёт сам (:func:`by_word`): тул здесь только хранит список.
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Optional, Sequence

from rob_box_core import speech_client
from rob_box_core.utterance import Utterance
from rob_box_dialog.address import ASK_REPLY, SOURCE_OPERATOR, SOURCE_RESPEAKER, Addressed, Decision
from rob_box_dialog.later_meet import ANYONE
from rob_box_dialog.later_sign import HAND_UP
from rob_box_dialog.later_wait import Seen
from rob_box_dialog.meeting import MeetingMarker
from rob_box_dialog_host.meet_watch import TOPIC, MeetWatch
from rob_box_nav_common import hand_up, heard_status, sound_event

from . import quiet_start, sound_alarm

#: Как часто смотреть, не освободился ли робот, с.
TICK_S = 1.0
#: «В кадре никого»: ``std_msgs/String``, JSON ``vision_hailo_loader.empty_frame_event``; ``absent`` - кого искали и не нашли.
CLEAR_TOPIC, NO_PERSON = "/vision/frame_clear", "person"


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
    node.create_subscription(String, CLEAR_TOPIC, lambda message: on_clear(meets, message.data), 10)
    node.create_subscription(String, sound_event.TOPIC, lambda message: on_sound(meets, message.data), 10)
    node.create_subscription(String, hand_up.TOPIC, lambda message: on_hand(meets, message.data), 5)
    warns = _warner(node, node.create_publisher(String, sound_alarm.TOPIC, 10))
    node.create_subscription(String, heard_status.TOPIC, lambda message: on_heard(meets, message.data, warns), 10)
    return meets


def _warner(node: Any, publisher: Any) -> Callable[[Sequence[str], float], None]:
    """Сказать о звуке без просьбы: вслух - просьбой владельцу речи, хозяину - темой бота."""
    from std_msgs.msg import String  # noqa: PLC0415 - модуль без ROS в тестах

    alarm = sound_alarm.SoundAlarm()
    speech_client.prepare(node, "request")

    def warns(sounds: Sequence[str], alone_s: float) -> None:
        for notice in alarm.heard(sounds, alone_s, time.monotonic(), time.localtime().tm_hour):
            node.get_logger().info(f"🔔 [ear] {notice.written}")
            message = String()
            message.data = notice.wire()
            publisher.publish(message)
            if notice.spoken:
                speech_client.say(node, Utterance(text=notice.spoken), agent=speech_client.SYSTEM_AGENT)

    return warns


def on_sound(meets: MeetWatch, line: Any) -> None:
    """Звук, который ждать не может: стекло, плач, стук."""
    event = sound_event.parse(line)
    if event is not None:
        meets.sound(event.name)


def on_heard(meets: MeetWatch, line: Any, warns: Callable[[Sequence[str], float], None] = lambda sounds, alone_s: None) -> None:
    """Всё, что прозвучало за пять секунд: лай, храп, хлопки. ``warns`` - сказать о том, о чём говорят и без просьбы."""
    status = heard_status.parse(line)
    if status is None:
        return
    for name in status.sounds:
        meets.sound(name)
    warns(status.sounds, meets.alone())


def on_hand(meets: MeetWatch, line: Any) -> None:
    """Кто-то держит руку выше головы: где он в кадре."""
    place = hand_up.parse(line)
    if place is not None:
        meets.sign(HAND_UP, place)


def on_clear(meets: MeetWatch, line: Any) -> None:
    """Кадр, в котором людей нет. Детектор лиц пишет ту же тему, но о людях он не знает: спиной к камере - тоже человек."""
    try:
        absent = json.loads(line).get("absent")
    except (AttributeError, TypeError, ValueError):
        return
    if absent == NO_PERSON:
        meets.nobody()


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


def overheard(node: Any, heard: Any) -> None:
    """Фраза рядом, но не роботу: «спасибо» на напоминание, а ещё - кто-то здесь. Под музыку робота - не знак: петь может он сам."""
    node._later.overheard(heard.text)
    if heard.source == SOURCE_RESPEAKER and not node._session.snapshot.music_playing:
        node._meets.heard()


def by_word(node: Any, decision: Decision, heard: Any = None, chat: str = "") -> Decision:
    """Вместо условного слова ход получает саму просьбу (``LaterRegistry.called``) и идёт той же дорогой, что сказанное вслух. Ответа ждут в
    чате, откуда просили, - весть туда, а фраза остаётся как есть."""
    found = node._later_plan.called(decision, heard, chat, node._later.listens())
    if found is decision:
        return decision
    node.get_logger().info(f"🔑 [later] условное слово: {getattr(found, 'text', '') or getattr(found, 'later', '') or 'весть в чат'}")
    if isinstance(found, Seen):
        node._meets.tell(found)
        return decision
    return found


def on_reply(node: Any, decision: Addressed) -> None:
    """«Спроси у Степаныча, где ключи» - «у вахтёра»: ответ без имени робота в окне после вопроса - тому, кто просил. Любая фраза роботу
    - кто-то рядом; оператор в шлеме - далеко."""
    if decision.source != SOURCE_OPERATOR:
        node._meets.heard()
    due = node._later.answered(decision.text, node._wake) if decision.source == ASK_REPLY else None
    if due is not None:
        node._meets.tell(Seen("" if due.met == ANYONE else due.met, said=decision.text))


__all__ = ["CLEAR_TOPIC", "TICK_S", "by_word", "on_clear", "on_event", "on_hand", "on_heard", "on_reply", "on_sound", "overheard", "watch"]

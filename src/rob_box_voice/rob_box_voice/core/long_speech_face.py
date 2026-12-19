"""Лицо «слушаю», пока человек рассказывает роботу длинное (#6125, шаг 5).

С шага 1 (#6128) длинная речь уходит в диалог одной репликой только после своего конца: пока человек рассказывает,
робот молчит — и по лицу не видно, слышит ли он. Хороший слушатель показывает внимание, не забирая слово (обзор
Skantze 2021 о смене ролей в разговоре человека с роботом: обратная связь слушателя). ``stt_node`` после каждого
куска, за которым речь продолжается, шлёт текст речи с её начала (``speech_chunks.PARTIAL_TOPIC``). Речь роботу —
сцена внимания ``listening`` на :data:`LISTEN_TTL_MS`: срок чуть больше промежутка между кусками
(``speech_max_duration`` 15 с), следующий кусок её продлевает, а конец речи и ход диалога сменят лицо своими
рефлексами. Решает владелец хода — ``dialog_node``, тем же ``expression_client``, что и рефлексы стадий.

«Роботу» — по тем же правилам, по которым ход потом возьмёт всю речь (``rob_box_dialog.address``): вейк в первых
словах речи (:data:`HEAD_WORDS`; «робот» в середине длинного рассказа почти всегда не обращение — замер #6124: 17 из
19) или режим «наедине» (``rob_box_dialog.alone``). Окна адресации без вейка у робота нет (§17 Ж), поэтому «разговор
недавно шёл» сюда не входит: иначе лицо обещало бы ответ, которого ход не даст. Тишина и удержание оператором
(``knowledge.UNPROMPTED_QUIET_SCENES``) — лицо не трогаем.
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Sequence

from rob_box_core import expression_client
from rob_box_dialog import alone
from rob_box_dialog import knowledge as kn
from rob_box_dialog.words import has_wake_word, slipped_wake_rest
from rob_box_voice.core.speech_chunks import PARTIAL_TOPIC

#: Сцена внимания — та же, что у рефлекса стадии ``addressed`` (``knowledge.REFLEXES``).
LISTEN_SCENE = "listening"
#: Сколько держать сцену после куска: промежуток между кусками идущей речи — 15 с, запас — на распознавание.
LISTEN_TTL_MS = 20_000
#: Вейк ищется в стольких первых словах речи (правило #6124 для длинных фраз).
HEAD_WORDS = 3
_AGENT = "personality"


def addressed_why(text: str, wake_words: Sequence[str], snapshot: Any, now: float) -> str:
    """Почему идущая речь — роботу: вейк в её начале или режим «наедине»; пусто — не ему (или роботу велели молчать)."""
    if any(snapshot.top(kind) is not None for kind in kn.UNPROMPTED_QUIET_SCENES):
        return ""
    head = " ".join((text or "").split()[:HEAD_WORDS])
    if head and (has_wake_word(head, wake_words)
                 or slipped_wake_rest(head, wake_words, music_playing=snapshot.music_playing) is not None):
        return "вейк в начале"
    return "наедине" if alone.active(snapshot, now) else ""


def on_partial(node: Any, data: str, clock: Callable[[], float] = time.time) -> bool:
    """Текст идущей длинной речи (JSON ``speech_chunks.partial_payload``): речь роботу — лицо «слушаю»; True — показали.
    Часы — как у сессии Личности (``time.time``): по ним живёт кадр «наедине»."""
    try:
        payload = json.loads(data or "")
        text, index = str(payload.get("text") or ""), int(payload.get("index", 0))
    except (ValueError, TypeError, AttributeError):
        return False
    snapshot = node._session.snapshot
    why = addressed_why(text, node._wake, snapshot, clock())
    if not why:
        return False
    expression_client.express(node, turn_id="", epoch=snapshot.epoch, agent=_AGENT, emotion=LISTEN_SCENE,
                              ttl_ms=LISTEN_TTL_MS)
    node.get_logger().info(f"👂 [#6125] длинная речь роботу ({why}, кусок {index + 1}) — лицо «слушаю»")
    return True


def watch(node: Any, string_type: Any) -> None:
    """Подписать ``dialog_node`` на текст идущей длинной речи (``std_msgs/String``)."""
    node.create_subscription(string_type, PARTIAL_TOPIC, lambda msg: on_partial(node, msg.data), 10)

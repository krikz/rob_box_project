"""Человек договорил после раннего ответа (#6125, шаг 4): на что отвечать.

Понятную просьбу ``stt_node`` отдаёт на паузе в секунду, не дожидаясь трёх (``core/speech_chunks.py``). Иногда человек
просто задумался: «робокс, включи музыку… погромче». Тогда приходит вторая реплика — вся речь с начала, и её начало
слово в слово то, что уже ушло. Здесь решение ``dialog_node``:

* на первую ещё не ответили — её ход отменяется, отвечаем на всю просьбу целиком;
* уже ответили — новое в ней только добавка: «робокс, погромче». Просить то же самое второй раз нельзя: музыка началась
  бы заново.
"""

from __future__ import annotations

import re
import time
from dataclasses import dataclass
from typing import Any, Optional

_WORD = re.compile(r"[\w-]+")
#: Дольше этого после первой реплики начало слово в слово — уже новая просьба, а не продолжение той же речи, с.
SAME_SPEECH_S = 12.0


@dataclass(frozen=True)
class Asked:
    """Последняя реплика из микрофона: текст и когда пришла."""

    text: str
    at: float


def added_words(before: str, after: str) -> str:
    """Что прибавилось к ``before`` в ``after`` (сравнение по словам, без регистра и знаков); не продолжение — пусто."""
    first = [word.lower() for word in _WORD.findall(before)]
    second = list(_WORD.finditer(after))
    if not first or len(second) <= len(first) or [match.group(0).lower() for match in second[: len(first)]] != first:
        return ""
    return after[second[len(first)].start():].strip()


def continued(node: Any, msg: Any, now: Optional[float] = None) -> str:
    """Текст реплики ``msg`` (``Utterance``), на который отвечать ``dialog_node``: обычная — как есть, продолжение той
    же речи — см. модуль. Реплики не из микрофона робота (оператор) продолжения не знают."""
    text, moment = msg.text or "", time.monotonic() if now is None else now
    if msg.source != msg.SOURCE_RESPEAKER:
        return text
    asked: Optional[Asked] = getattr(node, "_last_asked", None)
    node._last_asked = Asked(text, moment)
    added = added_words(asked.text, text) if asked is not None and moment - asked.at <= SAME_SPEECH_S else ""
    if not added:
        return text
    if node._turns.cancel(keep_key=str(msg.utterance_id or "")):
        node.get_logger().info("⏩ [#6125] человек договорил до ответа — отвечаю на всю просьбу, начатый ход отменён")
        return text
    node.get_logger().info("⏩ [#6125] человек договорил после ответа — новое только добавка")
    return f"{node._wake[0]}, {added}"

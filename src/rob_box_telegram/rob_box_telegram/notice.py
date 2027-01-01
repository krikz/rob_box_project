"""Робот пишет хозяину сам - и предлагает, что сделать дальше (#7608).

Ухо слышит писк, который не умолкает, а дома никого: под сообщением кнопка «Найди и пришли фото». Нажатие шлёт диалогу те же
слова, что человек мог написать сам, как кнопки вопроса о маршруте (:mod:`.route_ask`): робот едет искать, встаёт перед
источником и снимает. Пока он едет, под сообщением «Стоп».

О каком звуке речь, говорит тема (``rob_box_voice.core.sound_alarm.Notice.wire``): ``{"text", "sound"}``. Строка без имени звука -
просто сообщение. Кнопка бота не помнит: всё, что ей нужно, - в ``callback_data``, и перезапуск бота её не гасит.
"""

from __future__ import annotations

import json
from typing import Any, Dict, NamedTuple, Optional, Tuple

from .chat_sender import STOP_MARKUP
from .route_ask import quietly

#: Вид сообщения в очереди чата.
KIND = "notice"
#: ``callback_data`` кнопки: это и имя звука.
PREFIX = "notice:"


class Offer(NamedTuple):
    """Надпись на кнопке и слова диалогу."""

    label: str
    words: str


#: Что предложить, по имени звука. Стекло второй раз не зазвенит: его не ищут на слух, а смотрят, всё ли цело.
OFFERS: Dict[str, Offer] = {
    "alarm": Offer("🔎 Найди и пришли фото", "Найди, где пищит, и пришли фото"),
    "chirp": Offer("🔎 Найди и пришли фото", "Найди, где пищит, и пришли фото"),
    "water": Offer("🔎 Найди и пришли фото", "Найди, где течёт вода, и пришли фото"),
    "glass": Offer("🚶 Обойди дом", "Обойди дом"),
}
CALLBACKS = frozenset(PREFIX + sound for sound in OFFERS)


def parse(payload: str) -> Tuple[str, Optional[Dict[str, Any]]]:
    """Текст сообщения и кнопка под ним; предложить нечего - ``None``."""
    try:
        body = json.loads(payload)
        text, sound = str(body["text"]), str(body.get("sound") or "")
    except (AttributeError, KeyError, TypeError, ValueError):
        return payload, None
    offer = OFFERS.get(sound)
    button = {"text": offer.label, "callback_data": PREFIX + sound} if offer else None
    return text, {"inline_keyboard": [[button]]} if button else None


async def deliver(sender: Any, chat_id: int, payload: str) -> None:
    """Сообщение робота - в чат, с кнопкой."""
    text, markup = parse(payload)
    await sender.deliver(chat_id, text, markup=markup)


async def on_button(query: Any, node: Any) -> None:
    """Нажатие: слова уходят диалогу раньше, чем меняется кнопка, - сбой Bot API нажатия не теряет."""
    going, chat_id, message_id = node.route_asks.going, query.message.chat_id, query.message.message_id
    again = going.get(chat_id) == message_id  # второе нажатие, пока кнопка не сменилась
    if not again:
        going[chat_id] = message_id
        node.forward_to_stt(OFFERS[query.data.removeprefix(PREFIX)].words, chat_id, message_id)
    await query.answer()
    if not again:
        await quietly(query.edit_message_reply_markup(reply_markup=STOP_MARKUP))


__all__ = ["CALLBACKS", "KIND", "OFFERS", "Offer", "PREFIX", "deliver", "on_button", "parse"]

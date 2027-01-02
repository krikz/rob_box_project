"""Вопрос о маршруте в чате: кнопки «Поехали» и «Отменить» (ADR-0165 §14.1 В7, #3868).

Объезд нескольких точек робот по просьбе из чата сразу не начинает: кто пишет из чата, может робота не видеть. Диалог
присылает вопрос с точками (``DialogOutput.kind=ask``: «Маршрут: столовая, потом аудитория 101. Поехали?»), бот ставит
под ним кнопки. Решает по-прежнему диалог: нажатие шлёт ему те же слова, что человек мог написать сам
(:data:`.chat_refs.ROUTE_GO_WORDS`, :data:`.chat_refs.ROUTE_NO_WORDS`).

* Открытый вопрос у чата один. Кнопки прежнего снимают новый вопрос, «стоп» и любая следующая реплика человека: на них
  и диалог считает, что предложение не принято.
* После «Поехали» под вопросом остаётся «Стоп»: индикатор хода живёт не дольше ``chat_sender.TURN_MAX_S``, а дорога
  бывает длиннее.
* Кнопка закрытого вопроса (бот перезапускался, кнопки не снялись) в диалог ничего не шлёт: «поехали» без вопроса ушло
  бы модели.

Отдельным модулем, а не методами ``ChatSender``: класс у предела размера (ADR-0145).
"""

from __future__ import annotations

import logging
from typing import Any, Awaitable, Dict

from .chat_refs import ROUTE_GO_WORDS, ROUTE_NO_WORDS
from .chat_sender import STOP_MARKUP

_LOG = logging.getLogger(__name__)

#: ``callback_data`` кнопок под вопросом.
GO_CALLBACK = "route:go"
NO_CALLBACK = "route:no"
CALLBACKS = frozenset({GO_CALLBACK, NO_CALLBACK})
#: Кнопки под вопросом.
ASK_MARKUP = {
    "inline_keyboard": [
        [
            {"text": "▶️ Поехали", "callback_data": GO_CALLBACK},
            {"text": "✖️ Отменить", "callback_data": NO_CALLBACK},
        ]
    ]
}
#: Ответ на кнопку закрытого вопроса.
CLOSED_TEXT = "Этот вопрос уже закрыт. Попросите маршрут ещё раз."


class RouteAsks:
    """Вопрос и маршрут каждого чата: чат -> номер сообщения, под которым стоят кнопки. Живёт в ноде: спрашивает
    очередь чата, отвечает обработчик кнопок; оба в цикле бота."""

    def __init__(self) -> None:
        #: Вопрос ждёт ответа: «Поехали» и «Отменить».
        self.asked: Dict[int, int] = {}
        #: На вопрос ответили «Поехали»: «Стоп».
        self.going: Dict[int, int] = {}


async def quietly(change: Awaitable[Any]) -> None:
    """Сменить кнопки. Не вышло (сообщение удалено, кнопок уже нет, сеть) - в журнал: ответ человека от этого не
    зависит."""
    try:
        await change
    except Exception as exc:  # noqa: BLE001
        _LOG.debug("кнопки вопроса о маршруте не сменились: %r", exc)


async def strip(bot: Any, chat_id: int, shown: Dict[int, int]) -> None:
    """Убрать кнопки, которые чат помнит в ``shown`` (:class:`RouteAsks`)."""
    message_id = shown.pop(chat_id, None)
    if message_id is not None:
        await quietly(bot.edit_message_reply_markup(chat_id=chat_id, message_id=message_id, reply_markup=None))


async def close(bot: Any, chat_id: int, asks: RouteAsks) -> None:
    """Вопрос и маршрут чата закрыты: человек нажал «стоп» или просит другой маршрут."""
    await strip(bot, chat_id, asks.asked)
    await strip(bot, chat_id, asks.going)


async def deliver(sender: Any, asks: RouteAsks, chat_id: int, text: str, role: str, ref: str) -> None:
    """Вопрос диалога - в чат, с кнопками ответа."""
    await close(sender.bot, chat_id, asks)
    message_id = await sender.deliver(chat_id, text, role, ref, ASK_MARKUP)
    if message_id is not None:
        asks.asked[chat_id] = message_id


async def on_button(query: Any, node: Any) -> None:
    """Нажатие «Поехали» или «Отменить». Слова уходят диалогу раньше, чем меняются кнопки: сбой Bot API нажатия не
    теряет."""
    asks, chat_id, message_id = node.route_asks, query.message.chat_id, query.message.message_id
    go = query.data == GO_CALLBACK
    if asks.asked.get(chat_id) == message_id:
        del asks.asked[chat_id]
        if go:
            asks.going[chat_id] = message_id
        node.forward_to_stt(ROUTE_GO_WORDS if go else ROUTE_NO_WORDS, chat_id, message_id)
        await query.answer()
        await quietly(query.edit_message_reply_markup(reply_markup=STOP_MARKUP if go else None))
    elif asks.going.get(chat_id) == message_id:  # второе нажатие, пока кнопки не сменились
        await query.answer()
        if not go:
            node.request_chat_stop(chat_id)
    else:
        await query.answer(CLOSED_TEXT)
        await quietly(query.edit_message_reply_markup(reply_markup=None))


__all__ = [
    "ASK_MARKUP",
    "CALLBACKS",
    "CLOSED_TEXT",
    "GO_CALLBACK",
    "NO_CALLBACK",
    "RouteAsks",
    "close",
    "deliver",
    "on_button",
    "quietly",
    "strip",
]

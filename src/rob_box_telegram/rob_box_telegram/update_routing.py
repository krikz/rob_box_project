"""Какое обновление Telegram какому обработчику идёт — одно место (#5603).

``MessageHandler`` и ``CommandHandler`` библиотеки по умолчанию получают и новое сообщение, и правку уже отправленного.
У правки ``update.message`` пуст (текст лежит в ``update.edited_message``), а обработчики пакета читают
``update.message``. Робот, 12.12.2026: владелец поправил сообщение — обработчик текста упал с ``AttributeError``, правка
не попала в канал координатора ``[tg-in]``, а строка ``Traceback`` в журнале сделала деплой красным. Правка команды по
той же причине исполняла бы команду второй раз.

Правило: команды, текст, голос и вложения (фото, видео, документ) получают только новые сообщения. Правка идёт одному
обработчику: он пишет новый текст в ``[tg-in]`` с пометкой ``edited=true`` и больше ничего не делает. Команда, которой
у бота нет, тоже не теряется молча: на неё отвечает ``unknown_command`` (#7034).
"""

from __future__ import annotations

from typing import Any, Awaitable, Callable, Mapping

from telegram import Update
from telegram.ext import CallbackQueryHandler, CommandHandler, MessageHandler, TypeHandler, filters

Handler = Callable[..., Awaitable[Any]]


def register_handlers(
    app: Any,
    *,
    commands: Mapping[str, Handler],
    every_update: Handler,
    callback: Handler,
    edited: Handler,
    voice: Handler,
    attachment: Handler,
    text: Handler,
    unknown_command: Handler,
) -> None:
    """Повесить обработчики на приложение бота. ``commands`` — имя команды без косой черты → обработчик."""
    new_message = filters.UpdateType.MESSAGE
    for name, handler in commands.items():
        app.add_handler(CommandHandler(name, handler, filters=new_message))
    # Команда, которой нет в ``commands`` (#7034). Только в личке: в группе она может быть обращена к другому боту.
    app.add_handler(MessageHandler(new_message & filters.COMMAND & filters.ChatType.PRIVATE, unknown_command))
    # #4243: до остальных обработчиков (группа -1) — номер входящего сообщения и нажатие «стоп» на черновике.
    app.add_handler(TypeHandler(Update, every_update), group=-1)
    app.add_handler(CallbackQueryHandler(callback))
    app.add_handler(MessageHandler(filters.UpdateType.EDITED_MESSAGE, edited))
    app.add_handler(MessageHandler(new_message & filters.VOICE, voice))
    # Видео без обработчика бот терял молча вместе с подписью: 28.12.2026 владелец прислал ролик с просьбой, и её не
    # увидел никто. У ``ANIMATION`` (gif) Telegram заодно ставит и ``document`` - обработчик тот же.
    media = filters.PHOTO | filters.VIDEO | filters.VIDEO_NOTE | filters.ANIMATION | filters.Document.ALL
    app.add_handler(MessageHandler(new_message & media, attachment))
    app.add_handler(MessageHandler(new_message & filters.TEXT & ~filters.COMMAND, text))

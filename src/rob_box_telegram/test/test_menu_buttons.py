#!/usr/bin/env python3
"""Кнопки меню и пульта, которые исполняет диалог: ответ приходит в чат, где нажали.

Повод: кнопки «Статус», «Позиция», «Вейпоинты», «Стоп навиг.», «Громкость» слали реплику без ``chat_id``. Диалог считал
её сказанной роботу вслух: ответ звучал в комнате, а в чате оставалось только «Запрос отправлен». Команды с теми же
именами отвечали в чат.
"""

from __future__ import annotations

import importlib
import os
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

from rob_box_telegram import chat_refs

sys.path.insert(0, os.path.dirname(__file__))
import test_move_buttons as pad  # noqa: E402

#: Кнопка → текст, который получает диалог.
FORWARDED = {
    "quick:status": "/status",
    "quick:pose": "/pose",
    "quick:waypoints": "/waypoints",
    "quick:stop_nav": chat_refs.STOP_MOTION_WORDS,
    "vol:up": "/volume up",
    "vol:down": "/volume down",
}
#: Кнопки, которые бот исполняет сам: движение, снимки, показ пульта.
OWN = ("move:", "quick:photo", "quick:control")


class TestMenuButtons(pad.MovePadCase):
    def setUp(self) -> None:
        super().setUp()
        self.commands = importlib.import_module("rob_box_telegram.handlers.commands")
        self.layouts = importlib.import_module("rob_box_telegram.keyboard_layouts")

    @staticmethod
    def told(node) -> list:
        """Реплики, которые узел отдал диалогу: (текст, источник, чат, ссылка на сообщение, провайдер)."""
        said = [call.args[0] for call in node._stt_pub.publish.call_args_list]
        return [(u.text, u.source, u.chat_id, u.utterance_id, u.provider) for u in said]

    async def tap(self, node, data: str) -> str:
        """Нажать кнопку меню; вернуть текст ответа бота."""
        query = MagicMock(data=data, answer=AsyncMock())
        query.message.chat_id = pad.CHAT
        query.message.reply_text = AsyncMock()
        update = SimpleNamespace(callback_query=query)
        await self.callbacks.callback_handler(update, SimpleNamespace(bot_data={"node": node}))
        return query.message.reply_text.call_args.args[0]

    async def type_command(self, node, name: str) -> None:
        """Набрать в том же чате ``/name``."""
        update = SimpleNamespace(
            effective_chat=SimpleNamespace(id=pad.CHAT),
            effective_user=SimpleNamespace(id=pad.CHAT),
            message=SimpleNamespace(reply_text=AsyncMock()),
        )
        await getattr(self.commands, f"{name}_handler")(update, SimpleNamespace(bot_data={"node": node}, args=[]))

    async def test_reply_goes_to_the_chat_where_the_button_was_pressed(self):
        for data, text in FORWARDED.items():
            with self.subTest(data):
                node = self.make_node()
                await self.tap(node, data)
                self.assertEqual([said[:3] for said in self.told(node)], [(text, "telegram", pad.CHAT)])

    async def test_button_says_the_same_as_the_command(self):
        for data in ("quick:status", "quick:pose", "quick:waypoints"):
            with self.subTest(data):
                pressed, typed = self.make_node(), self.make_node()
                await self.tap(pressed, data)
                await self.type_command(typed, FORWARDED[data].lstrip("/"))
                self.assertEqual(self.told(pressed), self.told(typed))

    async def test_stop_is_said_in_words_not_as_a_slash_command(self):
        """Строку «/stop» диалог отдавал модели (#7002). Команда гасит всё, «Стоп навиг.» оставляет музыку."""
        pressed, typed = self.make_node(), self.make_node()
        await self.tap(pressed, "quick:stop_nav")
        await self.type_command(typed, "stop")
        self.assertEqual([said[0] for said in self.told(pressed)], [chat_refs.STOP_MOTION_WORDS])
        self.assertEqual([said[0] for said in self.told(typed)], [chat_refs.STOP_ALL_WORDS])
        self.assertEqual(self.told(pressed)[0][1:], self.told(typed)[0][1:])

    async def test_volume_reply_promises_no_number(self):
        """Шаг громкости выбирает диалог: «Δ=+10» в ответе кнопки никто не исполнял."""
        node = self.make_node()
        self.assertEqual(await self.tap(node, "vol:up"), "🔊 Запрошено: громче")
        self.assertEqual(await self.tap(node, "vol:down"), "🔉 Запрошено: тише")

    def test_every_button_is_covered(self):
        """Новая кнопка — либо в FORWARDED (ответ в чат проверен), либо бот исполняет её сам."""
        buttons = {
            button.callback_data
            for keyboard in (self.layouts.MOVEMENT_KEYBOARD, self.layouts.MAIN_MENU_KEYBOARD)
            for row in keyboard.inline_keyboard
            for button in row
        }
        self.assertEqual({data for data in buttons if not data.startswith(OWN)}, set(FORWARDED))


if __name__ == "__main__":
    unittest.main()

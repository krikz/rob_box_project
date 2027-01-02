"""Сообщения, что робот пишет сам: кнопка «Найди и пришли фото» под писком и водой (#7608). Без сети и без Telegram."""

from __future__ import annotations

import json
import logging
import os
import sys
import unittest

from rob_box_telegram import notice, route_ask
from rob_box_telegram.chat_sender import STOP_MARKUP, ChatSender

sys.path.insert(0, os.path.dirname(__file__))
from test_route_ask import CHAT, Bot, Node, Query  # noqa: E402

BEEP = "🔔 Уже полминуты что-то пищит и не умолкает. Рядом со мной никого."


def wire(sound: str, text: str = BEEP) -> str:
    return json.dumps({"text": text, "sound": sound}, ensure_ascii=False)


class NoticeTest(unittest.IsolatedAsyncioTestCase):
    """Без pytest-asyncio: CI гоняет тесты пакета по одному файлу из его каталога."""

    def setUp(self):
        self.bot, self.asks = Bot(), route_ask.RouteAsks()
        self.node = Node(self.asks)
        self.sender = ChatSender(self.bot, log=logging.getLogger("t"), rich=True)

    async def press(self, sound, message_id=101, **kw):
        del self.node.log[:]
        await notice.on_button(Query(self.node, notice.PREFIX + sound, message_id, **kw), self.node)
        return list(self.node.log)

    async def test_the_message_about_a_sound_comes_with_a_button(self):
        for sound, offer in notice.OFFERS.items():
            with self.subTest(sound):
                await notice.deliver(self.sender, CHAT, wire(sound))
                sent = self.bot.sent[-1]
                self.assertEqual(sent["text"], BEEP)
                [[button]] = sent["reply_markup"]["inline_keyboard"]
                self.assertEqual(button["text"], offer.label)
                self.assertIn(button["callback_data"], notice.CALLBACKS)
                self.assertLessEqual(len(button["callback_data"].encode()), 64, "длиннее Telegram не берёт")

    async def test_other_messages_come_as_they_are(self):
        """Батарея и датчики внутри пишут строкой; звук, которому нечего предложить, - без кнопки."""
        for payload, text in (("🔋 Батарея садится.", "🔋 Батарея садится."), ("15", "15"), (wire("bark", "Лает."), "Лает.")):
            with self.subTest(payload):
                self.assertEqual(notice.parse(payload), (text, None))
                await notice.deliver(self.sender, CHAT, payload)
        self.assertEqual(self.bot.sent, [], "без кнопок - обычным оформлением")
        self.assertEqual(len(self.bot.rich), 3)

    async def test_the_button_says_the_words_and_becomes_stop(self):
        log = await self.press("alarm")
        self.assertEqual(log, [
            ("words", "Найди, где пищит, и пришли фото", CHAT, 101), ("answer", None), ("keys", STOP_MARKUP)])
        self.assertEqual(self.asks.going, {CHAT: 101}, "новый маршрут или «стоп» снимут «Стоп» и здесь")

    async def test_the_second_press_starts_nothing(self):
        await self.press("water")
        self.assertEqual(await self.press("water"), [("answer", None)])

    async def test_the_button_outlives_a_restart_of_the_bot(self):
        """Помнить боту нечего: всё в самой кнопке."""
        self.node = Node(route_ask.RouteAsks())
        self.assertEqual((await self.press("glass", 77))[0], ("words", "Обойди дом", CHAT, 77))

    async def test_press_is_not_lost_when_the_button_cannot_be_changed(self):
        log = await self.press("alarm", refuse=True)
        self.assertEqual(log[0][0], "words")


if __name__ == "__main__":
    unittest.main()

"""#3868: вопрос «Маршрут: … Поехали?» в чате - кнопки, ответ словами, закрытые вопросы (без сети и без Telegram)."""

from __future__ import annotations

import logging
import unittest
from types import SimpleNamespace

from rob_box_telegram import chat_refs, route_ask
from rob_box_telegram.chat_sender import STOP_MARKUP, ChatSender

CHAT, OTHER = 495039871, -100123
QUESTION = "Маршрут: столовая, потом аудитория 101. Поехали?"


class Bot:
    """Записывает отправку и смену кнопок; ``refuse`` - Telegram кнопки менять отказался."""

    def __init__(self, refuse=False):
        self.sent, self.keys, self.rich, self.refuse, self._id = [], [], [], refuse, 100

    async def send_message(self, **kw):
        self._id += 1
        self.sent.append(kw)
        return SimpleNamespace(message_id=self._id)

    async def do_api_request(self, endpoint, api_kwargs=None):
        self.rich.append((endpoint, api_kwargs))
        return True

    async def edit_message_reply_markup(self, chat_id, message_id, reply_markup):
        if self.refuse:
            raise RuntimeError("Bad Request: message to edit not found")
        self.keys.append((chat_id, message_id, reply_markup))


class Node:
    """Нода глазами кнопки: слова диалогу, просьба «стоп». ``log`` - порядок событий."""

    def __init__(self, asks):
        self.route_asks, self.log = asks, []

    def forward_to_stt(self, text, chat_id, message_id):
        self.log.append(("words", text, chat_id, message_id))

    def request_chat_stop(self, chat_id):
        self.log.append(("stop", chat_id))


class Query:
    def __init__(self, node, data, message_id, chat_id=CHAT, refuse=False):
        self.data, self.message = data, SimpleNamespace(chat_id=chat_id, message_id=message_id)
        self._log, self._refuse = node.log, refuse

    async def answer(self, text=None):
        self._log.append(("answer", text))

    async def edit_message_reply_markup(self, reply_markup):
        self._log.append(("keys", reply_markup))
        if self._refuse:
            raise RuntimeError("Bad Request: message is not modified")


class RouteAskTest(unittest.IsolatedAsyncioTestCase):
    """Без pytest-asyncio: CI гоняет тесты пакета по одному файлу из его каталога."""

    def setUp(self):
        self.bot, self.asks = Bot(), route_ask.RouteAsks()
        self.node = Node(self.asks)
        self.sender = ChatSender(self.bot, log=logging.getLogger("t"), rich=True)

    async def ask(self, chat_id=CHAT):
        await route_ask.deliver(self.sender, self.asks, chat_id, QUESTION, "", "")
        return self.asks.asked[chat_id]

    async def press(self, data, message_id, **kw):
        del self.node.log[:]
        await route_ask.on_button(Query(self.node, data, message_id, **kw), self.node)
        return list(self.node.log)

    async def test_question_carries_both_buttons_and_its_number_is_remembered(self):
        number = await self.ask()
        (sent,) = self.bot.sent
        self.assertEqual((sent["text"], sent["reply_markup"]), (QUESTION, route_ask.ASK_MARKUP))
        self.assertEqual((number, self.asks.going), (101, {}))
        self.assertEqual(self.bot.rich, [])  # богатое сообщение номера не отдаёт: кнопки было бы не снять

    async def test_answer_without_buttons_is_still_a_rich_message(self):
        self.assertIsNone(await self.sender.deliver(CHAT, "Готово."))
        self.assertEqual([endpoint for endpoint, _ in self.bot.rich], ["sendRichMessage"])
        self.assertEqual(self.bot.sent, [])

    async def test_buttons_are_only_under_the_last_message_of_a_long_text(self):
        number = await self.sender.deliver(CHAT, "Точка. " * 1200, markup=route_ask.ASK_MARKUP)
        self.assertGreater(len(self.bot.rich), 1)  # начало - как обычный ответ, без кнопок
        self.assertFalse([kw for _, kw in self.bot.rich if "reply_markup" in kw])
        self.assertEqual([kw["reply_markup"] for kw in self.bot.sent], [route_ask.ASK_MARKUP])
        self.assertEqual(number, 101)

    async def test_go_sends_the_words_first_and_leaves_stop_under_the_question(self):
        number = await self.ask()
        log = await self.press(route_ask.GO_CALLBACK, number)
        self.assertEqual(log, [
            ("words", chat_refs.ROUTE_GO_WORDS, CHAT, number), ("answer", None), ("keys", STOP_MARKUP)])
        self.assertEqual((self.asks.asked, self.asks.going), ({}, {CHAT: number}))

    async def test_cancel_sends_the_words_and_takes_the_buttons_away(self):
        number = await self.ask()
        log = await self.press(route_ask.NO_CALLBACK, number)
        self.assertEqual(log, [("words", chat_refs.ROUTE_NO_WORDS, CHAT, number), ("answer", None), ("keys", None)])
        self.assertEqual((self.asks.asked, self.asks.going), ({}, {}))

    async def test_second_press_starts_nothing_and_cancel_after_go_is_a_stop(self):
        """Кнопки меняются не мгновенно: человек успевает нажать ещё раз."""
        number = await self.ask()
        await self.press(route_ask.GO_CALLBACK, number)
        self.assertEqual(await self.press(route_ask.GO_CALLBACK, number), [("answer", None)])
        self.assertEqual(await self.press(route_ask.NO_CALLBACK, number), [("answer", None), ("stop", CHAT)])

    async def test_second_cancel_says_the_question_is_closed(self):
        number = await self.ask()
        await self.press(route_ask.NO_CALLBACK, number)
        self.assertEqual(await self.press(route_ask.NO_CALLBACK, number),
                         [("answer", route_ask.CLOSED_TEXT), ("keys", None)])

    async def test_button_of_a_question_the_bot_does_not_remember_sends_nothing_to_the_dialogue(self):
        """Бот перезапустился или вопрос сменился: «поехали» без вопроса решала бы модель."""
        number = await self.ask()
        for data in sorted(route_ask.CALLBACKS):
            for query in ({"message_id": number - 1}, {"message_id": number, "chat_id": OTHER}):
                with self.subTest(data=data, query=query):
                    self.assertEqual(await self.press(data, **query),
                                     [("answer", route_ask.CLOSED_TEXT), ("keys", None)])
        self.assertEqual(self.asks.asked, {CHAT: number})  # открытый вопрос чата цел

    async def test_press_is_not_lost_when_the_buttons_cannot_be_changed(self):
        number = await self.ask()
        log = await self.press(route_ask.GO_CALLBACK, number, refuse=True)
        self.assertEqual(log[0], ("words", chat_refs.ROUTE_GO_WORDS, CHAT, number))

    async def test_new_question_takes_the_buttons_of_the_previous_question_and_of_the_route(self):
        first = await self.ask()
        second = await self.ask()
        self.assertEqual((self.bot.keys, self.asks.asked), ([(CHAT, first, None)], {CHAT: second}))
        await self.press(route_ask.GO_CALLBACK, second)
        third = await self.ask()
        self.assertEqual(self.bot.keys[1:], [(CHAT, second, None)])
        self.assertEqual((self.asks.asked, self.asks.going), ({CHAT: third}, {}))

    async def test_chats_do_not_touch_each_others_buttons(self):
        mine, other = await self.ask(), await self.ask(OTHER)
        await route_ask.close(self.bot, OTHER, self.asks)
        self.assertEqual((self.bot.keys, self.asks.asked), ([(OTHER, other, None)], {CHAT: mine}))

    async def test_buttons_telegram_refuses_to_take_away_are_forgotten_anyway(self):
        await self.ask()
        self.bot.refuse = True
        await route_ask.close(self.bot, CHAT, self.asks)
        self.assertEqual(self.asks.asked, {})


if __name__ == "__main__":
    unittest.main()

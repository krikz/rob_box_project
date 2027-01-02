"""Ответ на сообщение сессии координатора ждёт её, а не робота (Telegram, 29.12.2026).

За день робот ответил на четыре реплая сессиям («Кортик: …», «Буран: …», «Рентген: …») и на «Еще передай в пук…»: его он
записал в память и пообещал «передам». Владелец каждый раз писал то же самое заново - уже с «Клод Вектор».
"""

from __future__ import annotations

import asyncio
import sys
import unittest
import unittest.mock
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import rob_box_telegram.auth as auth_module
import rob_box_telegram.handlers.messages as messages
from rob_box_telegram.inbox import for_session, signed_by_session

OWNER = 42
SESSION_TEXT = "Кортик: замок и весы подходят, оба уже стоят в модели ящика."
#: Реплика дословно: ответ на ``SESSION_TEXT``, 22:07:56Z. Робот ответил на неё сам.
REPLY = "Не забывай что робот перемещается и надо это учитывать чтоб там на весах ничего не слетело"
TO_BOARD = "Еще передай в пук что не везде в интерфейсе кнопки живые"
ROBOT_QUESTION = "Маршрут: кухня, зал. Поехали?"


def _message(text: str, quoted: str = "", from_bot: bool = True) -> MagicMock:
    """Сообщение владельца; ``quoted`` - на какое он ответил реплаем, ``from_bot`` - чьё оно."""
    message = MagicMock()
    message.text, message.message_id = text, 7
    message.set_reaction = AsyncMock()
    message.reply_text = AsyncMock()
    message.chat.send_action = AsyncMock()
    message.reply_to_message = SimpleNamespace(
        text=quoted, caption=None, from_user=SimpleNamespace(is_bot=from_bot)) if quoted else None
    return message


class TestForSession(unittest.TestCase):
    def test_a_signed_message_is_of_a_session(self):
        for text in (SESSION_TEXT, "Рентген: лампа учится движению.", "Буран: товарищ Шифу, хаб изучил, вот лист 4"):
            self.assertTrue(signed_by_session(text), text)

    def test_the_words_of_the_robot_are_not_a_signature(self):
        for text in (ROBOT_QUESTION, "Отменил: будильник завтра в семь утра.", "Еду: кухня.", "Нашёл: Тамара.",
                     "🎤 Распознано: код вектор", "Сейчас 12:30.", "Понял, передам: чай.", ""):
            self.assertFalse(signed_by_session(text), text)

    def test_a_reply_to_a_session_is_for_her(self):
        self.assertTrue(for_session(REPLY, _message(REPLY, SESSION_TEXT)))
        self.assertFalse(for_session(REPLY, _message(REPLY)))
        self.assertFalse(for_session("да", _message("да", ROBOT_QUESTION)))
        self.assertFalse(for_session("да", _message("да", "Вопрос: куда едем?", from_bot=False)))

    def test_an_errand_to_the_board_of_the_sessions_is_for_them(self):
        for text in (TO_BOARD, "попроси пожалуйста в кеке про звёздочки", "передай в кек"):
            self.assertTrue(for_session(text), text)
        for text in ("кек, смешно", "что такое пук", "включи музыку"):
            self.assertFalse(for_session(text), text)

    def test_a_misheard_name_is_for_the_session(self):
        for text in ("Клод Вектор, глянь", "Вот вектор еще можешь схематично показать", "Код вектор ты там 1"):
            self.assertTrue(for_session(text), text)


class TestHandlers(unittest.IsolatedAsyncioTestCase):
    def setUp(self) -> None:
        self._allowed_before = auth_module._allowed_users
        auth_module._allowed_users = {OWNER}
        self.node = MagicMock(name="node")
        self.context = MagicMock(name="context")
        self.context.bot_data = {"node": self.node}
        self.context.user_data = {}

    def tearDown(self) -> None:
        auth_module._allowed_users = self._allowed_before

    def _logged(self) -> list:
        return [call.args[0] for call in self.node.get_logger.return_value.info.call_args_list]

    async def _typed(self, message: MagicMock) -> None:
        update = MagicMock(message=message)
        update.effective_chat.id = OWNER
        with unittest.mock.patch.object(messages, "_DEBOUNCE_DELAY", 0):
            await messages.text_message_handler(update, self.context)
            await asyncio.sleep(0.05)

    async def _said(self, message: MagicMock) -> None:
        update = MagicMock(message=message)
        update.effective_chat.id = OWNER
        voice_file = MagicMock(download_as_bytearray=AsyncMock(return_value=bytearray(b"ogg")))
        self.context.bot.get_file = AsyncMock(return_value=voice_file)
        metrics = SimpleNamespace(is_metrics_enabled=lambda: False, record_telegram_message=None)
        with unittest.mock.patch.object(messages, "transcribe_voice", AsyncMock(return_value=message.text)), \
                unittest.mock.patch.dict(sys.modules, {"rob_box_telegram.observability": metrics}):
            await messages.voice_message_handler(update, self.context)

    async def test_a_typed_reply_to_a_session_does_not_reach_the_robot(self):
        await self._typed(_message(REPLY, SESSION_TEXT))
        self.node.forward_to_stt.assert_not_called()
        self.assertEqual(self._logged(), [f"📨 [tg-in] chat_id=42 coordinator=true reply_to={SESSION_TEXT} text={REPLY}"])

    async def test_a_spoken_reply_to_a_session_does_not_reach_the_robot(self):
        await self._said(_message(TO_BOARD))
        self.node.forward_to_stt.assert_not_called()
        self.assertEqual(self._logged(), [f"📨 [tg-in] chat_id=42 coordinator=true text={TO_BOARD}"])

    async def test_an_answer_to_the_robot_still_reaches_it(self):
        await self._typed(_message("да", ROBOT_QUESTION))
        await self._said(_message("который час"))
        self.assertEqual([call.args[0] for call in self.node.forward_to_stt.call_args_list], ["да", "который час"])

    async def test_the_named_coordinator_goes_the_old_way(self):
        """«Клод …» диалог узнаёт и пропускает сам: строка реплики в его топике остаётся (§5 документа)."""
        await self._typed(_message("Клод Вектор, глянь", SESSION_TEXT))
        self.assertEqual(self.node.forward_to_stt.call_args.args[0], "Клод Вектор, глянь")


if __name__ == "__main__":
    unittest.main()

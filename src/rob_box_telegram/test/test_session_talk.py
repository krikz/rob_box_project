"""Пока владелец говорит с сессиями координатора, сообщение без имени - тоже им, а не роботу (Telegram, 27-31.12.2026).

Из 326 сообщений владельца без имени пришли 34, и 31 ждало сессию: продолжение разговора, начатого «Клод Вектор». Отвечал на них
робот - невпопад и с обещаниями, которых не исполнит.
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
from rob_box_telegram.session_talk import TALK_S, SessionTalk

OWNER, GUEST = 42, 43
CALL = "Клод Вектор, доложи обстановку"
GOES_ON = "Огонь, но сейчас скину, что исправить"
ROBOT_QUESTION = "Маршрут: кухня, зал. Поехали?"


def _message(text: str = "", quoted: str = "", from_bot: bool = True) -> MagicMock:
    """Сообщение владельца; ``quoted`` - на какое он ответил реплаем, ``from_bot`` - чьё оно."""
    message = MagicMock()
    message.text, message.caption, message.message_id = text, None, 7
    message.set_reaction = AsyncMock()
    message.reply_text = AsyncMock()
    message.chat.send_action = AsyncMock()
    message.reply_to_message = (
        SimpleNamespace(text=quoted, caption=None, from_user=SimpleNamespace(is_bot=from_bot)) if quoted else None
    )
    return message


class TestSessionTalk(unittest.TestCase):
    def setUp(self) -> None:
        self.now = 1000.0
        self.talk = SessionTalk(clock=lambda: self.now)

    def _takes(self, text: str, chat_id: int = OWNER, quoted: str = "") -> bool:
        return self.talk.takes(chat_id, text, _message(text, quoted))

    def test_the_talk_goes_on_without_the_name(self) -> None:
        self.assertFalse(self._takes(GOES_ON), "разговора с сессиями ещё не было")
        self.assertTrue(self._takes(CALL))
        self.assertTrue(self._takes(GOES_ON))
        self.assertFalse(self._takes(GOES_ON, chat_id=GUEST), "у чата гостя свой разговор")

    def test_every_word_to_the_sessions_prolongs_it(self) -> None:
        self._takes(CALL)
        for _ in range(3):
            self.now += TALK_S - 1
            self.assertTrue(self._takes(GOES_ON))
        self.now += TALK_S
        self.assertFalse(self._takes("покажи карту"), "разговор кончился - безымянное сообщение роботу")

    def test_the_robot_is_called_by_its_name(self) -> None:
        for text in ("Робот, покажи карту", "эй, роббокс, ты где?", "покажи карту, робот"):
            self._takes(CALL)
            self.assertFalse(self._takes(text), text)
            self.assertFalse(self._takes("а где кухня?"), "дальше говорят уже с роботом")

    def test_a_word_about_the_robot_is_not_for_it(self) -> None:
        self._takes(CALL)
        for text in ("Не забывай, что робот перемещается", "это на роботе или на колонке?"):
            self.assertTrue(self._takes(text), text)

    def test_an_answer_to_the_robot_is_for_it(self) -> None:
        self._takes(CALL)
        self.assertFalse(self._takes("да", quoted=ROBOT_QUESTION))
        self._takes(CALL)
        self.assertTrue(
            self._takes("и ещё", quoted="🎤 Распознано: клод вектор, глянь"), "повтор голосового - не слова робота"
        )

    def test_the_map_is_drawn_only_by_the_robot(self) -> None:
        for text in ("покажи карту", "где ты на карте?"):
            self._takes(CALL)
            self.assertFalse(self._takes(text), text)
        self._takes(CALL)
        for text in ("покажи карту проводки", "вернись к этому завтра", "поехали дальше"):
            self.assertTrue(self._takes(text), "без имени робот не едет: " + text)

    def test_a_short_stop_always_reaches_the_robot(self) -> None:
        self._takes(CALL)
        for text in ("стоп", "Стой!", "всё, хватит", "остановись"):
            self.assertFalse(self._takes(text), text)
        self.assertTrue(self._takes("хватит слать картинки по ночам"))
        self.assertTrue(self._takes(GOES_ON), "стоп разговора с сессиями не кончает")


class TestHandlers(unittest.IsolatedAsyncioTestCase):
    def setUp(self) -> None:
        self._allowed_before = auth_module._allowed_users
        auth_module._allowed_users = {OWNER, GUEST}
        self.node = MagicMock(name="node")
        self.context = MagicMock(name="context")
        self.context.bot_data = {"node": self.node}
        self.context.user_data = {}

    def tearDown(self) -> None:
        auth_module._allowed_users = self._allowed_before

    def _forwarded(self) -> list:
        return [call.args[0] for call in self.node.forward_to_stt.call_args_list]

    def _logged(self) -> list:
        return [call.args[0] for call in self.node.get_logger.return_value.info.call_args_list]

    async def _typed(self, text: str) -> MagicMock:
        message = _message(text)
        update = MagicMock(message=message)
        update.effective_chat.id = OWNER
        with unittest.mock.patch.object(messages, "_DEBOUNCE_DELAY", 0):
            await messages.text_message_handler(update, self.context)
            await asyncio.sleep(0.05)
        return message

    async def _said(self, text: str) -> MagicMock:
        message = _message(text)
        update = MagicMock(message=message)
        update.effective_chat.id = OWNER
        voice_file = MagicMock(download_as_bytearray=AsyncMock(return_value=bytearray(b"ogg")))
        self.context.bot.get_file = AsyncMock(return_value=voice_file)
        metrics = SimpleNamespace(is_metrics_enabled=lambda: False, record_telegram_message=None)
        with unittest.mock.patch.object(
            messages, "transcribe_voice", AsyncMock(return_value=text)
        ), unittest.mock.patch.dict(sys.modules, {"rob_box_telegram.observability": metrics}):
            await messages.voice_message_handler(update, self.context)
        return message

    async def _sent(self, chat_id: int, saved: str) -> None:
        update = MagicMock(message=_message())
        update.effective_chat.id = chat_id
        with unittest.mock.patch.object(
            messages, "stash_attachment", AsyncMock(return_value=saved)
        ), unittest.mock.patch.object(
            messages, "attachment_error", MagicMock(return_value="")
        ), unittest.mock.patch.object(
            messages, "SAVE_ATTACHMENTS_FOR", {OWNER}
        ):
            await messages.attachment_message_handler(update, self.context)

    async def test_the_continuation_does_not_reach_the_robot(self) -> None:
        await self._typed(CALL)
        typed = await self._typed(GOES_ON)
        said = await self._said("и свет там поправь")
        self.assertEqual(self._forwarded(), [CALL], "«Клод …» диалог узнаёт и пропускает сам")
        self.assertEqual(
            self._logged()[1:],
            [
                f"📨 [tg-in] chat_id=42 coordinator=true text={GOES_ON}",
                "📨 [tg-in] chat_id=42 coordinator=true text=и свет там поправь",
            ],
        )
        for message in (typed, said):
            message.set_reaction.assert_awaited_with(messages.SESSION_REACTION)

    async def test_the_robot_still_answers_when_nobody_talked_to_the_sessions(self) -> None:
        message = await self._typed("покажи карту")
        self.assertEqual(self._forwarded(), ["покажи карту"])
        message.set_reaction.assert_awaited_once_with(messages.ROBOT_REACTION)

    async def test_a_chat_given_to_the_operator_agent_stays_his(self) -> None:
        self.context.user_data["operator_mode"] = True
        await self._typed("подъедь к двери")
        self.context.bot_data["session_talk"].begin(OWNER)
        await self._typed("теперь назад")
        sent = [call.kwargs["text"] for call in self.node.publish_avatar_command.call_args_list]
        self.assertEqual(sent, ["подъедь к двери", "теперь назад"])

    async def test_words_after_the_picture_of_the_owner_are_for_the_sessions(self) -> None:
        await self._sent(OWNER, "/tmp/tg_inbox/1_7.jpg")
        await self._typed("что тут не так?")
        self.assertEqual(self._forwarded(), [], "снимков робот не видит")
        self.assertIn("coordinator=true file=/tmp/tg_inbox/1_7.jpg text=[вложение]", self._logged()[0])

    async def test_a_picture_of_a_guest_starts_no_talk(self) -> None:
        await self._sent(GUEST, "")
        self.assertIn("chat_id=43 coordinator=false text=[вложение]", self._logged()[0])


if __name__ == "__main__":
    unittest.main()

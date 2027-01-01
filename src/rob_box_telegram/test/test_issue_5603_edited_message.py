"""Правка сообщения в Telegram (#5603): обработчики новых сообщений её не получают, в ``[tg-in]`` идёт ``edited=true``.
Команда, которой у бота нет (#7034): в личке на неё есть ответ, в группе бот молчит.

Маршрут сверяется на настоящей python-telegram-bot: падение было в том, как сама библиотека раздаёт правки
(``MessageHandler`` и ``CommandHandler`` по умолчанию получают и их), подделка библиотеки этого не показывает.
Остальные тесты пакета ставят в ``sys.modules`` подделку ``telegram``; этот файл гоняется отдельным процессом
(G-Run Tests гоняет каждый файл пакета отдельно и перед прогоном сверяет, что настоящая библиотека есть).
"""

from __future__ import annotations

import ast
import asyncio
import inspect
import unittest
import unittest.mock
from pathlib import Path
from unittest.mock import AsyncMock, MagicMock

import telegram

if not hasattr(telegram, "__version__"):  # в процессе подделка библиотеки из соседнего теста
    raise unittest.SkipTest("нужна настоящая python-telegram-bot: файл гоняется отдельным процессом")

from telegram import Update  # noqa: E402

import rob_box_telegram.auth as auth_module  # noqa: E402
import rob_box_telegram.inbox as inbox  # noqa: E402
from rob_box_telegram.handlers import messages  # noqa: E402
from rob_box_telegram.update_routing import register_handlers  # noqa: E402

OWNER_CHAT = 42
STRANGER_CHAT = 777
NODE_FILE = Path(__file__).resolve().parents[1] / "rob_box_telegram" / "telegram_node.py"


def _message(chat_id: int = OWNER_CHAT, **content) -> dict:
    return {
        "message_id": 10,
        "date": 1797114744,
        "chat": {"id": chat_id, "type": "private"},
        "from": {"id": chat_id, "is_bot": False, "first_name": "Шифу"},
        **content,
    }


class _Bot:
    """Что библиотека спрашивает у бота, разбирая обновление и команду: имя и настройки по умолчанию. Сети нет."""

    username = "robbox_bot"
    defaults = None

    def __init__(self) -> None:
        self.send_message = AsyncMock(name="send_message")


def _update(kind: str, chat_id: int = OWNER_CHAT, **content) -> Update:
    """Обновление, как его присылает Telegram: ``kind`` — ``message`` (новое) или ``edited_message`` (правка)."""
    if kind == "edited_message":
        content.setdefault("edit_date", 1797114790)
    return Update.de_json({"update_id": 1, kind: _message(chat_id, **content)}, _Bot())


def _command(name: str, tail: str = "") -> dict:
    return {"text": name + tail, "entities": [{"type": "bot_command", "offset": 0, "length": len(name)}]}


COMMAND = _command("/status")
UNKNOWN_COMMAND = _command("/repl", " p1 >> pluck([0, 2])")
GROUP = {"id": -100500, "type": "supergroup", "title": "мастерская"}
PHOTO = {"photo": [{"file_id": "f", "file_unique_id": "u", "width": 1, "height": 1}], "caption": "Клод, глянь фото"}
VOICE = {"voice": {"file_id": "v", "file_unique_id": "w", "duration": 1}}
_CLIP = {"file_id": "c", "file_unique_id": "d", "width": 480, "height": 852, "duration": 89}
VIDEO = {"video": _CLIP, "caption": "Клод, проверь подпись тестового видео"}
VIDEO_NOTE = {"video_note": {"file_id": "n", "file_unique_id": "m", "length": 240, "duration": 5}}
GIF = {"animation": _CLIP, "document": {"file_id": "c", "file_unique_id": "d"}}


class _App:
    """Приложение бота, которое только запоминает обработчики и раздаёт обновление, как это делает библиотека:
    в каждой группе его получает первый обработчик, чей ``check_update`` согласился."""

    def __init__(self) -> None:
        self.groups: dict = {}

    def add_handler(self, handler, group: int = 0) -> None:
        self.groups.setdefault(group, []).append(handler)

    def routed_to(self, update: Update) -> dict:
        taken = {}
        for group, handlers in sorted(self.groups.items()):
            for handler in handlers:
                check = handler.check_update(update)
                if check is not None and check is not False:
                    taken[group] = handler.callback.__name__
                    break
        return taken


def _named(name: str):
    async def handler(update, context):  # pragma: no cover - в этих тестах обработчики не вызываются
        return None

    handler.__name__ = name
    return handler


def _routed_app() -> _App:
    app = _App()
    register_handlers(
        app,
        commands={"status": _named("status_command")},
        every_update=_named("every_update"),
        callback=_named("callback"),
        edited=_named("edited"),
        voice=_named("voice"),
        attachment=_named("attachment"),
        text=_named("text"),
        unknown_command=_named("unknown_command"),
    )
    return app


class TestUpdateRouting(unittest.TestCase):
    """Кому библиотека отдаст обновление при таблице обработчиков пакета."""

    def setUp(self) -> None:
        self.app = _routed_app()

    def test_new_messages_go_where_they_went(self) -> None:
        self.assertEqual(self.app.routed_to(_update("message", text="Клод привет"))[0], "text")
        self.assertEqual(self.app.routed_to(_update("message", **COMMAND))[0], "status_command")
        self.assertEqual(self.app.routed_to(_update("message", **PHOTO))[0], "attachment")
        self.assertEqual(self.app.routed_to(_update("message", **VOICE))[0], "voice")

    def test_video_is_not_lost(self) -> None:
        """28.12.2026: ролик владельца с просьбой в подписи не взял ни один обработчик - ни ответа, ни строки."""
        for media in (VIDEO, VIDEO_NOTE, GIF):
            self.assertEqual(self.app.routed_to(_update("message", **media))[0], "attachment", media)
        self.assertEqual(self.app.routed_to(_update("edited_message", **VIDEO))[0], "edited")

    def test_edited_text_goes_to_the_edit_handler_not_to_the_text_handler(self) -> None:
        """Робот, 12.12.2026 22:32Z: правка текста пришла в ``text_message_handler`` и уронила его."""
        self.assertEqual(self.app.routed_to(_update("edited_message", text="Клод привет, и ещё"))[0], "edited")

    def test_edited_command_is_not_run_again(self) -> None:
        for command in (COMMAND, UNKNOWN_COMMAND):
            self.assertEqual(self.app.routed_to(_update("edited_message", **command))[0], "edited")

    def test_unknown_command_in_a_private_chat_is_not_lost(self) -> None:
        """#7034: опечатку и убранную команду не получал никто, бот молчал."""
        self.assertEqual(self.app.routed_to(_update("message", **UNKNOWN_COMMAND))[0], "unknown_command")

    def test_unknown_command_in_a_group_is_left_to_other_bots(self) -> None:
        self.assertNotIn(0, self.app.routed_to(_update("message", **{**UNKNOWN_COMMAND, "chat": GROUP})))
        self.assertEqual(self.app.routed_to(_update("message", **{**COMMAND, "chat": GROUP}))[0], "status_command")

    def test_edited_caption_goes_to_the_edit_handler_not_to_the_attachment_handler(self) -> None:
        self.assertEqual(self.app.routed_to(_update("edited_message", **PHOTO))[0], "edited")

    def test_every_update_handler_still_sees_everything(self) -> None:
        for update in (_update("message", text="привет"), _update("edited_message", text="привет!")):
            self.assertEqual(self.app.routed_to(update)[-1], "every_update")

    def test_node_passes_every_handler_the_router_asks_for(self) -> None:
        """Нода зовёт ``register_handlers`` именованными аргументами в потоке бота: расхождение имён там — молчащий бот."""
        tree = ast.parse(NODE_FILE.read_text(encoding="utf-8"))
        calls = [
            node
            for node in ast.walk(tree)
            if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "register_handlers"
        ]
        self.assertEqual(len(calls), 1)
        passed = {keyword.arg for keyword in calls[0].keywords}
        wanted = {
            name
            for name, parameter in inspect.signature(register_handlers).parameters.items()
            if parameter.kind is inspect.Parameter.KEYWORD_ONLY
        }
        self.assertEqual(passed, wanted)


class _HandlerCase(unittest.TestCase):
    """Обработчик на настоящем обновлении: разрешён один чат, нода и бот подставные."""

    def setUp(self) -> None:
        self._allowed_before = auth_module._allowed_users
        auth_module._allowed_users = {OWNER_CHAT}
        self.node = MagicMock(name="node")
        self.context = MagicMock(name="context")
        self.context.bot_data = {"node": self.node}
        self.context.user_data = {}

    def tearDown(self) -> None:
        auth_module._allowed_users = self._allowed_before

    def _logged(self) -> list:
        return [call.args[0] for call in self.node.get_logger.return_value.info.call_args_list]


class TestAttachmentHandler(_HandlerCase):
    """Видео владельца: файл в контейнер, строка координатору с подписью, знак владельцу."""

    def test_owner_video_reaches_the_coordinator_and_the_owner_sees_it_arrived(self) -> None:
        stash = AsyncMock(return_value="/tmp/tg_inbox/1_10.mp4")
        react = AsyncMock()
        with unittest.mock.patch.object(messages, "stash_attachment", stash), \
                unittest.mock.patch.object(messages, "_react", react):
            asyncio.run(messages.attachment_message_handler(_update("message", **VIDEO), self.context))
        self.assertEqual(
            self._logged(),
            ["📨 [tg-in] chat_id=42 coordinator=true file=/tmp/tg_inbox/1_10.mp4 "
             "text=Клод, проверь подпись тестового видео"],
        )
        react.assert_awaited_once()

    def _big(self, path):
        """Видео на 299 МБ, когда числа приложения есть; ``path`` - чем кончилось скачивание."""
        tasks, self.context.application.create_task = [], lambda task: tasks.append(task)
        update = _update("message", video={**_CLIP, "file_size": 299_381_699}, caption="Клод, видео")
        with unittest.mock.patch.object(messages.big_files, "wanted", return_value=True), \
                unittest.mock.patch.object(messages.big_files, "stash", AsyncMock(return_value=path)), \
                unittest.mock.patch.object(messages, "_react", AsyncMock()) as react:
            asyncio.run(messages.attachment_message_handler(update, self.context))
            react.assert_not_awaited()  # пока не сохранено - и знака нет
            asyncio.run(tasks[0])
        return react, [call.kwargs["text"] for call in update.get_bot().send_message.await_args_list]

    def test_big_video_comes_in_the_background_and_is_told_twice(self) -> None:
        react, said = self._big("/tmp/tg_inbox/1_10.mp4")
        self.assertEqual(self._logged(), [
            "📨 [tg-in] chat_id=42 coordinator=true text=Клод, видео",
            "📨 [tg-in] chat_id=42 coordinator=true file=/tmp/tg_inbox/1_10.mp4 text=Клод, видео",
        ])
        react.assert_awaited_once()
        self.assertEqual(len(said), 1)
        self.assertIn("299 МБ", said[0])

    def test_big_video_that_broke_off_is_asked_for_again(self) -> None:
        react, said = self._big("")
        self.assertEqual(len(self._logged()), 1)
        react.assert_not_awaited()
        self.assertIn("ещё раз", said[-1])
        self.assertNotIn("20 МБ", said[-1])

    def _failed(self, owners, **clip):
        update = _update("message", video={**_CLIP, **clip}, caption="Клод, видео")
        self.context.bot.get_file = AsyncMock(side_effect=TimeoutError("не для журнала"))
        with unittest.mock.patch.object(inbox, "SAVE_ATTACHMENTS_FOR", owners), \
                unittest.mock.patch.object(messages, "_react", AsyncMock()) as react:
            asyncio.run(messages.attachment_message_handler(update, self.context))
        self.assertEqual(self._logged(), ["📨 [tg-in] chat_id=42 coordinator=true text=Клод, видео"])
        react.assert_not_awaited()
        return update.get_bot().send_message

    def test_too_large_gets_a_size_explanation_but_no_download(self) -> None:
        reply = self._failed({OWNER_CHAT}, file_size=inbox.MAX_FILE_BYTES + 1)
        self.context.bot.get_file.assert_not_awaited()
        reply.assert_awaited_once()
        self.assertIn("20 МБ", reply.await_args.kwargs["text"])

    def test_unknown_size_and_network_error_do_not_blame_size(self) -> None:
        with self.assertLogs(inbox.__name__, level="WARNING") as logs:
            reply = self._failed({OWNER_CHAT})
        self.context.bot.get_file.assert_awaited_once_with("c")
        reply.assert_awaited_once()
        reason = reply.await_args.kwargs["text"]
        self.assertIn("Не удалось", reason)
        self.assertNotIn("20 МБ", reason)
        self.assertNotIn("не для журнала", reason + str(logs.output))

    def test_authorized_non_owner_gets_neither_success_nor_retry(self) -> None:
        reply = self._failed(set())
        self.context.bot.get_file.assert_not_awaited()
        reply.assert_not_awaited()


class TestEditedMessageHandler(_HandlerCase):
    """Что делает обработчик правки: строка координатору и ничего роботу."""

    def _handle(self, update: Update) -> None:
        asyncio.run(messages.edited_message_handler(update, self.context))

    def test_edit_is_logged_for_the_coordinator_with_the_new_text(self) -> None:
        self._handle(_update("edited_message", text="Клод, сними видео, когда робот едет по коридору"))
        self.assertEqual(
            self._logged(),
            ["📨 [tg-in] chat_id=42 coordinator=true edited=true text=Клод, сними видео, когда робот едет по коридору"],
        )

    def test_edit_is_not_given_to_the_robot_a_second_time(self) -> None:
        self.context.user_data["operator_mode"] = True
        self._handle(_update("edited_message", text="робот, езжай вперёд"))
        self.node.forward_to_stt.assert_not_called()
        self.node.publish_avatar_command.assert_not_called()
        self.assertNotIn("msg_buffer", self.context.user_data)

    def test_edited_caption_is_logged_too(self) -> None:
        self._handle(_update("edited_message", **PHOTO))
        self.assertEqual(self._logged(), ["📨 [tg-in] chat_id=42 coordinator=true edited=true text=Клод, глянь фото"])

    def test_reply_quote_rides_the_edit(self) -> None:
        quoted = _message(text="итог ночи")
        self._handle(_update("edited_message", text="Клод, а видео?", reply_to_message=quoted))
        self.assertEqual(
            self._logged(),
            ["📨 [tg-in] chat_id=42 coordinator=true edited=true reply_to=итог ночи text=Клод, а видео?"],
        )

    def test_stranger_edit_is_ignored_silently(self) -> None:
        update = _update("edited_message", chat_id=STRANGER_CHAT, text="Клод привет")
        self._handle(update)
        self.assertEqual(self._logged(), [])
        update.get_bot().send_message.assert_not_called()

    def test_edit_without_text_or_caption_is_ignored(self) -> None:
        self._handle(_update("edited_message", **VOICE))
        self.assertEqual(self._logged(), [])


class TestUnknownCommandHandler(_HandlerCase):
    """Что видит человек на команду, которой у бота нет (#7034): ответ в чате, роботу ничего."""

    def _handle(self, update: Update) -> dict:
        """Обработать обновление; параметры отправленного в чат сообщения."""
        asyncio.run(messages.unknown_command_handler(update, self.context))
        update.get_bot().send_message.assert_awaited_once()
        return update.get_bot().send_message.await_args.kwargs

    def test_person_is_told_the_command_does_not_exist(self) -> None:
        # Имя с подчёркиванием: в разметке Markdown такое сообщение Telegram не принял бы.
        for name in ("/repl", "/photo_dwn"):
            sent = self._handle(_update("message", **_command(name, " и ещё слова")))
            self.assertEqual((sent["chat_id"], sent["text"]), (OWNER_CHAT, f"Команды {name} нет. Список — /help"))
            self.assertFalse(sent["parse_mode"])

    def test_coordinator_sees_the_message_and_the_robot_gets_nothing(self) -> None:
        self.context.user_data["operator_mode"] = True
        self._handle(_update("message", **UNKNOWN_COMMAND))
        self.assertEqual(self._logged(), ["📨 [tg-in] chat_id=42 coordinator=false text=/repl p1 >> pluck([0, 2])"])
        self.node.forward_to_stt.assert_not_called()
        self.node.publish_avatar_command.assert_not_called()

    def test_stranger_gets_the_usual_refusal(self) -> None:
        sent = self._handle(_update("message", chat_id=STRANGER_CHAT, **UNKNOWN_COMMAND))
        self.assertIn("Access denied", sent["text"])
        self.assertEqual(self._logged(), [])


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Обрыв связи с Telegram (#7185): в журнале предупреждение, опрос продолжается.

Настоящие python-telegram-bot и цикл узла, подменена только сеть. На подделке библиотеки сторож опроса из #5061 был
зелёным, а на роботе не работал: задача опроса лежит в поле с другим именем. Файл гоняется отдельным процессом, как
``test_issue_5603_edited_message.py``.
"""

from __future__ import annotations

import asyncio
import contextlib
import importlib.util
import logging
import os
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import telegram

if not hasattr(telegram, "__version__"):  # в процессе подделка библиотеки из соседнего теста
    raise unittest.SkipTest("нужна настоящая python-telegram-bot: файл гоняется отдельным процессом")

import httpx  # noqa: E402
from telegram.error import BadRequest, Conflict, InvalidToken, NetworkError, TimedOut  # noqa: E402
from telegram.ext import Application, TypeHandler, Updater  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import test_telegram_bridge as bridge  # noqa: E402

bridge._install_fake_rclpy()
if importlib.util.find_spec("PIL") is None:  # commands.py берёт PIL.Image при импорте, в образе CI Pillow нет
    sys.modules["PIL"] = types.ModuleType("PIL")
    sys.modules["PIL"].Image = MagicMock(name="Image")

import rob_box_telegram.telegram_node as node_mod  # noqa: E402
from rob_box_telegram import bot_errors, polling_guard  # noqa: E402

TOKEN = "123456789:" + "A" * 35
NO_LINK = httpx.ConnectError("")  # сбой выкатки 51776632187: текст исключения пустой
USUAL_ANSWERS = {
    "getMe": {"id": 1, "is_bot": True, "first_name": "robot", "username": "robbox_bot"},
    "setMyCommands": True,
    "deleteWebhook": True,
    "getUpdates": [],
}
DEADLINE_S = 20.0

_DEDUP_FILE = Path(__file__).resolve().parents[3] / "scripts/ci/deployment_issue_dedup.py"
_SPEC = importlib.util.spec_from_file_location("deployment_issue_dedup", _DEDUP_FILE)
deploy_check = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(deploy_check)


def _refusal(status: int, description: str) -> httpx.Response:
    return httpx.Response(status, json={"ok": False, "error_code": status, "description": description})


class _Telegram:
    """Серверы Telegram вместо сети: сначала заданные беды по методам, потом обычные ответы."""

    def __init__(self, **troubles) -> None:
        self._troubles = {method: list(replies) for method, replies in troubles.items()}
        self.calls: list = []
        self.polls_answered = 0
        self._deadline = time.monotonic() + DEADLINE_S

    async def request(self, _client, *, url, **_kwargs) -> httpx.Response:
        method = str(url).rsplit("/", 1)[-1]
        self.calls.append(method)
        if self._troubles.get(method):
            trouble = self._troubles[method].pop(0)
            if isinstance(trouble, Exception):
                raise trouble
            return trouble
        self.polls_answered += method == "getUpdates"
        return httpx.Response(200, json={"ok": True, "result": USUAL_ANSWERS[method]})

    def still_waiting(self) -> bool:
        """``rclpy.ok``: узел работает, пока опрос не ответит дважды (или не выйдет время)."""
        return self.polls_answered < 2 and time.monotonic() < self._deadline


class _Run:
    """Один прогон узла: что ответила «сеть» и что попало в журнал."""

    def __init__(self, server: _Telegram, register=None) -> None:
        self.server = server
        self.pauses: list = []
        self.shutdowns = 0
        self.log = MagicMock(name="logger")
        node = node_mod.TelegramNode.__new__(node_mod.TelegramNode)
        node.get_logger = MagicMock(return_value=self.log)
        node._retry_sleep = self.pauses.append
        node._chat_echo_worker = lambda: asyncio.sleep(3600)
        start_polling, shutdown, watch = Updater.start_polling, Application.shutdown, polling_guard.watch_polling

        async def start_polling_fast(updater, **kwargs):
            return await start_polling(updater, **{**kwargs, "poll_interval": 0.01, "timeout": 0})

        async def counted_shutdown(app):
            self.shutdowns += 1
            await shutdown(app)

        replaced = (
            (httpx.AsyncClient, "request", lambda client, **kwargs: server.request(client, **kwargs)),
            (node_mod.rclpy, "ok", server.still_waiting),
            (node_mod, "register_handlers", register or (lambda app, **_handlers: None)),
            (Updater, "start_polling", start_polling_fast),
            (Application, "shutdown", counted_shutdown),
            (polling_guard, "watch_polling", lambda task: watch(task, poll_s=0.01)),
        )
        with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(polling_guard, "POLLING_LOCK_PATH", os.path.join(folder, "polling.lock")))
            for owner, name, stand_in in replaced:
                stack.enter_context(patch.object(owner, name, stand_in))
            node._run_telegram_loop(TOKEN)
            node._polling_lock.release()

    @property
    def warnings(self) -> list:
        return [call.args[0] for call in self.log.warning.call_args_list]

    @property
    def errors(self) -> list:
        return [call.args[0] for call in self.log.error.call_args_list]

    @property
    def starts(self) -> int:
        return self.server.calls.count("getMe")


class PollingOnTheRealLibraryTest(unittest.TestCase):
    def tearDown(self) -> None:
        logging.getLogger("telegram.ext").removeFilter(bot_errors._not_a_retry_duplicate)

    def _run(self, register=None, **troubles) -> _Run:
        """Прогнать узел. Библиотека сама ERROR не пишет, токен в журнал не попадает, опрос в конце жив."""
        with self.assertNoLogs("telegram", level=logging.ERROR):
            done = _Run(_Telegram(**troubles), register)
        self.assertGreaterEqual(done.server.polls_answered, 2, "опрос не вернулся")
        self.assertNotIn(TOKEN, " ".join(done.warnings + done.errors))
        return done

    def test_broken_connection_is_a_warning_and_polling_goes_on(self) -> None:
        done = self._run(getUpdates=[NO_LINK, _refusal(502, "Bad Gateway"), _refusal(500, "Internal Server Error")])

        self.assertEqual(
            done.warnings,
            [
                "Telegram is unreachable (NetworkError: httpx.ConnectError): polling asks again on its own",
                "Telegram is unreachable (NetworkError: Bad Gateway): polling asks again on its own",
                "Telegram is unreachable (NetworkError: Internal Server Error (500)): polling asks again on its own",
            ],
        )
        self.assertEqual(done.errors, [])
        self.assertEqual(done.starts, 1, "ради обрыва связи бота перезапускать незачем")

    def test_second_bot_is_an_error_in_plain_words_and_polling_comes_back(self) -> None:
        refusal = "Conflict: terminated by other getUpdates request"
        done = self._run(getUpdates=[_refusal(409, refusal) for _ in range(3)])

        self.assertEqual(done.errors, [polling_guard.CONFLICT_LOG] * 3)
        self.assertEqual(done.starts, 1)

    def test_rejected_token_ends_polling_and_the_node_starts_the_bot_again(self) -> None:
        """Тут библиотека бросает опрос насовсем: сторож обязан увидеть конец её задачи (#5061)."""
        done = self._run(getUpdates=[_refusal(401, "Unauthorized")])

        self.assertEqual(done.errors, ["Bot crashed (1): InvalidToken: Unauthorized. Retry in 5s"])
        self.assertEqual(done.starts, 2)
        self.assertEqual(done.pauses, [5.0])
        self.assertEqual(done.shutdowns, 2, "умерший опрос не должен мешать закрыть соединения")

    def test_no_link_at_the_start_is_a_warning_and_the_bot_starts_later(self) -> None:
        """``getMe`` и ``deleteWebhook`` библиотека после обрыва не повторяет - бота запускает заново узел."""
        done = self._run(getMe=[NO_LINK, httpx.ConnectTimeout("")], deleteWebhook=[NO_LINK])

        self.assertEqual(
            done.warnings,
            [
                "Telegram is unreachable (NetworkError: httpx.ConnectError): bot start 1 failed, retry in 5s",
                "Telegram is unreachable (TimedOut: Timed out): bot start 2 failed, retry in 10s",
                "Telegram is unreachable (NetworkError: httpx.ConnectError): bot start 3 failed, retry in 15s",
            ],
        )
        self.assertEqual(done.errors, [])
        self.assertEqual(done.pauses, [5.0, 10.0, 15.0])

    def test_token_rejected_at_the_start_is_not_quoted(self) -> None:
        done = self._run(getMe=[_refusal(401, "Unauthorized")])

        self.assertEqual(len(done.errors), 1)
        self.assertIn("The token `<token>` was rejected by the server", done.errors[0])

    def test_token_is_cut_out_of_an_address_and_when_it_is_misspelled(self) -> None:
        for text in (f"https://api.telegram.org/bot{TOKEN}/getMe", "The token `misspelled` was rejected"):
            with self.subTest(text):
                cause = bot_errors.cause_of(NetworkError(text))

                self.assertIn("<token>", cause)
                self.assertNotIn(TOKEN, cause)
                self.assertNotIn("misspelled", cause)


class FailedHandlerTest(unittest.TestCase):
    """Обработчик упал: узел называет причину сам, библиотека трассу не пишет."""

    def _journal(self, exc: Exception) -> MagicMock:
        async def scenario() -> MagicMock:
            log = MagicMock(name="logger")

            async def fail(_update, _context) -> None:
                raise exc

            app = Application.builder().token(TOKEN).build()
            app.add_handler(TypeHandler(object, fail))
            app.add_error_handler(bot_errors.handler_error_reporter(log))
            app._initialized = True  # сеть не нужна: обновление отдаём сами
            await app.process_update({"text": "личная переписка"})
            return log

        with self.assertNoLogs("telegram", level=logging.ERROR):
            return asyncio.run(scenario())

    def test_lost_answer_is_a_warning(self) -> None:
        log = self._journal(TimedOut())

        log.warning.assert_called_once_with(
            "Telegram is unreachable (TimedOut: Timed out): the answer did not reach the chat"
        )
        log.error.assert_not_called()

    def test_broken_handler_is_an_error_with_the_trace_and_without_the_message(self) -> None:
        for exc in (KeyError("chat"), BadRequest("Can't parse entities")):
            with self.subTest(type(exc).__name__):
                log = self._journal(exc)

                log.warning.assert_not_called()
                (line,) = log.error.call_args.args
                self.assertTrue(line.startswith("Telegram handler failed: Traceback"))
                self.assertIn(type(exc).__name__, line)
                self.assertIn("in fail", line)
                self.assertNotIn("личная переписка", line)

    def test_the_node_registers_the_reporter(self) -> None:
        apps = []
        _Run(_Telegram(), lambda app, **_handlers: apps.append(app))

        self.assertEqual(len(apps[0].error_handlers), 1)


class DeployCheckContractTest(unittest.TestCase):
    """Строки узла глазами проверки после выкатки: сеть - предупреждение, остальное красит прогон."""

    NETWORK = (
        NetworkError("httpx.ConnectError: "),
        NetworkError("httpx.ConnectError: [Errno -3] Temporary failure in name resolution"),
        NetworkError("Bad Gateway"),
        NetworkError("Internal Server Error (500)"),
        TimedOut(),
    )
    BROKEN = (Conflict("terminated by other getUpdates request"), InvalidToken("Unauthorized"), KeyError("chat"))

    @staticmethod
    def _written(exc: Exception) -> list:
        """Всё, что узел пишет о таком сбое: посреди опроса, при старте, в обработчике. С уровнем, как в журнале."""
        log = MagicMock(name="logger")
        polling_guard.poll_error_reporter(log)(exc)
        polling_guard.report_restart(log, exc, 1)
        asyncio.run(bot_errors.handler_error_reporter(log)(None, types.SimpleNamespace(error=exc)))
        levels = [("WARN", call.args[0]) for call in log.warning.call_args_list]
        levels += [("ERROR", call.args[0]) for call in log.error.call_args_list]
        return [f"[{level}] [1798197562.581925751] [telegram_node]: {message}" for level, message in levels]

    def _found(self, journal: str, severity: str):
        return deploy_check.extract_relevant_log_line(journal, scope="sound", severity=severity)

    def test_no_link_does_not_fail_the_deployment(self) -> None:
        for exc in self.NETWORK:
            for line in self._written(exc):
                with self.subTest(line):
                    self.assertIsNone(self._found(line, "critical"))
                    self.assertEqual(self._found(line, "warning"), line)

    def test_everything_else_does(self) -> None:
        for exc in self.BROKEN:
            for written in self._written(exc):
                with self.subTest(written.splitlines()[0]):
                    self.assertEqual(self._found(written, "critical"), written.splitlines()[0])


if __name__ == "__main__":
    unittest.main()

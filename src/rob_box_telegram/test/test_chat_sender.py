"""#4243: показ хода процесса и отправка ответа - заглушка бота, часы и сон подменены (без сети и без Telegram)."""

from __future__ import annotations

import asyncio
import logging
import os
import unittest
from unittest import mock
from types import SimpleNamespace

import pytest

from rob_box_telegram import chat_sender as cs

PRIVATE, GROUP = 495039871, -100123


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class Bot:
    """Записывает вызовы Bot API; ``draft_error`` / ``markup_error`` - отказ сервера."""

    def __init__(self, draft_error=None, markup_error=False):
        self.calls, self.draft_error, self.markup_error, self._id = [], draft_error, markup_error, 100

    async def send_chat_action(self, **kw):
        self.calls.append(("action", kw["chat_id"], kw["action"]))

    async def do_api_request(self, endpoint, api_kwargs=None):
        self.calls.append(("api", endpoint, api_kwargs))
        if self.draft_error:
            raise self.draft_error
        return True

    async def send_message(self, **kw):
        if self.markup_error and kw.get("parse_mode"):
            raise ValueError("Bad Request: can't parse entities: Unsupported start tag")
        self._id += 1
        self.calls.append(("send", kw["chat_id"], kw["text"], kw.get("parse_mode"), kw.get("disable_notification")))
        return SimpleNamespace(message_id=self._id)

    async def edit_message_text(self, **kw):
        self.calls.append(("edit", kw["chat_id"], kw["message_id"], kw["text"]))

    async def delete_message(self, **kw):
        self.calls.append(("delete", kw["chat_id"], kw["message_id"]))


def make(bot=None, rich=False, last_incoming=None, draft=True):
    """``draft=True`` - индикатор личного чата черновиком (так написаны тесты черновика); в бою он выключен по
    умолчанию (``DRAFT_ENV``), это проверяют тесты с ``draft=None`` и ``draft=False``."""
    clock = Clock()

    async def sleep(seconds):
        clock.now += seconds
        await asyncio.sleep(0)

    extra = {} if last_incoming is None else {"last_incoming": last_incoming}
    return (
        cs.ChatSender(bot or Bot(), clock=clock, sleep=sleep, log=logging.getLogger("t"), rich=rich, draft=draft, **extra),
        clock,
    )


class Spy(Bot):
    """Бот, который помнит аргументы вызовов целиком: кнопки и цитаты видны только в них."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.sent, self.edited, self.api = [], [], []

    async def send_message(self, **kw):
        self.sent.append(kw)
        return await super().send_message(**kw)

    async def edit_message_text(self, **kw):
        self.edited.append(kw)
        return await super().edit_message_text(**kw)

    async def do_api_request(self, endpoint, api_kwargs=None):
        self.api.append((endpoint, api_kwargs))
        return await super().do_api_request(endpoint, api_kwargs)


async def spin(n=60):
    for _ in range(n):
        await asyncio.sleep(0)


class ChatSenderTest(unittest.IsolatedAsyncioTestCase):
    """Свои сценарии без pytest-asyncio: CI гоняет тесты пакета по одному файлу из его каталога."""

    async def test_typing_starts_at_once_and_repeats_while_the_turn_runs(self):
        sender, _ = make()
        sender.begin(PRIVATE)
        await spin()
        actions = [c for c in sender.bot.calls if c[0] == "action"]
        assert actions and actions[0] == ("action", PRIVATE, "typing") and len(actions) >= 2
        await sender.close()

    async def test_fast_answer_shows_no_progress_and_clears_the_turn(self):
        sender, _ = make()
        sender.begin(PRIVATE)
        sender.set_progress(PRIVATE, "Думаю…")
        await sender.deliver(PRIVATE, "Привет!")
        kinds = [c[0] for c in sender.bot.calls]
        assert "api" not in kinds and "edit" not in kinds
        assert sender.bot.calls[-1] == ("send", PRIVATE, "Привет!", "HTML", None)
        assert PRIVATE not in sender._turns

    async def test_slow_private_turn_streams_a_draft_not_messages(self):
        sender, _ = make()
        sender.begin(PRIVATE)
        sender.set_progress(PRIVATE, "Думаю…")
        await spin(200)
        drafts = [c for c in sender.bot.calls if c[0] == "api"]
        assert drafts and drafts[0][1] == "sendMessageDraft"
        assert drafts[0][2]["chat_id"] == PRIVATE and drafts[0][2]["draft_id"] == cs.DRAFT_ID
        assert "Думаю…" in drafts[0][2]["text"]
        assert not [c for c in sender.bot.calls if c[0] == "send"]  # ни одного нового сообщения
        await sender.close()

    async def test_group_turn_edits_one_progress_message_and_deletes_it_before_the_answer(self):
        sender, _ = make()
        sender.begin(GROUP)
        sender.set_progress(GROUP, "Думаю…")
        await spin(30)
        sender.set_progress(GROUP, "Делаю…")
        await spin(30)
        sends = [c for c in sender.bot.calls if c[0] == "send"]
        edits = [c for c in sender.bot.calls if c[0] == "edit"]
        assert len(sends) == 1 and sends[0][4] is True  # индикатор - один и тихий
        assert edits and all(e[2] == 101 for e in edits) and "Делаю…" in edits[-1][3]
        assert not [c for c in sender.bot.calls if c[0] == "api"]  # в группе черновика нет
        await sender.deliver(GROUP, "Готово.")
        assert sender.bot.calls[-2:] == [("delete", GROUP, 101), ("send", GROUP, "Готово.", "HTML", None)]

    async def test_steps_pile_up_in_one_indicator_and_repeat_is_not_a_new_step(self):
        sender, _ = make()
        sender.begin(GROUP)
        for label in ("Думаю…", "Думаю…", "Ищу в сети…", "Ищу в сети - готово"):
            sender.set_progress(GROUP, label)
        await spin(30)
        shown = [c for c in sender.bot.calls if c[0] == "send"][0][2]
        assert shown == "<i>• Думаю…\n• Ищу в сети…\n⏳ Ищу в сети - готово 3 с</i>"
        await sender.close()

    async def test_rich_messages_go_by_raw_call_when_enabled(self):
        sender, _ = make()
        sender._rich_ok = True
        await sender.deliver(PRIVATE, "Ток 5 < 7", "Ермил")
        assert sender.bot.calls == [("api", "sendRichMessage", {
            "chat_id": PRIVATE, "rich_message": {"html": "<b>Ермил</b>\n<blockquote>Ток 5 &lt; 7</blockquote>"}})]

    async def test_rich_refused_falls_back_to_html_and_is_not_retried(self):
        sender, _ = make(Bot(draft_error=RuntimeError("method not found")))
        sender._rich_ok = True
        await sender.deliver(PRIVATE, "Раз")
        await sender.deliver(PRIVATE, "Два")
        assert [c[0] for c in sender.bot.calls] == ["api", "send", "send"] and sender._rich_ok is False

    async def test_refusal_about_one_chat_does_not_switch_rich_off_for_the_others(self):
        # Приёмка #4243 на роботе 07.12: ответ в несуществующий чат выключил rich всем до перезапуска бота.
        class BadRequest(Exception):  # имена как у telegram.error
            pass

        class Forbidden(Exception):
            pass

        refusals = {1: BadRequest("Chat not found"), 2: Forbidden("Forbidden: bot was blocked by the user")}

        class Picky(Bot):
            async def do_api_request(self, endpoint, api_kwargs=None):
                if api_kwargs["chat_id"] in refusals:
                    raise refusals[api_kwargs["chat_id"]]
                return await super().do_api_request(endpoint, api_kwargs)

            async def send_message(self, **kw):
                if kw["chat_id"] in refusals:
                    raise refusals[kw["chat_id"]]
                return await super().send_message(**kw)

        sender, _ = make(Picky())
        sender._rich_ok = True
        for chat_id, error in ((1, BadRequest), (2, Forbidden)):
            with pytest.raises(error):  # адресату не дошло - отказ виден тому, кто отправлял
                await sender.deliver(chat_id, "Ответ")
        assert sender._rich_ok is True
        await sender.deliver(PRIVATE, "Ответ")
        assert [c[:2] for c in sender.bot.calls] == [("api", "sendRichMessage")]

    async def test_timeout_on_send_is_retried_and_the_reply_is_not_lost(self):
        class TimedOut(Exception):  # имя как у telegram.error.TimedOut
            pass

        class Flaky(Bot):
            fails = 1

            async def send_message(self, **kw):
                if self.fails:
                    self.fails -= 1
                    raise TimedOut("Timed out")
                return await super().send_message(**kw)

        sender, clock = make(Flaky())
        await sender.deliver(PRIVATE, "Ответ")
        assert [c[0] for c in sender.bot.calls] == ["send"] and clock.now >= cs.RETRY_PAUSE_S

    async def test_network_error_gives_up_after_the_attempts_but_bad_request_is_not_retried(self):
        class NetworkError(Exception):
            pass

        class BadRequest(NetworkError):  # как в python-telegram-bot: BadRequest - потомок NetworkError
            pass

        class Down(Bot):
            tries = 0

            async def send_message(self, **kw):
                Down.tries += 1
                raise self.err

        down = Down()
        down.err = NetworkError("no route")
        sender, _ = make(down)
        with pytest.raises(NetworkError):
            await sender.deliver(PRIVATE, "Ответ")
        assert Down.tries == cs.RETRY_ATTEMPTS

        Down.tries = 0
        down.err = BadRequest("Chat not found")
        with pytest.raises(BadRequest):
            await sender.deliver(PRIVATE, "Ответ")
        assert Down.tries == 1

    async def test_rich_timeout_keeps_rich_on_and_the_reply_still_goes_as_html(self):
        class TimedOut(Exception):
            pass

        class Flaky(Bot):
            async def do_api_request(self, endpoint, api_kwargs=None):
                raise TimedOut("Timed out")

        sender, _ = make(Flaky())
        sender._rich_ok = True
        await sender.deliver(PRIVATE, "Ответ")
        assert [c[0] for c in sender.bot.calls] == ["send"] and sender._rich_ok is True

    async def test_rich_is_on_by_default(self):
        with mock.patch.dict(os.environ):
            os.environ.pop(cs.RICH_ENV, None)
            sender, _ = make(rich=None)
        assert sender._rich_ok is True
        await sender.deliver(PRIVATE, "Раз")
        assert [c[0] for c in sender.bot.calls] == ["api"]

    async def test_rich_can_be_switched_off_by_env(self):
        for value in ("0", "false", "No", "OFF"):
            with mock.patch.dict(os.environ, {cs.RICH_ENV: value}):
                sender, _ = make(rich=None)
            assert sender._rich_ok is False, value
            await sender.deliver(PRIVATE, "Раз")
            assert [c[0] for c in sender.bot.calls] == ["send"], value

    async def test_rejected_draft_falls_back_to_one_editable_message_once(self):
        sender, _ = make(Bot(draft_error=RuntimeError("method not found")))
        sender.begin(PRIVATE)
        sender.set_progress(PRIVATE, "Думаю…")
        await spin(200)
        assert len([c for c in sender.bot.calls if c[0] == "api"]) == 1  # больше не пробуем
        assert len([c for c in sender.bot.calls if c[0] == "send"]) == 1
        assert [c for c in sender.bot.calls if c[0] == "edit"]
        await sender.close()

    async def test_turn_without_an_answer_expires_and_removes_the_progress_message(self):
        sender, clock = make()
        sender.begin(GROUP)
        sender.set_progress(GROUP, "Думаю…")
        for _ in range(400):
            await spin(5)
            if GROUP not in sender._turns:
                break
        assert GROUP not in sender._turns and clock.now >= cs.TURN_MAX_S
        assert sender.bot.calls[-1][0] == "delete"

    async def test_markup_rejected_by_telegram_resends_the_same_reply_as_plain_text(self):
        sender, _ = make(Bot(markup_error=True))
        await sender.deliver(PRIVATE, "Ток < 5", "Ермил")
        assert sender.bot.calls == [("send", PRIVATE, "Ермил\nТок < 5", None, None)]

    async def test_other_send_errors_are_not_swallowed(self):
        class Down(Bot):
            async def send_message(self, **kw):
                raise ConnectionError("net down")

        sender, _ = make(Down())
        with pytest.raises(ConnectionError):
            await sender.deliver(PRIVATE, "x")

    async def test_long_reply_goes_as_several_messages_with_link_previews_off(self):
        sent = []

        class Spy(Bot):
            async def send_message(self, **kw):
                sent.append(kw)
                return SimpleNamespace(message_id=1)

        sender, _ = make(Spy())
        await sender.deliver(PRIVATE, "слово " * 2000)
        assert len(sent) >= 3 and all(kw["link_preview_options"] == {"is_disabled": True} for kw in sent)


REF = "tg:495039871:700"
GROUP_REF = "tg:-100123:700"
QUOTE = {"message_id": 700, "allow_sending_without_reply": True}


class StopButtonTest(unittest.IsolatedAsyncioTestCase):
    """#4243: кнопка «стоп» на индикаторе хода и конец хода от хоста."""

    async def test_private_draft_carries_the_native_stop_button(self):
        sender, _ = make(Spy())
        sender.begin(PRIVATE, REF)
        sender.set_progress(PRIVATE, "Думаю…")
        await spin(200)
        endpoint, kwargs = sender.bot.api[0]
        assert endpoint == "sendMessageDraft" and kwargs["can_stop"] is True
        assert "keep_on_stop" not in kwargs  # остановленному ходу показывать нечего
        await sender.close()

    async def test_private_chat_gets_the_message_with_the_inline_stop_button_by_default(self):
        # Приёмка 07.12: родную кнопку черновика приложение владельца не рисует. Кнопка должна быть видна везде.
        with mock.patch.dict(os.environ):
            os.environ.pop(cs.DRAFT_ENV, None)
            sender, _ = make(Spy(), draft=None)
        sender.begin(PRIVATE, REF)
        sender.set_progress(PRIVATE, "Думаю…")
        await spin(30)
        markup = {"inline_keyboard": [[{"text": cs.STOP_LABEL, "callback_data": cs.STOP_CALLBACK}]]}
        assert sender.bot.api == [], "черновик по умолчанию не шлётся"
        assert sender.bot.sent and sender.bot.sent[0]["chat_id"] == PRIVATE
        assert sender.bot.sent[0]["reply_markup"] == markup and sender.bot.sent[0]["disable_notification"] is True
        assert await sender.stop(PRIVATE) is True
        assert sender.bot.calls[-1][0] == "delete", "сообщение-индикатор убрано вместе с кнопкой"

    async def test_draft_indicator_is_switched_on_only_by_an_explicit_env_value(self):
        for value, expected in (("1", True), ("true", True), ("ON", True), ("yes", True), ("", False), ("0", False),
                                ("off", False), ("да", False)):
            with mock.patch.dict(os.environ, {cs.DRAFT_ENV: value}):
                sender, _ = make(draft=None)
            assert sender._draft is expected, value

    async def test_group_progress_message_keeps_an_inline_stop_button_through_edits(self):
        sender, _ = make(Spy())
        sender.begin(GROUP, GROUP_REF)
        sender.set_progress(GROUP, "Думаю…")
        await spin(30)
        sender.set_progress(GROUP, "Делаю…")
        await spin(30)
        markup = {"inline_keyboard": [[{"text": cs.STOP_LABEL, "callback_data": cs.STOP_CALLBACK}]]}
        assert sender.bot.sent[0]["reply_markup"] == markup
        assert sender.bot.edited and all(kw["reply_markup"] == markup for kw in sender.bot.edited)
        await sender.close()

    async def test_stop_removes_the_indicator_and_says_whether_a_turn_was_running(self):
        sender, _ = make(Spy())
        sender.begin(GROUP, GROUP_REF)
        sender.set_progress(GROUP, "Думаю…")
        await spin(30)
        assert await sender.stop(GROUP) is True
        assert GROUP not in sender._turns
        assert sender.bot.calls[-1] == ("delete", GROUP, 101)  # сообщение-индикатор убрано вместе с кнопкой
        assert await sender.stop(GROUP) is False  # второй раз останавливать нечего
        assert await sender.stop(PRIVATE) is False

    async def test_turn_end_clears_the_indicator_of_a_turn_that_said_nothing(self):
        # Ход ответил лицом на роботе или кончился без слов: раньше «печатает» висело до TURN_MAX_S.
        sender, clock = make()
        sender.begin(PRIVATE, REF)
        await spin(10)
        await sender.turn_ended(PRIVATE, REF)
        assert PRIVATE not in sender._turns and clock.now < cs.TURN_MAX_S
        await sender.turn_ended(PRIVATE, REF)  # повтор и конец хода без индикатора — не ошибка

    async def test_turn_end_keeps_the_indicator_while_another_question_waits(self):
        sender, _ = make()
        sender.begin(PRIVATE, REF)
        sender.begin(PRIVATE, "tg:495039871:701")  # второй вопрос, пока идёт первый ход
        await sender.turn_ended(PRIVATE, REF)
        assert PRIVATE in sender._turns
        await sender.turn_ended(PRIVATE, "tg:495039871:701")
        assert PRIVATE not in sender._turns


class ReplyQuoteTest(unittest.IsolatedAsyncioTestCase):
    """#4243: ответ-цитата появляется, когда без неё непонятно, на что ответ."""

    async def test_private_answer_right_under_the_question_has_no_quote(self):
        sender, _ = make(Spy(), last_incoming=lambda _chat: 700)
        await sender.deliver(PRIVATE, "Сейчас 12:30.", ref=REF)
        assert "reply_parameters" not in sender.bot.sent[0]

    async def test_private_answer_is_quoted_once_when_the_human_wrote_something_after_the_question(self):
        sender, _ = make(Spy(), last_incoming=lambda _chat: 703)
        await sender.deliver(PRIVATE, "Сейчас 12:30.", ref=REF)
        await sender.deliver(PRIVATE, "Заряд 80 %.", ref=REF)  # тот же ответ продолжается
        assert sender.bot.sent[0]["reply_parameters"] == QUOTE
        assert "reply_parameters" not in sender.bot.sent[1]

    async def test_quote_appears_on_a_later_part_if_the_human_wrote_in_between(self):
        latest = {"id": 700}
        sender, _ = make(Spy(), last_incoming=lambda _chat: latest["id"])
        await sender.deliver(PRIVATE, "Пою на роботе…", ref=REF)
        latest["id"] = 705
        await sender.deliver(PRIVATE, "Озвучил (12 с).", ref=REF)
        assert "reply_parameters" not in sender.bot.sent[0]
        assert sender.bot.sent[1]["reply_parameters"] == QUOTE

    async def test_group_answer_is_always_quoted_once(self):
        sender, _ = make(Spy(), last_incoming=lambda _chat: 700)
        await sender.deliver(GROUP, "Раз.", ref=GROUP_REF)
        await sender.deliver(GROUP, "Два.", ref=GROUP_REF)
        assert sender.bot.sent[0]["reply_parameters"] == QUOTE
        assert "reply_parameters" not in sender.bot.sent[1]

    async def test_only_the_first_piece_of_a_long_reply_is_quoted(self):
        sender, _ = make(Spy(), last_incoming=lambda _chat: 999)
        await sender.deliver(PRIVATE, "слово " * 2000, ref=REF)
        assert len(sender.bot.sent) >= 3
        assert sender.bot.sent[0]["reply_parameters"] == QUOTE
        assert all("reply_parameters" not in kw for kw in sender.bot.sent[1:])

    async def test_output_without_a_message_ref_is_never_quoted(self):
        # Поздний итог действия приходит вне хода, с id реплики вместо ссылки; чужой чат и мусор — тоже без цитаты.
        sender, _ = make(Spy(), last_incoming=lambda _chat: 999)
        for ref in ("", "3f2a9c0e5b7d4a1f", "tg:42:700", "tg:495039871:0", "tg:495039871:x"):
            await sender.deliver(PRIVATE, "Озвучил.", ref=ref)
        assert all("reply_parameters" not in kw for kw in sender.bot.sent)

    async def test_rich_message_is_quoted_by_the_same_rule(self):
        sender, _ = make(Spy(), rich=True, last_incoming=lambda _chat: 999)
        await sender.deliver(PRIVATE, "Ответ", ref=REF)
        endpoint, kwargs = sender.bot.api[0]
        assert endpoint == "sendRichMessage" and kwargs["reply_parameters"] == QUOTE
        assert not sender.bot.sent

    async def test_progress_indicator_is_not_a_reply(self):
        sender, _ = make(Spy(), last_incoming=lambda _chat: 999)
        sender.begin(GROUP, GROUP_REF)
        sender.set_progress(GROUP, "Думаю…")
        await spin(30)
        assert "reply_parameters" not in sender.bot.sent[0]
        await sender.close()

"""Строка ``[tg-in]`` — контракт с координатором (ADR-0150 PR-12a #3706, docs/process/claude-coordinator-robot-flow.md §5)."""

from __future__ import annotations

import asyncio
import importlib.util
import logging
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

from rob_box_telegram.inbox import (KEEP_FILES, MAX_FILE_BYTES, RETRY_PAUSES_S, TG_IN_MARK, attachment_of, hide_secrets,
                                    log_incoming, quote_of, save_attachment, stash_attachment, stash_secret, tg_in_line)


class TestTgInLine(unittest.TestCase):
    def test_format_is_stable(self):
        self.assertEqual(tg_in_line(495039871, "который час"),
                         "📨 [tg-in] chat_id=495039871 coordinator=false text=который час")

    def test_coordinator_call_is_flagged(self):
        for text in ("Клод привет", "клод, глянь лог", "Claude ping"):
            self.assertIn("coordinator=true", tg_in_line(1, text), text)
        self.assertIn("coordinator=false", tg_in_line(1, "Клодия, привет"))

    def test_multiline_message_stays_one_line(self):
        line = tg_in_line(1, "Клод\nпервая\n  вторая  ")
        self.assertNotIn("\n", line)
        self.assertTrue(line.endswith("text=Клод ⏎ первая ⏎ вторая"))
        self.assertIn("coordinator=true", line)

    def test_logged_through_node_logger(self):
        node = MagicMock()
        log_incoming(node, 5, "привет")
        node.get_logger.return_value.info.assert_called_once_with(f"{TG_IN_MARK} chat_id=5 coordinator=false text=привет")

    def test_without_node_logger_falls_back_to_module_logger(self):
        with self.assertLogs("rob_box_telegram.inbox", level=logging.INFO) as logs:
            log_incoming(object(), 5, "Клод тест")
        self.assertIn("coordinator=true", logs.output[0])

    def test_reply_quote_and_file_go_before_text(self):
        line = tg_in_line(495039871, "Клод глянь", reply_to="старое\nсообщение", file="/tmp/tg_inbox/1_2.jpg")
        self.assertEqual(line, "📨 [tg-in] chat_id=495039871 coordinator=true file=/tmp/tg_inbox/1_2.jpg "
                               "reply_to=старое ⏎ сообщение text=Клод глянь")

    def test_quote_is_cut_and_cannot_forge_the_text_field(self):
        line = tg_in_line(1, "ок", reply_to="a text=подделка " + "я" * 500)
        head, _, tail = line.partition(" text=")
        self.assertEqual(tail, "ок")
        self.assertLessEqual(len(head.split("reply_to=")[1]), 200)

    def test_line_without_extras_keeps_the_old_contract(self):
        self.assertEqual(tg_in_line(1, "привет"), "📨 [tg-in] chat_id=1 coordinator=false text=привет")

    def test_edit_mark_stands_right_after_the_coordinator_flag(self):
        """#5603: ``reply_to`` тянется до `` text=``, поэтому новое поле стоит до него и до ``file``."""
        line = tg_in_line(495039871, "Клод глянь ещё раз", reply_to="старое", file="/tmp/tg_inbox/1_2.jpg", edited=True)
        self.assertEqual(line, "📨 [tg-in] chat_id=495039871 coordinator=true edited=true file=/tmp/tg_inbox/1_2.jpg "
                               "reply_to=старое text=Клод глянь ещё раз")

    def test_edit_mark_is_logged_through_node_logger(self):
        node = MagicMock()
        log_incoming(node, 5, "привет", edited=True)
        node.get_logger.return_value.info.assert_called_once_with(
            f"{TG_IN_MARK} chat_id=5 coordinator=false edited=true text=привет")

    def test_quote_of_takes_text_or_caption_of_replied_message(self):
        msg = MagicMock()
        msg.reply_to_message.text = "про розетку"
        self.assertEqual(quote_of(msg), "про розетку")
        msg.reply_to_message.text = None
        msg.reply_to_message.caption = "подпись"
        self.assertEqual(quote_of(msg), "подпись")
        msg.reply_to_message = None
        self.assertEqual(quote_of(msg), "")


#: Ключи на вид; собраны из частей, чтобы в репозитории не лежало ничего похожего на настоящие.
_BODY = "x7Q2" * 9
KEYS = {
    "tskey-auth-***": "tskey-" + "auth-" + _BODY,
    "github_pat_***": "github" + "_pat_" + _BODY,
    "ghp_***": "gh" + "p_" + _BODY,
    "xoxb-***": "xo" + "xb-" + _BODY,
    "AQVN***": "AQ" + "VN" + _BODY,
    "AIza***": "AI" + "za" + _BODY,
    "sk-***": "s" + "k-" + _BODY,
    "***": "123456789" + ":" + _BODY,
}


class TestSecrets(unittest.TestCase):
    """27.12.2026: ключ Tailscale из чата лёг открытым текстом в журналы трёх контейнеров."""

    def test_key_leaves_only_its_beginning(self):
        for shown, key in KEYS.items():
            self.assertEqual(hide_secrets(f"поставь --auth-key={key} и проверь"), f"поставь --auth-key={shown} и проверь")
        jwt = ".".join(["eyJ" + _BODY] * 3)
        self.assertEqual(hide_secrets(f"токен {jwt}"), "токен ***")

    def test_ordinary_words_and_links_stay(self):
        for text in ("Клод, напомни в 18:30 про лампу 12345678", "https://example.com/news/sk-hynix-chips",
                     "chat_id=495039871 coordinator=true", "ssh -p 2222 root@100.85.211.116", ""):
            self.assertEqual(hide_secrets(text), text)

    def test_tg_in_line_hides_the_key_in_text_and_in_quote(self):
        key = KEYS["tskey-auth-***"]
        line = tg_in_line(495039871, f"Клод Вектор tailscale up --auth-key={key}", reply_to=f"вот {key}")
        self.assertNotIn(_BODY, line)
        self.assertTrue(line.endswith("reply_to=вот tskey-auth-*** text=Клод Вектор tailscale up --auth-key=tskey-auth-***"))

    def test_owner_message_with_a_key_is_kept_whole_in_a_file(self):
        text = f"Клод, ключ {KEYS['ghp_***']}"
        with tempfile.TemporaryDirectory() as root:
            path = stash_secret(text, 9, 495039871, root)
            self.assertTrue(path.endswith("_9.txt"))
            self.assertEqual(Path(path).read_text(encoding="utf-8"), text)

    def test_no_file_without_a_key_or_from_another_chat(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertEqual(stash_secret("который час", 9, 495039871, root), "")
            self.assertEqual(stash_secret(KEYS["ghp_***"], 9, 123, root), "")
            self.assertEqual(os.listdir(root), [])

    def test_log_reader_of_the_supervisor_hides_the_same_keys(self):
        """``read_logs`` отдаёт журнал модели и в чат: ключ, осевший там раньше, прячет ``redact_log_text``."""
        source = Path(__file__).resolve().parents[2] / "rob_box_voice" / "rob_box_voice" / "utils" / "redact.py"
        spec = importlib.util.spec_from_file_location("redact_of_voice", source)
        redact = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(redact)
        for key in KEYS.values():
            self.assertNotIn(_BODY, redact.redact_log_text(f"text=вот {key} поставь"))
            self.assertNotIn(_BODY, redact.redact_log_text(f"up --auth-key={key}"))


class TestAttachments(unittest.TestCase):
    def test_saved_under_code_built_name_and_pruned(self):
        with tempfile.TemporaryDirectory() as root:
            path = save_attachment(b"data", 77, "J/PG", root, clock=lambda: 1000)
            self.assertEqual(path, os.path.join(root, "1000_77.jpg"))
            self.assertEqual(open(path, "rb").read(), b"data")
            for n in range(KEEP_FILES + 5):
                save_attachment(b"x", n, "bin", root, clock=lambda n=n: 2000 + n)
            self.assertEqual(len(os.listdir(root)), KEEP_FILES)

    def test_empty_or_huge_is_not_saved(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertIsNone(save_attachment(b"", 1, "jpg", root))
            self.assertEqual(os.listdir(root), [])

    def test_only_owner_chat_attachments_are_downloaded(self):
        bot, message = MagicMock(), MagicMock()
        message.photo = [MagicMock(file_id="small"), MagicMock(file_id="big")]
        message.message_id = 9
        with tempfile.TemporaryDirectory() as root:
            self.assertEqual(asyncio.run(stash_attachment(bot, message, 123, root)), "")
            bot.get_file.assert_not_called()

            async def get_file(file_id):
                self.assertEqual(file_id, "big")
                tg_file = MagicMock()

                async def download(read_timeout):
                    return bytearray(b"jpegbytes")

                tg_file.download_as_bytearray = download
                return tg_file

            bot.get_file = get_file
            path = asyncio.run(stash_attachment(bot, message, 495039871, root))
            self.assertTrue(path.startswith(root) and path.endswith("_9.jpg"))
            self.assertEqual(open(path, "rb").read(), b"jpegbytes")

    def download_after(self, *failures):
        """Путь вложения, если скачивание сперва кончается этими отказами; паузы между попытками."""
        answers = [*failures, bytearray(b"jpegbytes")]
        bot = MagicMock()
        bot.get_file = AsyncMock(return_value=SimpleNamespace(download_as_bytearray=AsyncMock(side_effect=answers)))
        message = SimpleNamespace(photo=[SimpleNamespace(file_id="big")], message_id=9)
        with tempfile.TemporaryDirectory() as root, patch("asyncio.sleep", new_callable=AsyncMock) as sleep, \
                self.assertLogs("rob_box_telegram.inbox", level=logging.WARNING):
            path = asyncio.run(stash_attachment(bot, message, 495039871, root))
        return path, [call.args[0] for call in sleep.call_args_list]

    def test_blink_of_the_network_does_not_lose_the_photo(self):
        """29.12.2026 так пропали два снимка владельца: TimedOut и NetworkError."""
        timed_out, network = type("TimedOut", (Exception,), {}), type("NetworkError", (Exception,), {})
        path, pauses = self.download_after(timed_out(), network())
        self.assertTrue(path.endswith("_9.jpg"))
        self.assertEqual(pauses, list(RETRY_PAUSES_S))
        self.assertEqual(self.download_after(timed_out(), timed_out(), timed_out())[0], "")

    def test_refusal_is_not_repeated(self):
        path, pauses = self.download_after(type("BadRequest", (Exception,), {})())
        self.assertEqual((path, pauses), ("", []))

    def test_video_and_gif_are_mp4_and_a_gif_is_not_taken_twice(self):
        video, gif = SimpleNamespace(file_id="v"), SimpleNamespace(file_id="g")
        self.assertEqual(attachment_of(SimpleNamespace(video=video)), (video, "mp4"))
        both = SimpleNamespace(animation=gif, document=SimpleNamespace(file_name="x.mp4"))
        self.assertEqual(attachment_of(both), (gif, "mp4"))

    def test_too_big_video_is_told_without_a_download(self):
        bot = MagicMock()
        bot.get_file = AsyncMock()
        clip = SimpleNamespace(file_id="v", file_size=MAX_FILE_BYTES + 1)
        with self.assertLogs("rob_box_telegram.inbox", level=logging.WARNING) as logs:
            self.assertEqual(asyncio.run(stash_attachment(bot, SimpleNamespace(video=clip), 495039871)), "")
        self.assertIn("до 20 МБ", logs.output[0])
        bot.get_file.assert_not_called()


if __name__ == "__main__":
    unittest.main()

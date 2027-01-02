"""Вложения больше 20 МБ: с числами владельца берём по MTProto, без них - всё как раньше."""

import asyncio
import os
import sys
import tempfile
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

from rob_box_telegram import big_files, inbox

OWNER = 495039871
KEYS = {"TELEGRAM_API_ID": "1234567", "TELEGRAM_API_HASH": "0123456789abcdef0123456789abcdef"}


def _clip(size):
    return SimpleNamespace(message_id=77, video=SimpleNamespace(file_id="v", file_size=size))


def _telethon(download):
    """Подставная библиотека: вход бота, одно сообщение и ``download``."""
    client = MagicMock()
    client.connect, client.disconnect, client.sign_in = AsyncMock(), AsyncMock(), AsyncMock()
    client.is_user_authorized = AsyncMock(return_value=False)
    client.get_messages = AsyncMock(return_value=SimpleNamespace(id=77))
    client.download_media = AsyncMock(side_effect=download)
    client.session.save.return_value = "вход"
    library, sessions = ModuleType("telethon"), ModuleType("telethon.sessions")
    library.TelegramClient, sessions.StringSession = MagicMock(return_value=client), MagicMock()
    return client, {"telethon": library, "telethon.sessions": sessions}


class TestWanted(unittest.TestCase):
    def wanted(self, size, chat=OWNER, keys=KEYS):
        with patch.dict(os.environ, keys):
            return big_files.wanted(_clip(size), chat)

    def test_only_big_files_of_the_owner_and_only_with_the_keys(self):
        self.assertTrue(self.wanted(299_381_699))
        self.assertFalse(self.wanted(inbox.MAX_FILE_BYTES))  # такие отдаёт и Bot API
        self.assertFalse(self.wanted(big_files.MAX_BIG_BYTES + 1))
        self.assertFalse(self.wanted(299_381_699, chat=123))
        for broken in ({"TELEGRAM_API_ID": ""}, {"TELEGRAM_API_HASH": ""}, {"TELEGRAM_API_ID": "не число"}):
            self.assertFalse(self.wanted(299_381_699, keys={**KEYS, **broken}), broken)


class TestStash(unittest.TestCase):
    def stash(self, download, root):
        client, modules = _telethon(download)
        with patch.dict(os.environ, KEYS), patch.dict(sys.modules, modules), patch.object(big_files, "_session", ""):
            return client, asyncio.run(big_files.stash("1:токен", _clip(299_381_699), root))

    def test_file_lands_where_the_coordinator_looks(self):
        async def download(message, file):
            with open(file, "wb") as out:
                out.write(b"video")
            return file

        with tempfile.TemporaryDirectory() as root:
            client, path = self.stash(download, root)
            self.assertRegex(os.path.basename(path), r"^\d+_77\.mp4$")
            with open(path, "rb") as saved:
                self.assertEqual(saved.read(), b"video")
        client.sign_in.assert_awaited_once_with(bot_token="1:токен")
        client.get_messages.assert_awaited_once_with(None, ids=77)
        client.disconnect.assert_awaited_once()

    def test_half_a_file_does_not_stay_and_the_token_is_not_logged(self):
        async def download(message, file):
            with open(file, "wb") as out:
                out.write(b"vi")
            raise ConnectionError("https://api.telegram.org/bot1:токен/…")

        with tempfile.TemporaryDirectory() as root, self.assertLogs(big_files.__name__, "WARNING") as logs:
            client, path = self.stash(download, root)
            self.assertEqual((path, os.listdir(root)), ("", []))
        self.assertNotIn("токен", str(logs.output))
        client.disconnect.assert_awaited_once()


class TestPrune(unittest.TestCase):
    def test_big_files_push_the_old_ones_out_but_the_newest_stays(self):
        with tempfile.TemporaryDirectory() as root, patch.object(inbox, "KEEP_BYTES", 100):
            for number, size in enumerate((60, 60, 30, 300)):
                with open(os.path.join(root, f"100{number}_1.mp4"), "wb") as out:
                    out.write(b"x" * size)
                inbox.prune(root)
            self.assertEqual(os.listdir(root), ["1003_1.mp4"])


if __name__ == "__main__":
    unittest.main()

"""Песня робота файлом в чат («спой хором … и пришли сюда файл», «пришли мне эту песню», #5542): id из
``DialogOutput(kind=song)``, байты с диска кэша, отправка - ``ChatSender``. Сеть и ROS не нужны: бот подставной, кэш -
временная папка.
"""

from __future__ import annotations

import asyncio
import json
import logging
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_telegram import song_file
from rob_box_telegram.chat_sender import ChatSender

TRACK = "0123456789abcdef0123456789abcdef"
MP3 = b"ID3-mp3-bytes"
REPO = Path(__file__).resolve().parents[3]


class Bot:
    def __init__(self, broken=False):
        self.audios, self.messages, self.tries, self.broken = [], [], 0, broken

    async def send_audio(self, **kw):
        self.tries += 1
        if self.broken:
            raise RuntimeError("telegram refused")
        self.audios.append(kw)
        return SimpleNamespace(message_id=1)

    async def send_message(self, **kw):
        self.messages.append(kw)
        return SimpleNamespace(message_id=2)


@pytest.fixture
def cache(tmp_path, monkeypatch):
    """Кэш музыки робота с одной песней."""
    monkeypatch.setattr(song_file, "LIBRARY", tmp_path)
    (tmp_path / TRACK).mkdir()
    (tmp_path / TRACK / "track.mp3").write_bytes(MP3)
    return tmp_path


def _payload(title="Снег во дворе", track_id=TRACK, performer="Хор робота"):
    return json.dumps({"id": track_id, "title": title, "performer": performer}, ensure_ascii=False)


def _send(bot, payload):
    asyncio.run(song_file.deliver(ChatSender(bot, rich=False), 7, payload))


def test_the_song_goes_out_as_an_audio_file_with_its_title(cache):
    bot = Bot()

    _send(bot, _payload())

    [sent] = bot.audios
    assert (sent["chat_id"], sent["audio"]) == (7, MP3)
    assert (sent["title"], sent["filename"], sent["performer"]) == ("Снег во дворе", "Снег во дворе.mp3", "Хор робота")
    assert bot.messages == []


def test_the_upload_has_a_minute_not_the_five_seconds_of_the_library(cache):
    """Срок короче выгрузки - и повтор шлёт ту же песню второй раз."""
    bot = Bot()

    _send(bot, _payload())

    assert bot.audios[0]["read_timeout"] == bot.audios[0]["write_timeout"] == 60.0


def _write_words(cache, lyrics):
    meta = json.dumps({"id": TRACK, "lyrics": lyrics}, ensure_ascii=False)
    (cache / TRACK / "meta.json").write_text(meta, encoding="utf-8")


def test_the_words_of_the_song_go_as_a_caption(cache):
    """В пении слова на слух разобрать трудно (товарищ Шифу, 26.12) - они едут вместе с файлом, как их пишут."""
    _write_words(cache, "[Куплет]\nСнег ле\u0301г во дворе\u0301,\nпляшет хор.\n\n[Припев]\nЭй, сне\u0301г!\n")
    bot = Bot()

    _send(bot, _payload())

    assert bot.audios[0]["caption"] == "Снег лег во дворе,\nпляшет хор.\n\nЭй, снег!"
    assert bot.messages == []


def test_words_longer_than_a_caption_follow_the_file(cache):
    line = "Снег идёт, и песня длится"
    words = "\n".join([line] * 60)
    _write_words(cache, words)
    bot = Bot()

    _send(bot, _payload())

    assert len(words) > song_file.CAPTION_MAX and bot.audios[0]["caption"] is None
    assert "\n".join(message["text"] for message in bot.messages) == words


@pytest.mark.parametrize("meta", [
    None, "не json", "[]", "{}", '{"lyrics": null}', '{"lyrics": ""}', '{"lyrics": "[Проигрыш]"}',
])
def test_a_song_without_words_goes_alone(cache, meta):
    if meta is not None:
        (cache / TRACK / "meta.json").write_text(meta, encoding="utf-8")
    bot = Bot()

    _send(bot, _payload())

    assert bot.audios[0]["audio"] == MP3 and bot.audios[0]["caption"] is None
    assert bot.messages == []


@pytest.mark.parametrize("title, shown", [("", "Песня"), (None, "Песня"), ("  ", "Песня"), ("я" * 300, "я" * 100)])
def test_a_title_is_always_there_and_short(title, shown):
    assert song_file.parse_payload(_payload(title)) == (TRACK, shown, "Хор робота")


@pytest.mark.parametrize("performer, shown", [("Хор робота", "Хор робота"), ("", "Роббокс"), (None, "Роббокс")])
def test_the_performer_is_named_by_the_owner_of_the_music(performer, shown):
    """До 25.12 «Хор робота» стоял у каждой записи - и у песни, которую пел один голос."""
    assert song_file.parse_payload(_payload(performer=performer))[2] == shown


@pytest.mark.parametrize("bad", [
    "не json", "", "[]", "7", '{"title": "Снег"}', '{"id": 5}', '{"id": ""}', '{"id": "../../../etc/passwd"}',
    json.dumps({"id": TRACK[:-1]}), json.dumps({"id": TRACK + "0"}), json.dumps({"id": TRACK.upper()}),
    json.dumps({"id": "../" + TRACK[3:]}), json.dumps({"id": [TRACK]}),
])
def test_what_is_not_a_cache_id_reads_no_file(cache, bad):
    bot = Bot()

    _send(bot, bad)

    assert song_file.parse_payload(bad) is None
    assert bot.audios == [] and [message["text"] for message in bot.messages] == [song_file.NO_FILE]


def test_a_song_missing_from_the_cache_is_said_honestly(cache):
    bot = Bot()

    _send(bot, _payload(track_id="f" * 32))

    assert bot.audios == [] and [message["text"] for message in bot.messages] == [song_file.NO_FILE]


def test_an_empty_file_is_not_a_song(cache):
    (cache / TRACK / "track.mp3").write_bytes(b"")
    bot = Bot()

    _send(bot, _payload())

    assert bot.audios == [] and [message["text"] for message in bot.messages] == [song_file.NO_FILE]


@pytest.mark.parametrize("broken", [False, True])
def test_the_journal_tells_a_sent_song_from_a_refused_one(cache, caplog, monkeypatch, broken):
    """Вопрос «файл пришёл?» 24.12 по журналу решить было нельзя: в нём оставались только неудачи."""

    async def no_wait(_seconds):
        return None

    monkeypatch.setattr(asyncio, "sleep", no_wait)
    with caplog.at_level(logging.INFO):
        _send(Bot(broken=broken), _payload())

    sent = [record.getMessage() for record in caplog.records if "песня отправлена" in record.getMessage()]
    assert sent == ([] if broken else [f"песня отправлена chat=7 id={TRACK} «Снег во дворе»"])


def test_a_refusal_of_telegram_is_said_honestly(cache, monkeypatch):
    async def no_wait(_seconds):
        return None

    monkeypatch.setattr(asyncio, "sleep", no_wait)
    bot = Bot(broken=True)

    _send(bot, _payload())

    assert bot.tries == 1, "отказ не сетевой - повторять нечего"
    assert [message["text"] for message in bot.messages] == [song_file.SEND_FAILED]


def test_the_kind_and_the_cache_are_the_same_on_both_sides():
    """Шлёт песню владелец музыки, файл бот берёт из его кэша: вид и том читаем из самих файлов."""
    post = (REPO / "src/rob_box_mcp_tools/rob_box_mcp_tools/engine/gen/song_post.py").read_text(encoding="utf-8")
    assert f'SONG_FILE = "{song_file.SONG_KIND}"' in post
    assert f'PERFORMER = "{song_file.PERFORMER_DEFAULT}"' in post
    compose = (REPO / "docker/sound/docker-compose.yaml").read_text(encoding="utf-8")
    assert f"- ./data/voice/music_library:{song_file.LIBRARY.as_posix()}:ro" in compose

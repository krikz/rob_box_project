"""Студия одна, ботов и хозяев несколько: у канала свой бот, свои хозяева и свои черновики (#6310)."""

import json
import re
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_channel_bot as bots  # noqa: E402
import studio_channel_issue as issue  # noqa: E402
import studio_channels as channels  # noqa: E402
import studio_inbox as inbox  # noqa: E402
import studio_state as st  # noqa: E402

SHIFU = cs.SHIFU_CHAT_ID
COACH = 777001
COACH_USER = {"id": COACH, "first_name": "Анна", "username": "ski_coach"}
NOW = 1_797_700_000.0
NOW_DT = datetime(2026, 12, 19, 18, tzinfo=timezone.utc)
CFG = {"dir": "/fs", "ref": "a" * 40, "repo": "", "workers": 3}
POST = "<b>Как проходит занятие</b>\n\nДетские занятия — индивидуально и в мини-группах."
QUIET = {"out": lambda *_: None}
CANT_WRITE = "Forbidden: bot can't initiate conversation with a user"


@pytest.fixture
def ski(tmp_path, monkeypatch):
    """Канал со своим ботом (токен в окружении), медиатекой во временной папке и одним видео на входе."""
    media = tmp_path / "ski-media"
    (media / "incoming").mkdir(parents=True)
    (media / "incoming" / "telegram-1.mp4").write_bytes(b"footage")
    path = tmp_path / "channels.json"
    path.write_text(json.dumps({"channels": [{
        "id": "ski", "title": "@SkiSchool", "aliases": ["лыж"], "media": str(media),
        "profile": "profiles/ski/profile.json", "brand": "profiles/ski/brand.json", "folder": "incoming", "count": 5,
        "publish_to": "@SkiSchool", "bot_token_env": "SKI_BOT_TOKEN",
    }]}, ensure_ascii=False), encoding="utf-8")  # fmt: skip
    monkeypatch.setenv("STUDIO_CHANNELS", str(path))
    monkeypatch.setenv("SKI_BOT_TOKEN", "123:test-only")
    monkeypatch.setenv("STUDIO_CHANNEL_AGENT", "0")  # просьбы словами — старый путь; модель студии: test_..._channel_agent
    monkeypatch.setattr(channels, "NOTICE_INTERVAL", 0.0)
    monkeypatch.setattr(lib, "video_meta", lambda video: {"width": 1080, "height": 1920, "duration": 22, "supports_streaming": True})
    monkeypatch.setattr(bots, "USERNAMES", {})
    return issue.channel_of("ski")


@pytest.fixture
def state_path(tmp_path):
    return tmp_path / "state.json"


class ChannelBot:
    """Подставной бот канала: что и кому сказал, какие подписи правил; писать тем, кто бота не открывал, нельзя."""

    def __init__(self, token="bot-token", blocked=(), updates=()):
        self.token = token
        self.blocked = set(blocked)
        self.updates = list(updates)
        self.said, self.edits, self.answers, self.media, self.copies, self.captions = [], [], [], [], [], []

    def _sent(self):
        return 500 + len(self.media) + len(self.copies)

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        if chat_id in self.blocked:
            return {"ok": False, "description": CANT_WRITE}
        self.said.append((chat_id, text, keyboard))
        return {"ok": True, "result": {"message_id": 900 + len(self.said)}}

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        self.edits.append((chat_id, message_id, text))
        return {"ok": True}

    def edit_message_caption(self, chat_id, message_id, caption, keyboard=None):
        self.captions.append((chat_id, message_id, caption, keyboard))
        return {"ok": True}

    def answer_callback(self, callback_id, text=""):
        self.answers.append(text)
        return {"ok": True}

    def get_file(self, file_id):
        return {"ok": True, "result": {"file_path": f"videos/{file_id}.mp4", "file_size": 2048}}

    def download_file(self, file_path, dest):
        Path(dest).write_bytes(b"footage")
        return ""

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        if chat_id in self.blocked:
            return {"ok": False, "description": CANT_WRITE}
        self.media.append((chat_id, Path(path), caption, keyboard))
        video = {"file_id": "video-file-1", "width": 1080, "height": 1920, "duration": 22}
        return {"ok": True, "result": {"message_id": self._sent(), "video": video}}

    def send_video_id(self, chat_id, file_id, caption="", keyboard=None):
        if chat_id in self.blocked:
            return {"ok": False, "description": CANT_WRITE}
        self.copies.append((chat_id, file_id, caption, keyboard))
        return {"ok": True, "result": {"message_id": self._sent()}}

    def get_updates(self, offset, timeout=30):
        batch, self.updates = self.updates, []
        return batch

    def get_me(self):
        return {"ok": True, "result": {"username": "ski_studio_bot"}}


class Engine:
    """Подставной движок: раскадровка, подпись и ролик выпуска."""

    def __call__(self, cmd, **kwargs):
        if cmd[0] == "git":
            return subprocess.CompletedProcess(cmd, 0, stdout="a" * 40 + "\n", stderr="")
        args = cmd[3:]
        if args[0] == "reel":
            Path(args[args.index("--out") + 1]).write_text(json.dumps({"id": "ski-reel"}), encoding="utf-8")
            Path(args[args.index("--caption-out") + 1]).write_text(POST + "\n", encoding="utf-8")
        if args[0] == "render":
            Path(args[2]).write_bytes(b"mp4")
            Path(args[2]).with_name("reel.cover.jpg").write_bytes(b"jpg")
        return subprocess.CompletedProcess(cmd, 0, stdout="готово", stderr="")


def message(chat, message_id, text="", caption="", video=False, user=None, **extra):
    item = {"chat": {"id": chat, "type": "private"}, "from": user or {"id": chat}, "message_id": message_id}
    if text:
        item["text"] = text
    if caption:
        item["caption"] = caption
    if video or caption:
        item["video"] = {"file_id": f"file-{chat}-{message_id}", "file_size": 2048, "file_name": "video.mp4"}
    item.update(extra)
    return {"update_id": message_id, "message": item}


def press(bot, channel, state_path, data, sender=SHIFU, chat=None, message_id=901, user=None):
    callback = {
        "id": "c1", "data": data, "from": user or {"id": sender, "first_name": "Шифу"},
        "message": {"message_id": message_id, "chat": {"id": sender if chat is None else chat}},
    }  # fmt: skip
    return bots.handle(bot, channel, {"update_id": 1, "callback_query": callback}, state_path, **QUIET)


def two_owners(channel):
    bots.save_owners(channel, [{"id": SHIFU, "name": "Шифу"}, {"id": COACH, "name": "Анна (@ski_coach)"}])


def test_without_a_token_the_studio_bot_stays_and_shifu_is_the_default_owner(ski, monkeypatch):
    assert bots.load_owners(ski) == [{"id": SHIFU, "name": "Шифу"}], "нет owners.json — хозяин Шифу"
    made = []
    bot, chats = bots.delivery(ski, make_bot=lambda token: made.append(token) or "bot канала")
    assert (bot, chats, made) == ("bot канала", [SHIFU], ["123:test-only"])
    monkeypatch.delenv("SKI_BOT_TOKEN")
    assert bots.delivery(ski, make_bot=lambda token: pytest.fail("без токена бот не создаётся")) == (None, [])
    bots.owners_path(ski).write_text("{битый", encoding="utf-8")
    assert bots.owner_ids(ski) == [SHIFU], "битый файл хозяев не оставляет канал без кнопок"


def test_owner_files_go_to_the_channel_library_under_their_own_names_with_one_counter_per_chat(ski, state_path):
    two_owners(ski)
    bot, incoming = ChannelBot(), ski["media"] / "incoming"
    assert bots.handle(bot, ski, message(SHIFU, 12, caption="Подпись: первый спуск без палок"), state_path, **QUIET) == "file"
    clip = incoming / f"telegram-{SHIFU}-12.mp4"
    assert clip.read_bytes() == b"footage"
    assert clip.with_suffix(".txt").read_text(encoding="utf-8") == "первый спуск без палок\n", "явная подпись — на экран"
    bots.handle(bot, ski, message(SHIFU, 13, caption="вот ещё с горки"), state_path, **QUIET)
    assert (incoming / f"telegram-{SHIFU}-13.note.txt").read_text(encoding="utf-8") == "вот ещё с горки\n"
    assert not (incoming / f"telegram-{SHIFU}-13.txt").exists(), "попутные слова на экран не идут"
    assert len(bot.said) == 1 and bot.said[0][1].startswith("Принято файлов: 1") and "РОББОКС" not in bot.said[0][1]
    assert bot.edits[-1][2].startswith("Принято файлов: 2"), "серия файлов правит одно сообщение"
    bots.handle(bot, ski, message(SHIFU, 13, caption="вот ещё с горки"), state_path, **QUIET)
    assert len(bot.said) == 1 and len(bot.edits) == 1, "повтор апдейта — не новый файл"
    # у каждого чата с ботом свои номера сообщений: тот же номер у Анны — другой файл со своим счётчиком
    assert bots.handle(bot, ski, message(COACH, 12, video=True), state_path, **QUIET) == "file"
    assert (incoming / f"telegram-{COACH}-12.mp4").is_file() and clip.is_file()
    assert bot.said[-1][0] == COACH and bot.said[-1][1].startswith("Принято файлов: 1")
    # после перерыва дольше получаса — новая серия
    later = time.time() + channels.TARGET_TTL + 60
    bots.handle(bot, ski, message(SHIFU, 14, video=True), state_path, now=later, **QUIET)
    assert bot.said[-1][0] == SHIFU and bot.said[-1][1].startswith("Принято файлов: 1")


def test_big_files_texts_stickers_and_start_from_an_owner(ski, state_path):
    bot, media = ChannelBot(), ski["media"]
    big = message(SHIFU, 15, video=True)
    big["message"]["video"]["file_size"] = inbox.BOT_FILE_LIMIT + 1
    assert bots.handle(bot, ski, big, state_path, **QUIET) == "too-big"
    assert "20.0 МБ" in bot.said[-1][1] and "хост" not in bot.said[-1][1] and "репо" not in bot.said[-1][1]
    assert not list((media / "incoming").glob(f"telegram-{SHIFU}-15*"))
    assert bots.handle(bot, ski, message(SHIFU, 16, text="Сделай ролик короче и повеселее"), state_path, **QUIET) == "request"
    line = json.loads((media / "requests.jsonl").read_text(encoding="utf-8").splitlines()[-1])
    assert (line["message_id"], line["text"]) == (16, "Сделай ролик короче и повеселее") and "Визуал" in bot.said[-1][1]
    assert bots.handle(bot, ski, message(SHIFU, 17, sticker={"file_id": "s"}), state_path, **QUIET) == "unsupported"
    assert bots.handle(bot, ski, message(SHIFU, 18, text="/start"), state_path, **QUIET) == "help"
    assert bot.said[-1][1].startswith("Это бот студии канала @SkiSchool") and "«Подпись:»" in bot.said[-1][1]
    group = message(-100500, 19, text="всем привет")
    group["message"]["chat"]["type"] = "supergroup"
    assert bots.handle(bot, ski, group, state_path, **QUIET) == "skip"


def test_a_stranger_is_answered_and_the_owner_adds_her_with_one_button(ski, state_path):
    bot = ChannelBot()
    waiting = issue.run_issue(bot, CFG, ski, state_path, [SHIFU], now=NOW_DT, run=Engine(), via="channel", **QUIET)
    hello = message(COACH, 1, text="/start", user=COACH_USER)
    assert bots.handle(bot, ski, hello, state_path, now=NOW, **QUIET) == "stranger"
    assert bot.said[0][0] == COACH and "спросил хозяина" in bot.said[0][1]
    chat, question, keys = bot.said[1]
    assert chat == SHIFU and "Анна (@ski_coach)" in question
    assert [button["callback_data"] for button in keys["inline_keyboard"][0]] == [
        f"studio:owner:{COACH}:add", f"studio:owner:{COACH}:deny",
    ]  # fmt: skip
    # пишет снова в те же сутки — хозяина второй раз не дёргаем, ей отвечаем
    assert bots.handle(bot, ski, message(COACH, 2, text="ау", user=COACH_USER), state_path, now=NOW + 3600, **QUIET) == "stranger"
    assert [chat for chat, _, _ in bot.said] == [COACH, SHIFU, COACH]
    # её файл не принимается, её нажатие на кнопку хозяина не работает
    assert bots.handle(bot, ski, message(COACH, 3, video=True, user=COACH_USER), state_path, now=NOW + 7200, **QUIET) == "stranger"
    assert not list((ski["media"] / "incoming").glob(f"telegram-{COACH}-*"))
    assert press(bot, ski, state_path, f"studio:owner:{COACH}:add", sender=COACH) == "skip" and bot.answers[-1] == "Эта кнопка не для вас."
    assert press(bot, ski, state_path, f"studio:owner:{COACH}:add", chat=-100123) == "skip", "нажатие вне лички"
    # Шифу нажимает «Сделать хозяином»
    assert press(bot, ski, state_path, f"studio:owner:{COACH}:add", message_id=902) == "owner-added"
    assert bots.owner_ids(ski) == [SHIFU, COACH]
    assert bot.edits[-1] == (SHIFU, 902, "Готово: Анна (@ski_coach) — хозяин канала @SkiSchool.")
    welcome = [text for chat, text, _ in bot.said if chat == COACH][-1]
    assert welcome.startswith("Готово: теперь вы хозяин канала в студии.")
    # черновик, который ждёт решения, приходит новой хозяйке с теми же кнопками и тем же видео
    chat, file_id, caption, keys = bot.copies[-1]
    assert (chat, file_id) == (COACH, "video-file-1") and caption.startswith("<b>Черновик для @SkiSchool</b>")
    assert keys == issue.keyboard(waiting, ski)
    assert st.load_state(state_path)["issues"][waiting]["messages"] == {str(SHIFU): 501, str(COACH): 502}
    # теперь её файлы — материал канала; повторное «добавить» ничего не ломает
    assert bots.handle(bot, ski, message(COACH, 4, video=True, user=COACH_USER), state_path, **QUIET) == "file"
    assert press(bot, ski, state_path, f"studio:owner:{COACH}:add") == "owner-known" and bots.owner_ids(ski) == [SHIFU, COACH]


def test_the_owner_can_say_no(ski, state_path):
    bot = ChannelBot()
    bots.handle(bot, ski, message(COACH, 1, text="привет", user=COACH_USER), state_path, now=NOW, **QUIET)
    assert press(bot, ski, state_path, f"studio:owner:{COACH}:deny") == "owner-denied"
    assert bots.owner_ids(ski) == [SHIFU] and not bots.owners_path(ski).exists()
    assert bot.said[-1][0] == COACH and "пока не добавил" in bot.said[-1][1]


def test_when_no_owner_opened_the_channel_bot_shifu_hears_through_the_studio_bot(ski, state_path):
    bot, told = ChannelBot(blocked={SHIFU}), []
    bots.USERNAMES["ski"] = "ski_studio_bot"
    hello = message(COACH, 1, text="/start", user=COACH_USER)
    assert bots.handle(bot, ski, hello, state_path, now=NOW, notify=told.append, **QUIET) == "stranger"
    assert len(told) == 1 and "(@ski_studio_bot)" in told[0] and "Анна (@ski_coach)" in told[0] and "«Старт»" in told[0]
    # Шифу открыл бота канала — вопрос с кнопками приходит сразу, второй раз — нет
    bot.blocked.clear()
    assert bots.handle(bot, ski, message(SHIFU, 5, text="/start"), state_path, notify=told.append, **QUIET) == "help"
    chat, question, keys = bot.said[-1]
    assert chat == SHIFU and "Анна" in question and keys["inline_keyboard"][0][0]["callback_data"] == f"studio:owner:{COACH}:add"
    asked = len(bot.said)
    bots.handle(bot, ski, message(SHIFU, 6, text="/start"), state_path, notify=told.append, **QUIET)
    assert len(bot.said) == asked + 1 and len(told) == 1, "после доставки вопрос не повторяется"


def test_a_draft_goes_to_every_owner_and_one_press_shows_the_result_in_every_copy(ski, state_path, monkeypatch):
    two_owners(ski)
    bot = ChannelBot()
    log = []
    issue_id = issue.run_issue(bot, CFG, ski, state_path, bots.owner_ids(ski), now=NOW_DT, run=Engine(), via="channel",
                               out=log.append)  # fmt: skip
    assert [item[0] for item in bot.media] == [SHIFU], "видео загружается один раз"
    assert [(chat, file_id) for chat, file_id, _, _ in bot.copies] == [(COACH, "video-file-1")]
    assert bot.copies[0][3] == bot.media[0][3] == issue.keyboard(issue_id, ski)
    record = st.load_state(state_path)["issues"][issue_id]
    assert record["messages"] == {str(SHIFU): 501, str(COACH): 502} and record["via"] == "channel"
    assert (record["message_id"], record["chat"], record["file_id"]) == (501, SHIFU, "video-file-1")
    assert any("у хозяев канала — 2 из 2" in line for line in log), log
    published, statuses = [], []
    monkeypatch.setattr(issue, "load_config", lambda: CFG)
    monkeypatch.setattr(issue, "ledger_add", lambda cfg, channel, board, status, **kwargs: statuses.append(status))

    def transport(token):
        def call(method, params, files):
            published.append((token, method, params["chat_id"]))
            return {"ok": True, "message_id": 41}

        return call

    monkeypatch.setattr(issue.lib, "DirectTransport", transport)
    # Анна нажимает «Опубликовать» в своей копии
    assert press(bot, ski, state_path, f"studio:issue:{issue_id}:publish", sender=COACH, message_id=502, user=COACH_USER) == "issue"
    assert published == [("bot-token", "sendVideo", "@SkiSchool")], "публикует бот канала"
    head = f"<b>Опубликовано в @SkiSchool</b> · {issue_id} · Анна (@ski_coach)"
    assert {(chat, number): caption.split("\n")[0] for chat, number, caption, _ in bot.captions} == {
        (SHIFU, 501): head, (COACH, 502): head,
    }  # fmt: skip
    assert statuses == ["published"] and st.load_state(state_path)["issues"][issue_id]["status"] == "published"
    # у Шифу кнопки уже без силы: второй публикации нет
    assert press(bot, ski, state_path, f"studio:issue:{issue_id}:publish", message_id=501) == "issue"
    assert len(published) == 1 and "уже опубликован" in bot.said[-1][1]


def test_buttons_of_another_channel_and_drafts_nobody_can_receive(ski, state_path, tmp_path):
    bot = ChannelBot()
    st.save_state(state_path, {"issues": {"other-2026W51-1": {"channel": "other", "status": "proposed", "dir": str(tmp_path)}}})
    assert press(bot, ski, state_path, "studio:issue:other-2026W51-1:publish") == "skip"
    assert bot.answers[-1] == "Непонятная кнопка."
    with pytest.raises(issue.IssueError, match="Старт"):
        issue.run_issue(ChannelBot(blocked={SHIFU}), CFG, ski, state_path, [SHIFU], now=NOW_DT, run=Engine(), via="channel", **QUIET)
    assert set(st.load_state(state_path)["issues"]) == {"other-2026W51-1"}, "недоставленный черновик не числится"


def test_replacing_a_studio_bot_draft_retires_it_with_the_studio_bot(ski, state_path):
    old_dir = ski["media"] / "drafts" / "ski-2026W51-1"
    old_dir.mkdir(parents=True)
    (old_dir / "post.html").write_text(POST, encoding="utf-8")
    legacy = {"channel": "ski", "key": "2026-W51", "dir": str(old_dir), "status": "proposed", "message_id": 321}
    st.save_state(state_path, {"issues": {"ski-2026W51-1": dict(legacy)}})
    studio, own = ChannelBot(token="studio-token"), ChannelBot()
    new = issue.run_issue(own, CFG, ski, state_path, [SHIFU], now=NOW_DT, run=Engine(), via="channel", replace=True,
                          editors={"studio": studio, "channel": own}, legacy_chat=SHIFU, **QUIET)  # fmt: skip
    assert new == "ski-2026W51-2" and own.captions == []
    chat, number, caption, keys = studio.captions[0]
    assert (chat, number, keys) == (SHIFU, 321, None) and caption.startswith(f"<b>Заменён</b> черновиком {new}")
    # без бота студии старый черновик остаётся с кнопками, но опубликовать его нельзя — и это в журнале
    st.save_state(state_path, {"issues": {"ski-2026W51-1": dict(legacy)}})
    log = []
    issue.run_issue(ChannelBot(), CFG, ski, state_path, [SHIFU], key="2026-W51", run=Engine(), via="channel", replace=True,
                    out=log.append)  # fmt: skip
    assert any("прислан другим ботом (studio)" in line for line in log)
    assert st.load_state(state_path)["issues"]["ski-2026W51-1"]["status"] == "superseded"


def test_a_reply_in_the_studio_bot_is_not_matched_to_a_channel_bot_draft():
    state = {"issues": {
        "own": {"channel": "ski", "message_id": 5, "via": "channel", "messages": {"1": 5}},
        "studio": {"channel": "ski", "message_id": 6},
    }}  # fmt: skip
    assert channels.issue_channel(state, {"reply_to_message": {"message_id": 5}}) == "", "номер из чужого чата"
    assert channels.issue_channel(state, {"reply_to_message": {"message_id": 6}}) == "ski"


def test_poll_moves_the_offset_first_and_a_broken_update_does_not_stop_the_bot(ski, state_path, monkeypatch):
    bot = ChannelBot(updates=[message(SHIFU, 5, text="раз"), message(SHIFU, 6, text="два")])
    seen = []

    def handle(bot, channel, update, studio_state, out):
        seen.append(update["update_id"])
        if update["update_id"] == 5:
            raise RuntimeError("сломалось")
        return "request"

    monkeypatch.setattr(bots, "handle", handle)
    log = []
    assert bots.poll_once(bot, ski, state_path, out=log.append) == 1
    assert seen == [5, 6] and st.load_state(bots.bot_state_path(ski))["offset"] == 7
    assert log[0].startswith("[studio-bot] ski: апдейт 5 не обработан: RuntimeError")


def test_watch_retries_a_failed_getme_slowly_and_stops_on_request(ski, state_path):
    stop, pauses, log = threading.Event(), [], []
    stop.wait = pauses.append  # без настоящего ожидания

    class Flaky(ChannelBot):
        calls = 0

        def get_me(self):
            Flaky.calls += 1
            return {"ok": False, "description": "Unauthorized"} if Flaky.calls == 1 else super().get_me()

        def get_updates(self, offset, timeout=30):
            stop.set()
            return []

    bots.watch_channel(ski, state_path, out=log.append, stop=stop, make_bot=lambda token: Flaky(token=token))
    assert pauses == [bots.RETRY_START, bots.IDLE_PAUSE]
    assert "getMe не прошёл (Unauthorized)" in log[0] and log[1] == "[studio-bot] ski: слушаю @ski_studio_bot, хозяев 1"


def test_check_names_bots_owners_and_requests_but_never_the_token(ski, monkeypatch):
    log = []
    assert bots.check(out=log.append, make_bot=lambda token: ChannelBot(token=token)) == 0
    assert log == ["ski: бот @ski_studio_bot отвечает; хозяева: Шифу; просьб в requests.jsonl: 0"]

    class Dead(ChannelBot):
        def get_me(self):
            return {"ok": False, "description": "Unauthorized"}

    assert bots.check(out=log.append, make_bot=lambda token: Dead(token=token)) == 1 and "НЕ отвечает" in log[-1]
    monkeypatch.delenv("SKI_BOT_TOKEN")
    assert bots.check(out=log.append) == 0 and "своего бота нет" in log[-1]
    assert "test-only" not in "\n".join(log)


def test_issue_command_uses_the_channel_bot_when_its_token_is_set(ski, monkeypatch):
    class StudioBot:
        def __init__(self, token=None, timeout=60, session=None):
            self.token = token or "studio-token"

    calls = []
    monkeypatch.setattr(cs, "StudioBot", StudioBot)
    monkeypatch.setattr(issue, "run_issue", lambda bot, cfg, channel, state, chats, **kwargs: calls.append((bot, chats, kwargs)))
    assert issue.main(["run", "ski"]) == 0
    bot, chats, kwargs = calls[-1]
    assert bot.token == "123:test-only" and chats == [SHIFU] and kwargs["via"] == "channel"
    assert kwargs["editors"]["studio"].token == "studio-token" and kwargs["legacy_chat"] == SHIFU
    monkeypatch.delenv("SKI_BOT_TOKEN")
    assert issue.main(["run", "ski"]) == 0
    bot, chats, kwargs = calls[-1]
    assert bot.token == "studio-token" and chats == [SHIFU] and kwargs["via"] == "studio"


def test_service_unit_install_sync_and_registry_know_the_channel_bots():
    unit = (REPO / "docker" / "studio" / "studio-channel-bots.service").read_text(encoding="utf-8")
    assert "ExecStart=/usr/bin/python3 @REPO_ROOT@/scripts/telegram/studio_channel_bot.py watch" in unit
    assert "EnvironmentFile=@REPO_ROOT@/docker/studio/.env.secrets" in unit and "Restart=always" in unit
    install = (REPO / "scripts" / "telegram" / "studio_install.sh").read_text(encoding="utf-8")
    assert "studio-channel-bots.service" in install
    sync = (REPO / "scripts" / "telegram" / "studio_sync.sh").read_text(encoding="utf-8")
    assert "try-restart studio-channel-bots.service" in sync
    known = channels.load(REPO / "docker" / "studio" / "channels.json")
    assert channels.find(known, "grishkoski")["bot_token_env"] == "GRISHKOSKI_BOT_TOKEN"
    example = (REPO / "docker" / "studio" / ".env.example").read_text(encoding="utf-8")
    assert re.search(r"^GRISHKOSKI_BOT_TOKEN=$", example, re.MULTILINE), "в шаблоне — только имя, без значения"

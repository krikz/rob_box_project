"""Выпуск для другого канала: ролик из его медиатеки, черновик с кнопками, публикация в его канал (#6380)."""

import json
import re
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_channel_issue as issue  # noqa: E402
import studio_channels as channels  # noqa: E402
import studio_state as st  # noqa: E402

NOW = datetime(2026, 12, 19, 18, tzinfo=timezone.utc)
CFG = {"dir": "/fs", "ref": "a" * 40, "repo": "", "workers": 3}
POST = "<b>Как проходит занятие</b>\n\nДетские занятия — индивидуально и в мини-группах.\n\nЗапись: example.org"
QUIET = {"out": lambda *_: None}


@pytest.fixture
def ski(tmp_path, monkeypatch):
    """Канал реестра с медиатекой во временной папке и одним видео на входе."""
    media = tmp_path / "ski-media"
    (media / "incoming").mkdir(parents=True)
    (media / "incoming" / "telegram-1.mp4").write_bytes(b"footage")
    path = tmp_path / "channels.json"
    path.write_text(json.dumps({"channels": [{
        "id": "ski", "title": "@SkiSchool", "aliases": ["лыж"], "media": str(media),
        "profile": "profiles/ski/profile.json", "brand": "profiles/ski/brand.json", "folder": "incoming", "count": 5,
        "publish_to": "@SkiSchool",
    }]}, ensure_ascii=False), encoding="utf-8")
    monkeypatch.setenv("STUDIO_CHANNELS", str(path))
    monkeypatch.setattr(lib, "video_meta", lambda video: {"width": 1080, "height": 1920, "duration": 22, "supports_streaming": True})
    return issue.channel_of("ski")


class Engine:
    """Подставной запуск движка: помнит команды, пишет файлы выпуска, отдаёт заданные коды."""

    def __init__(self, reel_code=0, render_code=0, post=POST):
        self.reel_code, self.render_code, self.post = reel_code, render_code, post
        self.calls = []

    def __call__(self, cmd, **kwargs):
        if cmd[0] == "git":
            return subprocess.CompletedProcess(cmd, 0, stdout="a" * 40 + "\n", stderr="")
        args = cmd[3:]
        self.calls.append(args)
        if args[0] == "reel":
            if self.reel_code == 0:
                Path(args[args.index("--out") + 1]).write_text(json.dumps({"id": "ski-reel", "kind": "reel", "channel": "ski"}), encoding="utf-8")
                Path(args[args.index("--caption-out") + 1]).write_text(self.post + "\n", encoding="utf-8")
            return subprocess.CompletedProcess(cmd, self.reel_code, stdout="ролик: 5 клипов", stderr="нет материала")
        if args[0] == "render":
            if self.render_code == 0:
                Path(args[2]).write_bytes(b"mp4")
                Path(args[2]).with_name("reel.cover.jpg").write_bytes(b"jpg")
            return subprocess.CompletedProcess(cmd, self.render_code, stdout="готово", stderr="ffmpeg упал")
        return subprocess.CompletedProcess(cmd, 0, stdout="в журнале", stderr="")

    def ledger(self):
        return [args[args.index("--status") + 1] for args in self.calls if args[:2] == ["ledger", "add"]]


class Bot:
    token = "test-only"

    def __init__(self, send_ok=True):
        self.send_ok = send_ok
        self.media, self.said, self.captions = [], [], []

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.media.append({"chat_id": chat_id, "path": Path(path), "caption": caption, "keyboard": keyboard})
        shown = {"width": 1080, "height": 1920, "duration": 22}
        return {"ok": self.send_ok, "result": {"message_id": 500 + len(self.media), "video": shown}, "description": "Bad Gateway"}

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.said.append(text)
        return {"ok": True, "result": {"message_id": 700 + len(self.said)}}

    def edit_message_caption(self, chat_id, message_id, caption, keyboard=None):
        self.captions.append((message_id, caption, keyboard))
        return {"ok": True}

    def answer_callback(self, callback_id, text=""):
        self.said.append(f"[кнопка] {text}")
        return {"ok": True}


class Channel:
    """Подставной транспорт публикации: что ушло в канал и что ответил Telegram."""

    def __init__(self, *answers):
        self.answers = list(answers) or [{"ok": True, "message_id": 41, "description": ""}]
        self.sent = []

    def __call__(self, method, params, media=None):
        self.sent.append((method, params, media))
        return self.answers.pop(0) if len(self.answers) > 1 else self.answers[0]


def test_registry_gives_issue_fields_and_refuses_an_incomplete_channel(ski, tmp_path, monkeypatch):
    assert ski["profile"] == "profiles/ski/profile.json" and ski["publish_to"] == "@SkiSchool" and ski["count"] == 5
    with pytest.raises(issue.IssueError, match="нет в реестре"):
        issue.channel_of("нет-такого")
    bare = tmp_path / "bare.json"
    bare.write_text(json.dumps({"channels": [{"id": "x", "aliases": ["икс"], "media": str(tmp_path)}]}), encoding="utf-8")
    monkeypatch.setenv("STUDIO_CHANNELS", str(bare))
    with pytest.raises(issue.IssueError, match="profile, brand"):
        issue.channel_of("x")
    real = next(item for item in json.loads((REPO / "docker" / "studio" / "channels.json").read_text(encoding="utf-8"))["channels"])
    assert {"id", "aliases", "media", "profile", "brand", "folder", "count", "publish_to"} <= set(real)
    assert Path(real["media"]).is_absolute() and real["publish_to"].startswith("@")


def test_issue_name_fits_a_button_and_counts_attempts_within_the_week():
    assert issue.issue_key(NOW) == "2026-W51"
    first = issue.new_issue_id("grishkoski", "2026-W51", set())
    assert first == "grishkoski-2026W51-1" and issue.new_issue_id("grishkoski", "2026-W51", {first}) == "grishkoski-2026W51-2"
    long_name = issue.new_issue_id("a-very-long-channel-name-indeed", "2026-W51", set())
    assert issue.ISSUE_ID.fullmatch(long_name) and cs.CALLBACK_RE.match(f"studio:issue:{long_name}:publish")
    assert len(f"studio:issue:{long_name}:publish".encode()) <= 64, "callback_data Telegram — до 64 байт"


def test_build_calls_the_pinned_engine_with_the_channel_ledger_and_music_only_when_present(ski, tmp_path):
    engine = Engine()
    files = issue.build(CFG, ski, tmp_path / "out", "2026-W51", run=engine, **QUIET)
    reel, render = engine.calls
    media = ski["media"]
    assert reel[:3] == ["reel", "--profile", "profiles/ski/profile.json"]
    for flag, value in (("--folder", media / "incoming"), ("--seed", "2026-W51"), ("--ledger", media / "ledger.json"), ("--count", 5)):
        assert reel[reel.index(flag) + 1] == str(value)
    assert "--pick" not in reel and "--music" not in render
    assert render[:3] == ["render", str(files["board"]), str(files["video"])]
    assert render[render.index("--brand") + 1] == "profiles/ski/brand.json" and render[render.index("--workers") + 1] == "3"
    (media / "music").mkdir()
    (media / "music" / "telegram-9.mp3").write_bytes(b"track")
    engine = Engine()
    issue.build(CFG, ski, tmp_path / "out2", "2026-W51", pick="a.mp4@2,b.mp4", title="Первый спуск", run=engine, **QUIET)
    assert engine.calls[0][-4:] == ["--pick", "a.mp4@2,b.mp4", "--title", "Первый спуск"]
    assert engine.calls[1][-2:] == ["--music", str(media / "music")]


def test_build_skips_an_empty_slot_and_reports_engine_failures(ski, tmp_path):
    empty = Engine(reel_code=3)
    assert issue.build(CFG, ski, tmp_path / "out", "2026-W51", run=empty, **QUIET) is None
    assert len(empty.calls) == 1, "без материала рендер не запускается"
    with pytest.raises(issue.IssueError, match="раскадровку.*код 1"):
        issue.build(CFG, ski, tmp_path / "out", "2026-W51", run=Engine(reel_code=1), **QUIET)
    with pytest.raises(issue.IssueError, match="ролик.*ffmpeg упал"):
        issue.build(CFG, ski, tmp_path / "out", "2026-W51", run=Engine(render_code=1), **QUIET)


def test_draft_goes_to_the_owner_with_channel_buttons_and_a_delivered_ledger_entry(ski, tmp_path):
    state_path = tmp_path / "state.json"
    st.save_state(state_path, {"posts": {"p1": {"status": "proposed", "body_html": "РОББОКС"}}})
    bot, engine = Bot(), Engine()
    issue_id = issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=engine, **QUIET)
    assert issue_id == "ski-2026W51-1"
    sent = bot.media[0]
    assert sent["chat_id"] == 42 and sent["path"] == ski["media"] / "drafts" / issue_id / "reel.mp4"
    assert sent["caption"].startswith("<b>Черновик для @SkiSchool</b> · выпуск 2026-W51") and sent["caption"].endswith(POST)
    buttons = [row[0] for row in sent["keyboard"]["inline_keyboard"]]
    assert [button["text"] for button in buttons] == ["Опубликовать в @SkiSchool", "Не выпускать"]
    assert [button["callback_data"] for button in buttons] == [f"studio:issue:{issue_id}:publish", f"studio:issue:{issue_id}:reject"]
    state = st.load_state(state_path)
    record = state["issues"][issue_id]
    assert record["status"] == "proposed" and record["channel"] == "ski" and record["message_id"] == 501
    assert state["posts"] == {"p1": {"status": "proposed", "body_html": "РОББОКС"}}, "черновики РОББОКСа не тронуты"
    assert engine.ledger() == ["delivered"]
    log = []
    issue.run_issue(Bot(), CFG, ski, tmp_path / "other-state.json", 42, now=NOW, run=Engine(), out=log.append)
    assert log[-1] == "[studio-issue] Telegram принял ролик: 1080×1920, 22 с", "как Telegram принял ролик — в журнале"
    # пока черновик недели ждёт решения, вторая сборка не идёт: ни движка, ни сообщения
    log, idle = [], Engine()
    assert issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=idle, out=log.append) is None
    assert idle.calls == [] and len(bot.media) == 1 and "ждёт решения" in log[-1] and "--replace" in log[-1]


def test_dry_run_empty_slot_and_bad_issue_send_nothing(ski, tmp_path):
    state_path = tmp_path / "state.json"
    bot, engine = Bot(), Engine()
    assert issue.run_issue(bot, CFG, ski, state_path, 42, dry_run=True, now=NOW, run=engine, **QUIET) is None
    assert (ski["media"] / "drafts" / "dry-run" / "ski-2026W51-1" / "reel.mp4").is_file(), "сухой прогон оставляет файлы для просмотра"
    assert not (ski["media"] / "drafts" / "ski-2026W51-1").exists(), "и не в папке настоящих черновиков"
    assert issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=Engine(reel_code=3), **QUIET) is None
    with pytest.raises(issue.IssueError, match="подпись длиннее"):
        issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=Engine(post="<b>Длинно</b> " + "слово " * 300), **QUIET)
    assert not bot.media and not state_path.exists() and engine.ledger() == []
    with pytest.raises(issue.IssueError, match="не подтвердил"):
        issue.run_issue(Bot(send_ok=False), CFG, ski, state_path, 42, now=NOW, run=engine, **QUIET)
    assert not state_path.exists() or "issues" not in st.load_state(state_path), "неподтверждённый черновик не числится"


def _proposed(ski, tmp_path):
    state_path = tmp_path / "state.json"
    st.save_state(state_path, {"posts": {}})
    bot, engine = Bot(), Engine()
    issue_id = issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=engine, **QUIET)
    return state_path, bot, engine, issue_id


def test_replace_retires_the_waiting_draft_and_a_published_week_is_not_repeated(ski, tmp_path):
    state_path, bot, engine, first = _proposed(ski, tmp_path)
    log = []
    second = issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=engine, out=log.append, replace=True)
    assert second == "ski-2026W51-2" and bot.media[-1]["keyboard"]["inline_keyboard"][0][0]["callback_data"].startswith(
        f"studio:issue:{second}:"
    )
    issues = st.load_state(state_path)["issues"]
    assert issues[first]["status"] == "superseded" and issues[first]["superseded_by"] == second
    assert issues[second]["status"] == "proposed" and issues[second]["message_id"] == 502
    message_id, caption, keyboard = bot.captions[-1]
    assert message_id == 501 and caption.startswith(f"<b>Заменён</b> черновиком {second}") and keyboard is None
    assert any(f"черновик {first} заменён черновиком {second}" in line for line in log)
    channel = Channel()
    common = {"transport": channel, "cfg": CFG, "run": engine, **QUIET}
    # старый черновик не публикуется ни кнопкой, ни повторным нажатием
    assert not issue.button_job(bot, state_path, first, "publish", 42, 501, **common)
    assert f"заменён черновиком {second}" in bot.said[-1] and channel.sent == []
    assert issue.button_job(bot, state_path, second, "publish", 42, 502, **common) and len(channel.sent) == 1
    # опубликованная неделя второй раз не собирается даже с --replace; другой ключ — можно
    log, idle = [], Engine()
    assert issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=idle, out=log.append, replace=True) is None
    assert idle.calls == [] and "уже опубликован" in log[-1] and "--key" in log[-1]
    extra = issue.run_issue(bot, CFG, ski, state_path, 42, key="2026-W51b", run=Engine(), **QUIET)
    assert extra == "ski-2026W51b-1"
    # сухой прогон занятую неделю не трогает, но файлы собирает — посмотреть, что вышло бы
    assert issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, dry_run=True, run=Engine(), **QUIET) is None
    assert (ski["media"] / "drafts" / "dry-run" / "ski-2026W51-3" / "reel.mp4").is_file()


def test_files_of_a_waiting_draft_are_never_rebuilt(ski, tmp_path):
    """Кнопка публикует файлы черновика как есть: ни сухой прогон, ни запуск с другим состоянием их не трогают."""
    state_path, bot, engine, first = _proposed(ski, tmp_path)
    video = ski["media"] / "drafts" / first / "reel.mp4"
    video.write_bytes(b"what the owner saw")
    scratch = tmp_path / "scratch-state.json"  # состояние без этого выпуска: прежде имя совпало бы
    assert issue.run_issue(bot, CFG, ski, scratch, 42, now=NOW, dry_run=True, run=Engine(), **QUIET) is None
    assert issue.run_issue(Bot(), CFG, ski, scratch, 42, now=NOW, run=Engine(), **QUIET) == "ski-2026W51-2"
    assert video.read_bytes() == b"what the owner saw"
    assert (ski["media"] / "drafts" / "dry-run" / "ski-2026W51-2" / "reel.mp4").is_file(), "имя — то, что взял бы запуск"


def test_second_draft_of_a_published_week_cannot_go_out(ski, tmp_path):
    """Два черновика одной недели (например, собранные до этого правила): вторым нажатием неделя не дублируется."""
    state_path, bot, engine, first = _proposed(ski, tmp_path)
    with st.state_transaction(state_path) as state:
        twin = dict(state["issues"][first], message_id=777)
        state["issues"]["ski-2026W51-9"] = twin
    channel = Channel()
    common = {"transport": channel, "cfg": CFG, "run": engine, **QUIET}
    assert issue.button_job(bot, state_path, "ski-2026W51-9", "publish", 42, 777, **common)
    assert not issue.button_job(bot, state_path, first, "publish", 42, 501, **common)
    assert len(channel.sent) == 1 and "уже опубликован (ski-2026W51-9)" in bot.said[-1]
    assert st.load_state(state_path)["issues"][first]["status"] == "proposed", "черновик можно снять кнопкой"
    assert issue.button_job(bot, state_path, first, "reject", 42, 501, **common)


def test_one_issue_of_a_channel_is_built_at_a_time_and_a_stalled_publication_blocks_replace(ski, tmp_path):
    import fcntl

    state_path, bot, engine, first = _proposed(ski, tmp_path)
    with open(ski["media"] / ".issue.lock", "a+") as held:
        fcntl.flock(held.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(issue.IssueError, match="уже собирается"):
            issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=Engine(), replace=True, **QUIET)
    with st.state_transaction(state_path) as state:
        state["issues"][first].update(status="publishing", publishing_at="2026-12-19T10:00:00Z")
    with pytest.raises(issue.IssueError, match="проверь канал"):
        issue.run_issue(bot, CFG, ski, state_path, 42, now=NOW, run=Engine(), replace=True, **QUIET)
    assert len(bot.media) == 1 and st.load_state(state_path)["issues"][first]["status"] == "publishing"


def test_publish_button_sends_the_reel_to_the_channel_once_and_marks_it_published(ski, tmp_path):
    state_path, bot, engine, issue_id = _proposed(ski, tmp_path)
    channel = Channel()
    common = {"transport": channel, "cfg": CFG, "run": engine, **QUIET}
    assert issue.button_job(bot, state_path, issue_id, "publish", 42, 501, **common)
    method, params, files = channel.sent[0]
    out_dir = ski["media"] / "drafts" / issue_id
    assert method == "sendVideo" and params["chat_id"] == "@SkiSchool" and params["caption"] == POST
    assert (params["width"], params["height"], params["duration"], params["cover"]) == (1080, 1920, 22, "attach://cover")
    assert files == {"video": out_dir / "reel.mp4", "cover": out_dir / "reel.cover.jpg"}
    record = st.load_state(state_path)["issues"][issue_id]
    assert record["status"] == "published" and record["published_message_id"] == 41
    assert engine.ledger() == ["delivered", "published"]
    message_id, caption, keyboard = bot.captions[-1]
    assert message_id == 501 and caption.startswith("<b>Опубликовано в @SkiSchool</b>") and keyboard is None
    # повторное нажатие в канал ничего не шлёт
    assert not issue.button_job(bot, state_path, issue_id, "publish", 42, 501, **common)
    assert len(channel.sent) == 1 and "уже опубликован" in bot.said[-1]
    assert not issue.button_job(bot, state_path, issue_id, "reject", 42, 501, **common)
    assert st.load_state(state_path)["issues"][issue_id]["status"] == "published"


def test_refused_publication_keeps_the_draft_and_explains_the_missing_rights(ski, tmp_path):
    state_path, bot, engine, issue_id = _proposed(ski, tmp_path)
    refusal = {"ok": False, "message_id": None, "description": "Forbidden: bot is not a member of the channel chat"}
    squashed = {"ok": True, "message_id": 77, "description": "", "video": {"width": 320, "height": 320, "duration": 0}}
    channel = Channel(refusal, squashed)
    log = []
    common = {"transport": channel, "cfg": CFG, "run": engine, "out": log.append}
    assert not issue.button_job(bot, state_path, issue_id, "publish", 42, 501, **common)
    assert st.load_state(state_path)["issues"][issue_id]["status"] == "proposed", "черновик остаётся, кнопка рабочая"
    assert "не администратор" in bot.said[-1] and "@SkiSchool" in bot.said[-1] and "нажми кнопку ещё раз" in bot.said[-1]
    assert engine.ledger() == ["delivered"] and not bot.captions
    assert issue.button_job(bot, state_path, issue_id, "publish", 42, 501, **common)
    assert st.load_state(state_path)["issues"][issue_id]["published_message_id"] == 77
    assert log[-1].startswith("[studio-issue] ВНИМАНИЕ: Telegram показывает ролик как 320×320, 0 с"), log


def test_interrupted_publication_asks_the_owner_to_check_the_channel_before_a_second_try(ski, tmp_path):
    state_path, bot, engine, issue_id = _proposed(ski, tmp_path)
    channel = Channel()
    common = {"transport": channel, "cfg": CFG, "run": engine, **QUIET}
    with st.state_transaction(state_path) as state:
        state["issues"][issue_id].update(status="publishing", publishing_at="2026-12-19T10:00:00Z")
    assert not issue.button_job(bot, state_path, issue_id, "publish", 42, 501, **common)
    assert "оборвалась" in bot.said[-1] and "Проверь канал" in bot.said[-1] and channel.sent == []
    assert st.load_state(state_path)["issues"][issue_id]["status"] == "proposed"
    # идущая прямо сейчас публикация вторым нажатием не дублируется
    with st.state_transaction(state_path) as state:
        state["issues"][issue_id].update(status="publishing", publishing_at=st.now_iso())
    assert not issue.button_job(bot, state_path, issue_id, "publish", 42, 501, **common)
    assert "публикуется прямо сейчас" in bot.said[-1] and channel.sent == []


def test_reject_button_and_unknown_issue_never_reach_the_channel(ski, tmp_path):
    state_path, bot, engine, issue_id = _proposed(ski, tmp_path)
    channel = Channel()
    common = {"transport": channel, "cfg": CFG, "run": engine, **QUIET}
    assert issue.button_job(bot, state_path, issue_id, "reject", 42, 501, **common)
    assert st.load_state(state_path)["issues"][issue_id]["status"] == "rejected" and engine.ledger() == ["delivered", "rejected"]
    assert bot.captions[-1][1].startswith("<b>Не выпускаем</b>")
    assert not issue.button_job(bot, state_path, issue_id, "publish", 42, 501, **common) and "уже снят" in bot.said[-1]
    assert not issue.button_job(bot, state_path, "ski-2026W01-9", "publish", 42, 501, **common)
    assert not issue.button_job(bot, state_path, issue_id, "delete", 42, 501, **common)
    assert channel.sent == []


def test_channel_without_a_target_says_so_instead_of_publishing(ski, tmp_path):
    state_path, bot, engine, issue_id = _proposed(ski, tmp_path)
    registry = [dict(ski, publish_to="")]
    channel = Channel()
    assert not issue.button_job(bot, state_path, issue_id, "publish", 42, 501, transport=channel, cfg=CFG, registry=registry, run=engine, **QUIET)
    assert "не задан publish_to" in bot.said[-1] and channel.sent == []
    assert st.load_state(state_path)["issues"][issue_id]["status"] == "proposed"


def test_watcher_routes_issue_buttons_only_from_the_owner_and_keeps_robbox_drafts_out_of_it(ski, tmp_path, monkeypatch):
    state_path = tmp_path / "state.json"
    st.save_state(state_path, {"posts": {"ski-2026W51-1": {"status": "proposed", "body_html": "черновик РОББОКСа с тем же именем"}}})
    jobs = []
    monkeypatch.setattr(issue, "button_job", lambda *args: jobs.append(args[2:6]))
    bot = Bot()
    runner = cs.JobRunner(threaded=False, out=lambda *_: None)

    def press(data, sender=cs.SHIFU_CHAT_ID, chat=cs.SHIFU_CHAT_ID, update_id=7):
        callback = {"id": "c1", "data": data, "from": {"id": sender}, "message": {"message_id": 501, "chat": {"id": chat}}}
        return cs._on_callback(bot, state_path, None, update_id, callback, runner, lambda *_: None)

    assert press("studio:issue:ski-2026W51-1:publish") == 1
    assert jobs == [("ski-2026W51-1", "publish", cs.SHIFU_CHAT_ID, 501)] and "[кнопка] Публикую…" in bot.said
    assert st.load_state(state_path)["offset"] == 8
    assert press("studio:issue:ski-2026W51-1:reject", update_id=8) == 1 and jobs[-1][1] == "reject"
    # чужое нажатие и нажатие вне лички работу не запускают
    press("studio:issue:ski-2026W51-1:publish", sender=cs.SHIFU_CHAT_ID + 1, update_id=9)
    press("studio:issue:ski-2026W51-1:publish", chat=-100123, update_id=10)
    assert len(jobs) == 2
    # неизвестное действие выпуска не превращается в действие над черновиком РОББОКСа с тем же именем
    state = st.load_state(state_path)
    answer = cs.handle_callback(state, {"data": "studio:issue:ski-2026W51-1:shorter", "from": {"id": cs.SHIFU_CHAT_ID}})
    assert answer == "Непонятное действие." and state["posts"]["ski-2026W51-1"]["status"] == "proposed"


def test_wrapper_passes_the_channel_and_engine_pin_carries_the_reel_mode():
    wrapper = (REPO / "scripts" / "telegram" / "studio_reel.sh").read_text(encoding="utf-8")
    assert "set -euo pipefail" in wrapper and "set -x" not in wrapper
    assert 'exec "$STUDIO_PYTHON" scripts/telegram/studio_channel_issue.py run "$@"' in wrapper
    config = json.loads((REPO / "docker" / "studio" / "feed-studio.json").read_text(encoding="utf-8"))
    assert re.fullmatch(r"[0-9a-f]{40}", config["ref"])
    assert channels.load(REPO / "docker" / "studio" / "channels.json"), "реестр читается кодом приёма"

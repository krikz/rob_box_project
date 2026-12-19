"""Медиатека сюжетов студии: новые клипы -> лист кадров Шифу с кнопками -> решение в медиатеке движка (#6310)."""

import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as studio  # noqa: E402
import studio_library as lib  # noqa: E402

CFG = {"dir": "/fs", "ref": "a" * 40, "profile": "profiles/robbox/profile.json", "media": "/media/robbox"}
CLIPS = [
    {
        "id": "robbox-hil-20261221-1",
        "file": "incoming/robbox_hil_20261221.mp4",
        "start": 3.75,
        "len": 6.0,
        "date": "2026-12-21",
        "title": "Голосом из шлема: «Робот, поезжай за человеком»",
        "topics": ["nav"],
        "privacy": "check",
    },
    {
        "id": "robbox-hil-20261221-2",
        "file": "incoming/robbox_hil_20261221.mp4",
        "start": 11.2,
        "len": 4.6,
        "date": "2026-12-21",
        "title": "",
        "topics": [],
        "privacy": "check",
    },
]


class FakeRun:
    """Заглушка subprocess.run: движок уже на закреплённой версии, команды движка запоминаются."""

    def __init__(self, stdout="", returncode=0, head=CFG["ref"]):
        self.calls = []
        self.stdout = stdout
        self.returncode = returncode
        self.head = head

    def __call__(self, args, **kwargs):
        self.calls.append(args)
        if args[:2] == ["git", "-C"] and "rev-parse" in args:
            return subprocess.CompletedProcess(args, 0, stdout=self.head + "\n", stderr="")
        if args[:2] == ["git", "-C"]:
            return subprocess.CompletedProcess(args, 0, stdout="", stderr="")
        return subprocess.CompletedProcess(
            args, self.returncode, stdout=self.stdout, stderr="сломалось" if self.returncode else ""
        )


class FakeBot:
    def __init__(self):
        self.sent = []

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.sent.append({"chat_id": chat_id, "path": path, "caption": caption, "keyboard": keyboard})
        return {"ok": True, "result": {"message_id": 7}}


def test_scan_sends_sheet_with_short_buttons_and_registers_clips(tmp_path):
    run = FakeRun(stdout=json.dumps({"clips": CLIPS, "sheet": str(tmp_path / "sheet.jpg")}, ensure_ascii=False))
    bot = FakeBot()
    state_path = tmp_path / "state.json"
    assert lib.scan(bot, CFG, state_path, 42, run=run, out=lambda *a: None) == 2
    engine_call = run.calls[-1]
    assert engine_call[1:4] == ["-m", "feedstudio.cli", "library-scan"] and "--json" in engine_call
    sent = bot.sent[0]
    assert sent["chat_id"] == 42 and sent["path"] == tmp_path / "sheet.jpg"
    assert "Голосом из шлема" in sent["caption"] and "без подписи" in sent["caption"] and len(sent["caption"]) <= 1024
    buttons = [button for row in sent["keyboard"]["inline_keyboard"] for button in row]
    assert [button["callback_data"] for button in buttons] == [
        "studio:clip:1:ok",
        "studio:clip:1:no",
        "studio:clip:2:ok",
        "studio:clip:2:no",
    ]
    assert all(studio.CALLBACK_RE.match(button["callback_data"]) for button in buttons)
    assert all(len(button["callback_data"].encode("utf-8")) <= 64 for button in buttons)
    state = json.loads(state_path.read_text(encoding="utf-8"))
    assert state["clips"]["2"]["id"] == "robbox-hil-20261221-2" and state["clips"]["2"]["privacy"] == "check"


def test_scan_is_silent_without_new_videos_and_honest_on_engine_failure(tmp_path):
    bot = FakeBot()
    assert (
        lib.scan(
            bot,
            CFG,
            tmp_path / "state.json",
            42,
            run=FakeRun(stdout=json.dumps({"clips": [], "sheet": ""})),
            out=lambda *a: None,
        )
        == 0
    )
    assert bot.sent == [], "нового нет — Шифу ничего не приходит"
    lines = []
    assert lib.scan(bot, CFG, tmp_path / "state.json", 42, run=FakeRun(returncode=2), out=lines.append) == -1
    assert "код 2" in lines[0] and bot.sent == []


def test_engine_is_checked_out_at_the_pinned_ref_before_a_command():
    run = FakeRun(stdout="{}", head="b" * 40)
    lib.engine(CFG, ["library-set"], run=run)
    assert ["git", "-C", "/fs", "checkout", "-q", "--detach", CFG["ref"]] in run.calls
    assert run.calls[-1][-1] == "library-set"


def test_button_sets_privacy_in_the_engine_library_and_in_state():
    state = {"clips": {"1": {"id": CLIPS[0]["id"], "privacy": "check"}}}
    run = FakeRun()
    answer = lib.apply_clip_action(state, "1", "ok", cfg=CFG, run=run)
    assert answer == "Клип 1: показываем в сюжетах."
    assert run.calls[-1][3:] == ["library-set", "--media", CFG["media"], "--id", CLIPS[0]["id"], "--privacy", "ok"]
    assert state["clips"]["1"]["privacy"] == "ok"
    assert lib.apply_clip_action(state, "9", "ok", cfg=CFG, run=run).startswith("Этого клипа уже нет")
    assert lib.apply_clip_action(state, "1", "maybe", cfg=CFG, run=run) == "Непонятное действие."
    failed = lib.apply_clip_action(state, "1", "no", cfg=CFG, run=FakeRun(returncode=1))
    assert failed.startswith("Не записал решение") and state["clips"]["1"]["privacy"] == "ok"


def test_studio_callback_routes_clip_buttons_only_from_shifu(monkeypatch):
    seen = []
    monkeypatch.setattr(lib, "apply_clip_action", lambda state, key, action: seen.append((key, action)) or "готово")
    callback = {"data": "studio:clip:3:no", "from": {"id": studio.SHIFU_CHAT_ID}}
    assert studio.handle_callback({}, callback) == "готово" and seen == [("3", "no")]
    assert studio.handle_callback({}, {"data": "studio:clip:3:ok", "from": {"id": 1}}) == "Эта кнопка не для тебя."
    assert seen == [("3", "no")]


def test_library_cron_is_scheduled_and_installed():
    cron = json.loads((REPO / "docker" / "studio" / "cron.json").read_text(encoding="utf-8"))
    job = next(job for job in cron["jobs"] if job["script"] == "studio_library.sh")
    assert job["schedule"] == "15 * * * *" and job["timezone"] == "UTC"
    assert "studio_library.sh" in (REPO / "scripts" / "telegram" / "studio_install.sh").read_text(encoding="utf-8")
    wrapper = (REPO / "scripts" / "telegram" / "studio_library.sh").read_text(encoding="utf-8")
    assert "set -x" not in wrapper and "studio_library.py scan" in wrapper


def test_caption_of_ten_long_chapters_fits_and_keeps_every_number():
    clips = [
        dict(CLIPS[0], title="Мостик в шлеме: задание роботу — съездить в санузел, проверить, курит ли там кто-то")
    ] * 10
    caption = lib.offer_caption(clips)
    assert len(caption) <= 1024
    assert all(f"{number}) " in caption for number in range(1, 11)), "номер каждой строки виден — им отвечают кнопкой"

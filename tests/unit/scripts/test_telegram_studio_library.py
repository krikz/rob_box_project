"""Медиатека сюжетов студии: новые клипы -> лист кадров Шифу с кнопками -> решение в медиатеке движка (#6310)."""

import fcntl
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


def media_config(tmp_path, clips):
    media = tmp_path / "media"
    media.mkdir()
    (media / "library.json").write_text(json.dumps({"items": clips}, ensure_ascii=False), encoding="utf-8")
    for clip in clips:
        source = media / clip["file"]
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_bytes(b"fake mp4")
    return {**CFG, "media": str(media)}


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
        if not self.returncode and args[3] == "library-check":
            Path(args[args.index("--out") + 1]).write_bytes(b"jpeg")
        return subprocess.CompletedProcess(
            args, self.returncode, stdout=self.stdout, stderr="сломалось" if self.returncode else ""
        )


class FakeBot:
    def __init__(self, responses=()):
        self.sent = []
        self.responses = list(responses)

    def send_message(self, chat_id, text, parse_mode=None):
        self.sent.append({"chat_id": chat_id, "text": text})

    def answer_callback(self, callback_id, text):
        self.sent.append({"callback_id": callback_id, "text": text})
        return {"ok": True}

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        assert path.is_file()
        self.sent.append({"chat_id": chat_id, "path": path, "caption": caption, "keyboard": keyboard})
        if self.responses:
            return self.responses.pop(0)
        return {"ok": True, "result": {"message_id": 7 + len(self.sent)}}


def test_scan_sends_sheet_with_short_buttons_and_registers_clips(tmp_path):
    config = media_config(tmp_path, CLIPS)
    run = FakeRun(stdout=json.dumps({"clips": [], "sheet": ""}))
    bot = FakeBot()
    state_path = tmp_path / "state.json"
    assert lib.scan(bot, config, state_path, 42, run=run, out=lambda *a: None) == 2
    commands = [call[3:] for call in run.calls if call[1:3] == ["-m", "feedstudio.cli"]]
    assert [call[0] for call in commands] == ["library-scan", "library-check"]
    assert "--json" in commands[0] and "--full" in commands[1]
    assert commands[1][commands[1].index("--ids") + 1].split(",") == [clip["id"] for clip in CLIPS]
    sent = bot.sent[0]
    assert sent["chat_id"] == 42 and sent["path"].name == "sheet.jpg"
    assert not sent["path"].exists(), "временный лист с лицами не остаётся после отправки"
    assert "Голосом из шлема" in sent["caption"] and "без подписи" in sent["caption"]
    assert "полный отрезок" in sent["caption"] and len(sent["caption"]) <= 1024
    buttons = [button for row in sent["keyboard"]["inline_keyboard"] for button in row]
    assert [button["callback_data"] for button in buttons] == [
        "studio:clip:1:view",
        "studio:clip:1:no",
        "studio:clip:2:view",
        "studio:clip:2:no",
    ]
    assert all(studio.CALLBACK_RE.match(button["callback_data"]) for button in buttons)
    assert all(len(button["callback_data"].encode("utf-8")) <= 64 for button in buttons)
    state = json.loads(state_path.read_text(encoding="utf-8"))
    assert state["clips"]["2"]["id"] == CLIPS[1]["id"] and state["clips"]["2"]["privacy"] == "check"
    assert state["clips"]["2"]["review_message_id"] == 8


def test_scan_is_silent_without_new_videos_and_honest_on_engine_failure(tmp_path):
    config = media_config(tmp_path, [])
    bot = FakeBot()
    state_path = tmp_path / "state.json"
    assert lib.scan(bot, config, state_path, 42, run=FakeRun(), out=lambda *a: None) == 0
    assert bot.sent == [], "нового нет — Шифу ничего не приходит"
    lines = []
    assert lib.scan(bot, config, state_path, 42, run=FakeRun(returncode=2), out=lines.append) == -1
    assert "код 2" in lines[0] and bot.sent == []


def test_retry_failed_sheet_reuses_buttons_and_does_not_resend_delivered_batch(tmp_path):
    """Движок уже нарезал всё на первом запуске: новые элементы второго scan пусты, но очередь живёт в manifest."""
    clips = [{**CLIPS[0], "id": f"clip-{index}"} for index in range(8)]
    clips += [{**CLIPS[0], "id": "checked", "privacy": "ok"}, {**CLIPS[0], "id": "refused", "privacy": "no"}]
    config = media_config(tmp_path, clips)
    bot = FakeBot([{"ok": True, "result": {"message_id": 61}}, {"ok": False, "description": "temporary error"}])
    state_path = tmp_path / "state.json"
    runner = FakeRun(stdout=json.dumps({"clips": [], "sheet": ""}))
    assert lib.scan(bot, config, state_path, 42, run=runner, out=lambda *a: None) == -1
    failed_buttons = bot.sent[1]["keyboard"]
    state = json.loads(state_path.read_text(encoding="utf-8"))
    assert all(state["clips"][str(key)]["review_message_id"] == 61 for key in range(1, 6))
    assert all("review_message_id" not in state["clips"][str(key)] for key in range(6, 9))
    assert lib.scan(bot, config, state_path, 42, run=runner, out=lambda *a: None) == 3
    assert bot.sent[2]["keyboard"] == failed_buttons
    assert lib.scan(bot, config, state_path, 42, run=runner, out=lambda *a: None) == 0
    assert len(bot.sent) == 3
    assert all(not request["path"].exists() for request in bot.sent)
    state = json.loads(state_path.read_text(encoding="utf-8"))
    assert {record["privacy"] for record in state["clips"].values()} == {"check"}, "доставка — не одобрение"
    assert {record["id"] for record in state["clips"].values()} == {f"clip-{index}" for index in range(8)}


def test_scan_wont_run_alongside_other_delivery(tmp_path):
    bot = FakeBot()
    runner = FakeRun()
    state_path = tmp_path / "state.json"
    with state_path.with_suffix(".library-scan.lock").open("a") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        assert lib.scan(bot, CFG, state_path, 42, run=runner, out=lambda *a: None) == 0
    assert bot.sent == [] and runner.calls == []


def test_engine_is_checked_out_at_the_pinned_ref_before_a_command(tmp_path):
    config = media_config(tmp_path, [])
    run = FakeRun(stdout="{}", head="b" * 40)
    lib.engine(config, ["library-set"], run=run)
    assert ["git", "-C", "/fs", "checkout", "-q", "--detach", CFG["ref"]] in run.calls
    assert run.calls[-1][-1] == "library-set"


def test_button_sets_privacy_only_after_a_preview_of_the_same_file(tmp_path):
    config = media_config(tmp_path, CLIPS)
    record = {"id": CLIPS[0]["id"], "privacy": "check"}
    state = {"clips": {"1": record}}
    run = FakeRun()
    assert "Сначала открой" in lib.apply_clip_action(state, "1", "ok", cfg=config, run=run)
    assert not run.calls and record["privacy"] == "check"
    record["preview_message_id"] = 73
    record["preview_revision"] = lib.clip_segment(config, record["id"])[3]
    answer = lib.apply_clip_action(state, "1", "ok", cfg=config, run=run)
    assert answer == "Клип 1: показываем в сюжетах."
    assert run.calls[-1][3:] == ["library-set", "--media", config["media"], "--id", CLIPS[0]["id"], "--privacy", "ok"]
    assert record["privacy"] == "ok"
    assert lib.apply_clip_action(state, "9", "ok", cfg=config, run=run).startswith("Этого клипа уже нет")
    assert lib.apply_clip_action(state, "1", "maybe", cfg=config, run=run) == "Непонятное действие."
    failed = lib.apply_clip_action(state, "1", "no", cfg=config, run=FakeRun(returncode=1))
    assert failed.startswith("Не записал решение") and record["privacy"] == "ok"
    record["privacy"] = "check"
    (Path(config["media"]) / CLIPS[0]["file"]).write_bytes(b"new video")
    run.calls.clear()
    assert "изменились" in lib.apply_clip_action(state, "1", "ok", cfg=config, run=run)
    assert not run.calls and record["privacy"] == "check"


def test_preview_is_exact_mute_window_and_does_not_approve_clip(tmp_path):
    config = media_config(tmp_path, CLIPS)
    record = {"id": CLIPS[0]["id"], "privacy": "check"}
    bot = FakeBot()

    def fake_ffmpeg(args, **kwargs):
        assert args[0] == "ffmpeg" and "-an" in args
        assert args[args.index("-ss") + 1] == "3.75" and args[args.index("-t") + 1] == "6.0"
        Path(args[-1]).write_bytes(b"preview")
        return subprocess.CompletedProcess(args, 0)

    assert lib.preview_clip(bot, config, record, "3", 42, run=fake_ffmpeg) == ""
    assert record["privacy"] == "check" and record["preview_message_id"] == 8
    assert not bot.sent[0]["path"].exists()
    buttons = bot.sent[0]["keyboard"]["inline_keyboard"][0]
    assert buttons[0]["callback_data"] == "studio:clip:3:ok"


def blurred_config(tmp_path):
    config = media_config(tmp_path, CLIPS)
    media = Path(config["media"])
    items = json.loads((media / "library.json").read_text(encoding="utf-8"))["items"]
    items[0]["blur"] = "blurred/robbox-hil-20261221-1.mp4"
    (media / "library.json").write_text(json.dumps({"items": items}, ensure_ascii=False), encoding="utf-8")
    (media / "blurred").mkdir()
    (media / "blurred" / "robbox-hil-20261221-1.mp4").write_bytes(b"blurred")
    return config


def test_preview_offers_blur_and_blurred_preview_shows_the_copy_from_zero(tmp_path):
    config = media_config(tmp_path, CLIPS)
    record = {"id": CLIPS[0]["id"], "privacy": "check"}
    bot = FakeBot()

    def fake_ffmpeg(args, **kwargs):
        Path(args[-1]).write_bytes(b"preview")
        fake_ffmpeg.inputs.append((args[args.index("-i") + 1], args[args.index("-ss") + 1]))
        return subprocess.CompletedProcess(args, 0)

    fake_ffmpeg.inputs = []
    assert lib.preview_clip(bot, config, record, "3", 42, run=fake_ffmpeg) == ""
    rows = bot.sent[0]["keyboard"]["inline_keyboard"]
    assert [button["callback_data"] for row in rows for button in row] == [
        "studio:clip:3:ok",
        "studio:clip:3:no",
        "studio:clip:3:blur",
    ]
    assert all(studio.CALLBACK_RE.match(button["callback_data"]) for row in rows for button in row)
    assert "Размыть лица" in bot.sent[0]["caption"]
    (tmp_path / "b").mkdir()
    config = blurred_config(tmp_path / "b")
    assert lib.preview_clip(bot, config, record, "3", 42, run=fake_ffmpeg, note="Лица нашлись в 4 из 90.") == ""
    copy = Path(config["media"]).resolve() / "blurred" / "robbox-hil-20261221-1.mp4"
    assert fake_ffmpeg.inputs[-1] == (str(copy), "0.0")
    sent = bot.sent[-1]
    assert [button["text"] for row in sent["keyboard"]["inline_keyboard"] for button in row] == [
        "Показывать так",
        "Не показывать",
    ]
    assert "в клетку" in sent["caption"] and "Лица нашлись в 4 из 90." in sent["caption"]
    assert len(sent["caption"]) <= 1024
    assert record["preview_revision"][0] == "blurred/robbox-hil-20261221-1.mp4"


def test_blur_button_runs_the_engine_then_sends_the_copy_without_approving(tmp_path, monkeypatch):
    config = blurred_config(tmp_path)
    record = {"id": CLIPS[0]["id"], "privacy": "check"}
    stats = {"frames": 180, "checked_frames": 90, "faces_frames": 12, "detector": "yunet-2022mar"}
    run = FakeRun(stdout=json.dumps({"clip": {}, "stats": stats}))
    previews = []
    monkeypatch.setattr(lib, "preview_clip", lambda *args, **kwargs: previews.append(kwargs["note"]) or "")
    assert lib.blur_clip(FakeBot(), config, record, "3", 42, run=run) == ""
    command = [call for call in run.calls if call[1:3] == ["-m", "feedstudio.cli"]][-1][3:]
    assert command == ["library-blur", "--media", config["media"], "--id", CLIPS[0]["id"], "--json"]
    assert previews == ["Лица нашлись в 12 из 90 проверенных кадров."] and record["privacy"] == "check"
    run = FakeRun(stdout=json.dumps({"clip": {}, "stats": {**stats, "faces_frames": 0}}))
    lib.blur_clip(FakeBot(), config, record, "3", 42, run=run)
    assert "не разрешай" in previews[-1], "детектор ничего не нашёл — это не повод разрешать"
    assert "Не смог закрыть лица" in lib.blur_clip(FakeBot(), config, record, "3", 42, run=FakeRun(returncode=1))
    assert "не отчитался" in lib.blur_clip(FakeBot(), config, record, "3", 42, run=FakeRun(stdout="не json"))
    assert len(previews) == 2


def test_ok_under_the_old_unblurred_preview_does_not_approve_the_copy(tmp_path):
    config = media_config(tmp_path, CLIPS)
    record = {"id": CLIPS[0]["id"], "privacy": "check", "preview_message_id": 73}
    record["preview_revision"] = lib.clip_segment(config, record["id"])[3]
    state = {"clips": {"1": record}}
    media = Path(config["media"])
    items = json.loads((media / "library.json").read_text(encoding="utf-8"))["items"]
    items[0]["blur"] = "blurred/robbox-hil-20261221-1.mp4"
    (media / "library.json").write_text(json.dumps({"items": items}, ensure_ascii=False), encoding="utf-8")
    (media / "blurred").mkdir()
    (media / "blurred" / "robbox-hil-20261221-1.mp4").write_bytes(b"blurred")
    run = FakeRun()
    assert "изменились" in lib.apply_clip_action(state, "1", "ok", cfg=config, run=run)
    assert not run.calls and record["privacy"] == "check"
    record["preview_revision"] = lib.clip_segment(config, record["id"])[3]
    assert lib.apply_clip_action(state, "1", "ok", cfg=config, run=run) == (
        "Клип 1: показываем в сюжетах только с лицами в клетку."
    )


# версии движка с `library-blur` (feed-studio#35); новый пин — сюда же с номером PR движка
ENGINE_WITH_LIBRARY_BLUR = {
    "550a78280fa166d5e7042b0a5e6e38c4e62c5a09": "feed-studio#35",
    "bc4d8a4aad33d979855448e4eb3ecae2aaeb49f0": "feed-studio#36 поверх #35",
    "d092dc48b6fe8ba87e2c4429ea06a5e042dbe48a": "feed-studio#37 поверх #36",
    "afa4e01ace7297d03100ee59f77ff801580a4cfa": "feed-studio#39 поверх #37",
    "066744b5a85423f85a2d36c6e69d62a191243b85": "feed-studio#40 поверх #39",
    "eee40ad051905a154980a28e02c21f2dd2d581e4": "feed-studio#41 поверх #40",
}


def test_the_pin_has_library_blur():
    config = json.loads((REPO / "docker" / "studio" / "feed-studio.json").read_text(encoding="utf-8"))
    assert config["ref"] in ENGINE_WITH_LIBRARY_BLUR, "кнопка «Размыть лица» зовёт library-blur (feed-studio#35)"


def test_blur_button_goes_to_the_background_job_only_from_the_owner_chat(tmp_path, monkeypatch):
    jobs = []
    monkeypatch.setattr(lib, "review_job", lambda *args: jobs.append(args))
    bot = FakeBot()
    runner = studio.JobRunner(threaded=False, out=lambda *args: None)
    callback = {
        "id": "abc",
        "data": "studio:clip:3:blur",
        "from": {"id": studio.SHIFU_CHAT_ID},
        "message": {"chat": {"id": studio.SHIFU_CHAT_ID}, "message_id": 92},
    }
    assert studio._on_callback(bot, tmp_path / "state.json", None, 57, callback, runner, lambda *args: None) == 1
    assert jobs[0][2:6] == ("3", "blur", studio.SHIFU_CHAT_ID, 92)
    assert "Закрываю лица" in bot.sent[0]["text"]


def test_review_job_wont_approve_from_an_old_preview(tmp_path, monkeypatch):
    state = tmp_path / "state.json"
    state.write_text(json.dumps({"clips": {"3": {"id": CLIPS[0]["id"], "preview_message_id": 82}}}), encoding="utf-8")
    seen = []
    monkeypatch.setattr(lib, "apply_clip_action", lambda *args: seen.append(args) or "готово")
    bot = FakeBot()
    lib.review_job(bot, state, "3", "ok", 42, 81)
    assert not seen and "последним видео" in bot.sent[0]["text"]
    lib.review_job(bot, state, "3", "ok", 42, 82)
    assert len(seen) == 1


def test_only_owner_private_chat_can_request_full_clip(tmp_path, monkeypatch):
    jobs = []
    monkeypatch.setattr(lib, "review_job", lambda *args: jobs.append(args))
    state_path = tmp_path / "state.json"
    bot = FakeBot()
    runner = studio.JobRunner(threaded=False, out=lambda *args: None)
    callback = {
        "id": "abc",
        "data": "studio:clip:3:view",
        "from": {"id": studio.SHIFU_CHAT_ID},
        "message": {"chat": {"id": -100}, "message_id": 91},
    }
    assert studio._on_callback(bot, state_path, None, 55, callback, runner, lambda *args: None) == 1
    assert not jobs and "только в личке" in bot.sent[-1]["text"]
    callback["message"]["chat"]["id"] = studio.SHIFU_CHAT_ID
    assert studio._on_callback(bot, state_path, None, 56, callback, runner, lambda *args: None) == 1
    assert len(jobs) == 1 and jobs[0][2:6] == ("3", "view", studio.SHIFU_CHAT_ID, 91)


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


def test_caption_of_maximum_batch_fits_and_keeps_every_number():
    clips = [
        dict(CLIPS[0], title="Мостик в шлеме: задание роботу — съездить в санузел, проверить, курит ли там кто-то")
    ] * lib.CLIPS_PER_SHEET
    caption = lib.offer_caption(clips)
    assert len(caption) <= 1024
    assert all(
        f"{number}) " in caption for number in range(1, lib.CLIPS_PER_SHEET + 1)
    ), "номер каждой строки виден — им отвечают кнопкой"

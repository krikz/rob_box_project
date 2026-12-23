"""Агент студии делает и просьбы словами над черновиком — не только разговор (слово Шифу 22.12).

22.12 Шифу написал к черновику со сканом «сделай прикольный пролёт по мастерской, будто мы шмель или муха». Слово
«видео» увело просьбу в код кнопки «Видео», и тот собрал карточку поста. Шифу: «студия это просто Гермес с профилем,
инструментами и инструкцией, а не зажатое гамно, которое надо постоянно чему-то учить». Сеть не нужна.
"""

import json
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as cs  # noqa: E402
import studio_agent as agent  # noqa: E402
import studio_messages as messages  # noqa: E402

REQUEST = "Вот тебе материалы для видео сделай прикольный пролет по мастерской будто мы шмель или муха"


def message(message_id, text, reply_to=None):
    item = {"chat": {"id": cs.SHIFU_CHAT_ID}, "message_id": message_id, "text": text}
    if reply_to:
        item["reply_to_message"] = {"message_id": reply_to}
    return item


def draft(post_id, active, message_id, status="proposed", media=""):
    return {"id": post_id, "status": status, "title": f"Черновик {post_id}", "body_html": f"<b>Черновик {post_id}</b>",
            "message_id": message_id, "active_at": active, "media_path": media}  # fmt: skip


class Runner:
    def __init__(self):
        self.submitted = []

    def claim(self, key):
        return True

    def submit(self, key, *args):
        self.submitted.append((key, args))


@pytest.fixture
def routed(tmp_path, monkeypatch):
    taken = []
    monkeypatch.setattr(agent, "take", lambda bot, state_path, runner, note="", file=None, out=print, post_id="":
                        taken.append((note, post_id)))  # fmt: skip
    state_path = tmp_path / "state.json"

    def send(state, text, reply_to=None, enabled=True):
        if enabled:
            monkeypatch.setenv(agent.ENABLE_ENV, "1")
        else:
            monkeypatch.delenv(agent.ENABLE_ENV, raising=False)
        state_path.write_text(json.dumps(state, ensure_ascii=False), encoding="utf-8")
        runner = Runner()
        messages.route(None, state_path, None, 1, message(10, text, reply_to), runner, lambda *_: None)
        return runner

    return taken, send


def test_a_request_over_the_draft_goes_to_the_agent_with_that_draft(routed):
    taken, send = routed
    state = {"posts": {"p1": draft("p1", time.time() - 60, 77)}}
    runner = send(state, REQUEST)
    assert taken == [(REQUEST, "p1")] and not runner.submitted, "код кнопки «Видео» не зовётся"
    taken.clear()
    runner = send(state, REQUEST, enabled=False)
    assert not taken and runner.submitted[0][0] == "post:p1", "агент выключен — прежний путь"


def test_publishing_stays_with_the_button(routed):
    taken, send = routed
    runner = send({"posts": {"p1": draft("p1", time.time() - 60, 77)}}, "Опубликуй его")
    assert not taken and runner.submitted and runner.submitted[0][0] == "reply", "публикация — кнопкой, не агентом"


def test_several_drafts_or_none_also_go_to_the_agent(routed):
    taken, send = routed
    old = time.time() - 30 * 3600
    send({"posts": {"p1": draft("p1", old, 77), "p2": draft("p2", old, 78)}}, "сделай видео покороче")
    send({"posts": {}}, "сделай ролик про скан мастерской")
    assert taken == [("сделай видео покороче", ""), ("сделай ролик про скан мастерской", "")]


def test_the_task_shows_the_drafts_and_copies_their_media(tmp_path, monkeypatch):
    monkeypatch.setattr(agent, "JOBS", tmp_path / "jobs")
    video = tmp_path / "fly.mp4"
    video.write_bytes(b"\x00" * 4096)
    now = time.time()
    state = {"posts": {
        "p1": draft("p1", now - 3600, 77, media=str(video)),
        "p2": draft("p2", now - 60, 78),
        "p3": draft("p3", now - 10, 79, status="approved"),
        "p4": draft("p4", now - 120, 80), "p5": draft("p5", now - 7200, 81),
    }}  # fmt: skip
    drafts = agent.open_drafts(state, ["p1"])
    assert [item["id"] for item in drafts] == ["p1", "p2", "p4"], "целевой первым, затем свежие; вышедший — нет"
    root = agent.prepare("a20261222-1900", [REQUEST], [], [], drafts)
    assert (root / "in" / "drafts" / "p1.mp4").read_bytes() == video.read_bytes()
    prompt = (root / "prompt.md").read_text(encoding="utf-8")
    assert "p1 «Черновик p1» — Шифу говорит о нём; медиа: /jobs/a20261222-1900/in/drafts/p1.mp4" in prompt
    assert "p2 «Черновик p2»; без медиа" in prompt and '"replaces": "<id>"' in prompt


class Bot:
    def __init__(self):
        self.calls = []

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.calls.append(("sendMedia", Path(path).name))
        return {"ok": True, "result": {"message_id": 501}}

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML"):
        self.calls.append(("sendMessage", text))
        return {"ok": True, "result": {"message_id": 502}}

    def delete_message(self, chat_id, message_id):
        self.calls.append(("deleteMessage", message_id))
        return {"ok": True}

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode=None):
        self.calls.append(("editMessageText", text))
        return {"ok": True, "result": {"message_id": message_id}}


def test_a_reworked_draft_replaces_the_old_one_instead_of_a_second_post(tmp_path, monkeypatch):
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path / "run"))
    monkeypatch.setattr(cs, "SHIFU_CHAT_ID", 1)
    state_path = tmp_path / "state.json"
    record = dict(draft("p1", time.time(), 410), last_motion={"template": "post_card"})
    state_path.write_text(json.dumps({"posts": {"p1": record, "p9": draft("p9", 0, 300, status="approved")}}),
                          encoding="utf-8")  # fmt: skip
    root = tmp_path / "jobs" / "a20261222-1900"
    (root / "out").mkdir(parents=True)
    (root / "out" / "fly.mp4").write_bytes(b"\x00" * 2048)
    (root / "out" / "post.json").write_text(json.dumps({
        "title": "Мастерская глазами мухи", "body_html": "<b>Мастерская глазами мухи</b>\n\nТекст.\n\n#роббокс",
        "media": "out/fly.mp4", "replaces": "p1"}, ensure_ascii=False), encoding="utf-8")  # fmt: skip
    _answer, post, _found = agent.collect(root)
    assert post["replaces"] == "p1"
    bot = Bot()
    assert agent.deliver(bot, state_path, root, post, out=lambda *_: None) == "p1"
    saved = json.loads(state_path.read_text(encoding="utf-8"))["posts"]["p1"]
    assert saved["title"] == "Мастерская глазами мухи" and saved["message_id"] == 501
    assert saved["media_path"].endswith("p1-20261222-1900.mp4") and not saved.get("last_motion")
    assert 410 in saved["old_message_ids"]
    assert ("deleteMessage", 410) in bot.calls, "прежний черновик убран из чата"
    post["replaces"] = "p9"
    assert agent.deliver(Bot(), state_path, root, post, out=lambda *_: None) != "p9", "вышедший пост не переписывается"


def test_a_draft_outside_the_task_is_not_replaced(tmp_path, monkeypatch):
    """Проба 22.12: просьба не о черновике, агент написал replaces чужого s20261222 — студия делает новый пост."""
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path / "run"))
    monkeypatch.setattr(cs, "SHIFU_CHAT_ID", 1)
    state_path = tmp_path / "state.json"
    state_path.write_text(json.dumps({"posts": {"s20261222": draft("s20261222", time.time(), 395)}}), encoding="utf-8")
    root = tmp_path / "jobs" / "a20261222-2000"
    (root / "out").mkdir(parents=True)
    post = {"title": "Мастерская глазами мухи", "body_html": "<b>Мастерская глазами мухи</b>\n\n#роббокс",
            "tags": ["#роббокс"], "media_path": "", "replaces": "s20261222"}  # fmt: skip
    bot = Bot()
    assert agent.deliver(bot, state_path, root, post, out=lambda *_: None, allowed=[]) == "p20261222-2000"
    assert ("deleteMessage", 395) not in bot.calls
    saved = json.loads(state_path.read_text(encoding="utf-8"))["posts"]
    assert saved["s20261222"]["title"] == "Черновик s20261222", "чужой черновик не тронут"


def test_without_a_target_the_task_has_no_drafts(tmp_path, monkeypatch):
    monkeypatch.setattr(agent, "JOBS", tmp_path / "jobs")
    monkeypatch.setattr(agent, "engine_ready", lambda run=None: "")
    monkeypatch.setattr(cs, "SHIFU_CHAT_ID", 1)
    original = agent.sp.Progress.__init__

    def fast(self, *args, **kwargs):
        kwargs.setdefault("min_interval", 0.0)
        kwargs.setdefault("sleep", lambda _s: None)
        original(self, *args, **kwargs)

    monkeypatch.setattr(agent.sp.Progress, "__init__", fast)
    state_path = tmp_path / "state.json"
    state_path.write_text(json.dumps({"posts": {"s20261222": draft("s20261222", time.time(), 395)}}), encoding="utf-8")
    prompts = []

    def runner(cmd, **kwargs):
        root = Path(cmd[cmd.index("--in") + 1])
        prompts.append((root / "prompt.md").read_text(encoding="utf-8"))
        (root / "out" / "answer.txt").write_text("Сделал.", encoding="utf-8")
        return subprocess.CompletedProcess(cmd, 0, "", "")

    window = {"percent": 0, "week": 10, "reset": "20:00 UTC", "seconds": 100}
    agent.handle(Bot(), state_path, [REQUEST], [], lambda *_: None, runner=runner, quota=lambda: window)
    agent.handle(Bot(), state_path, ["сделай его короче"], [], lambda *_: None, runner=runner, quota=lambda: window,
                 targets=["s20261222"])  # fmt: skip
    assert "Черновики на обсуждении" not in prompts[0], "просьба не о черновике — черновиков в задаче нет"
    assert "s20261222 «Черновик s20261222» — Шифу говорит о нём" in prompts[1]


def test_the_brief_keeps_the_agent_on_the_task():
    brief = (REPO / "scripts" / "telegram" / "studio_agent_brief.md").read_text(encoding="utf-8")
    for rule in ("Сначала сделай, потом проверяй", "Ты не видишь картинок и видео", "Код студии не изучай"):
        assert rule in brief


def test_a_follow_up_right_after_a_draft_is_about_that_draft(routed):
    """«А сделай другой маршрут» через минуту после черновика агента — о нём, а не второй такой же пост."""
    taken, send = routed
    send({"posts": {"p1": draft("p1", time.time() - 60, 77)}}, "А сделай другой маршрут, побыстрее")
    send({"posts": {"p1": draft("p1", time.time() - 3 * 3600, 77)}}, "А сделай другой маршрут, побыстрее")
    send({"posts": {"p1": draft("p1", time.time() - 3 * 3600, 77)}}, "А сделай другой маршрут", reply_to=77)
    send({"posts": {"p1": draft("p1", time.time() - 60, 77, status="approved")}}, "Как дела у робота?")
    assert [post_id for _note, post_id in taken] == ["p1", "", "p1", ""]

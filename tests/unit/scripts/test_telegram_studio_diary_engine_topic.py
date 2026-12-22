"""Тему дневника выбирает редактор движка feed-studio — тот же, что собирает сюжеты (20.12, #6307).

По одному факту следующей темой дневника выходила правка производительности недельной давности («кадр камеры
приходит в шлем размером под экран»), а в ленте были экскурсия и подъезд к людям. Дневник берёт второй по силе
непоказанный сюжет движка: сильнейший в то же утро уйдёт слоту сюжета.
"""

import json
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_draft as draft  # noqa: E402
import studio_feed_ledger as feed_ledger  # noqa: E402
import studio_feed_reel as feed_reel  # noqa: E402
import studio_jobs as jobs  # noqa: E402
import studio_state as st  # noqa: E402

NOW = datetime(2026, 12, 22, 2, 0, 5, tzinfo=timezone.utc)


def pr(number, title, at="2026-12-19T10:00:00Z", files=1):
    return {"kind": "merged_pr", "key": f"pr:{number}", "claim": f"PR #{number} влит в develop: {title}",
            "source": f"PR #{number} (u)", "merged_at": at, "paths": ["a.py"] * files}  # fmt: skip


# Как 20.12: правка производительности трогает много файлов — по баллам студии она впереди.
FACTS = [
    pr(5794, "perf(quest): кадр камеры приходит в шлем размером под экран в кадре", "2026-12-14T10:00:00Z", files=20),
    pr(6285, "feat(dialog): на остановках экскурсии робот поворачивается к гостям"),
    pr(6290, "feat(nav): подъехать к далёкому человеку и догнать по свежей встрече"),
]
LEADS = [
    {"key": "pr:6285", "topics": ["dialog"], "channel": "robbox", "title": "Робот учится поворачиваться к гостям"},
    {"key": "pr:6290", "topics": ["nav"], "channel": "robbox", "title": "Подъехать к далёкому человеку"},
]


def test_the_diary_takes_the_second_story_and_leaves_the_first_to_the_story_slot():
    assert draft.pick_fact(FACTS)["key"] == "pr:5794", "по фактам студии — правка производительности от 14.12"
    picked = draft.pick_topic(FACTS, {}, leads=LEADS)
    assert picked["key"] == "pr:6290" and picked["story_topics"] == ["nav"] and picked["story_channel"] == "robbox"
    assert picked["claim"] == FACTS[2]["claim"], "факт — тот же, что собрала студия: с описанием и временем"
    assert draft.pick_topic(FACTS, {}, leads=LEADS[:1])["key"] == "pr:6285", "сюжет один — берём его"


def test_a_shown_or_waiting_topic_is_not_offered_again_and_no_engine_means_the_old_choice():
    covered = {"covered": {"pr:6290": {}}}
    assert draft.pick_topic(FACTS, covered, leads=LEADS)["key"] == "pr:6285", "второй уже вышел — берём первый"
    waiting = {"posts": {"p1": {"status": "approved", "fact_keys": ["pr:6290"]},
                         "p2": {"status": "proposed", "fact_keys": ["pr:6285"]}}}  # fmt: skip
    assert draft.pick_topic(FACTS, waiting, leads=LEADS)["key"] == "pr:5794", "оба заняты — выбор по фактам"
    assert draft.pick_topic(FACTS, {}, leads=[])["key"] == "pr:5794"
    assert "story_topics" not in draft.pick_topic(FACTS, {}, leads=[])


def test_an_event_the_session_did_not_collect_is_read_from_github():
    asked = []

    def refetch(key):
        asked.append(key)
        return pr(6290, "feat(nav): подъехать к далёкому человеку и догнать по свежей встрече")

    picked = draft.pick_topic(FACTS[:2], {}, leads=LEADS, refetch=refetch)
    assert asked == ["pr:6290"] and picked["key"] == "pr:6290" and picked["story_topics"] == ["nav"]
    gone = draft.pick_topic(FACTS[:2], {}, leads=LEADS, refetch=lambda key: {})
    assert gone["key"] == "pr:6285", "событие не нашлось — следующий сюжет"


def test_the_diary_topic_goes_to_the_shown_journal_with_the_post_media():
    fact = dict(FACTS[2], story_topics=["nav"], story_channel="robbox")
    manifest = draft.story_manifest({"id": "p20261222-101", "media_path": "/run/media/p20261222-101-card.png"}, fact)
    assert manifest == {"board": "robbox-post-p20261222-101", "kind": "story", "channel": "robbox", "topics": ["nav"],
                        "clips": [], "media": "/run/media/p20261222-101-card.png"}  # fmt: skip
    assert feed_ledger.bound_manifest(manifest, manifest["media"]) == manifest
    assert draft.story_manifest({"id": "p1", "media_path": ""}, fact) == {}, "без медиа привязать не к чему"
    assert draft.story_manifest({"id": "p1", "media_path": "/x.png"}, FACTS[0]) == {}, "тему выбрала студия — записи нет"


class Engine:
    """Подставка `feedstudio.cli story`: сюжеты по порядку силы, показанные темы пропускает — как движок."""

    STORIES = [("dialog", "pr:6285", "Робот учится поворачиваться к гостям"), ("nav", "pr:6290", "Подъехать к человеку"),
               ("bridge", "pr:6166", "Карточка «кто перед роботом»")]  # fmt: skip

    def __init__(self, code=0):
        self.code, self.calls, self.ledgers = code, [], []

    def __call__(self, cmd, **kwargs):
        args = cmd[3:]
        self.calls.append(args)
        events = Path(args[args.index("--events") + 1])
        if not events.exists():
            events.write_text("{}\n", encoding="utf-8")
        ledger = json.loads(Path(args[args.index("--ledger") + 1]).read_text(encoding="utf-8"))["entries"]
        self.ledgers.append(ledger)
        shown = {topic for entry in ledger if entry["status"] == "published" for topic in entry["topics"]}
        left = [story for story in self.STORIES if story[0] not in shown]
        if self.code or not left:
            return subprocess.CompletedProcess(cmd, self.code or 3, "сюжета нет", "")
        topic, key, title = left[0]
        board = {"id": "robbox-story-2026-12-22", "kind": "story", "channel": "robbox", "topics": [topic],
                 "scenes": [{"type": "story", "title": title, "findings": [{"id": f"gh:krikz/rob_box_project:{key}"}]},
                            {"type": "outro"}]}  # fmt: skip
        Path(args[args.index("--out") + 1]).write_text(json.dumps(board, ensure_ascii=False), encoding="utf-8")
        return subprocess.CompletedProcess(cmd, 0, "", "")


@pytest.fixture
def home(tmp_path, monkeypatch):
    engine = tmp_path / "feed-studio"
    (engine / "feedstudio").mkdir(parents=True)
    (engine / "feedstudio" / "cli.py").write_text("", encoding="utf-8")
    (engine / "profiles" / "robbox").mkdir(parents=True)
    (engine / "profiles" / "robbox" / "profile.json").write_text(json.dumps({"id": "robbox"}), encoding="utf-8")
    config = {"dir": str(engine), "profile": "profiles/robbox/profile.json", "days": 7}
    (tmp_path / "feed-studio.json").write_text(json.dumps(config), encoding="utf-8")
    (tmp_path / "queue").mkdir()
    monkeypatch.setenv("STUDIO_DIGEST_CONFIG", str(tmp_path / "feed-studio.json"))
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path / "queue"))
    monkeypatch.setenv("STUDIO_STATE", str(tmp_path / "state.json"))
    monkeypatch.setenv("STUDIO_FEED_REEL", "1")
    return tmp_path


def test_the_engine_is_asked_for_the_next_story_by_marking_the_previous_topic_shown(home):
    engine = Engine()
    leads = feed_reel.story_leads(2, run=engine, now=NOW)
    assert [lead["key"] for lead in leads] == ["pr:6285", "pr:6290"]
    assert [lead["topics"] for lead in leads] == [["dialog"], ["nav"]] and leads[0]["channel"] == "robbox"
    first, second = engine.calls
    assert first[0] == "story" and "--write" not in first and "--media" not in first, "только выбор темы: без модели и клипов"
    assert first[first.index("--since") + 1] == "2026-12-15T02:00:05Z" and first[first.index("--until") + 1] == "2026-12-22T02:00:05Z"
    assert engine.ledgers[0] == [] and [entry["topics"] for entry in engine.ledgers[1]] == [["dialog"]]
    assert engine.ledgers[1][0]["at"] < "2026-12-22T02:00:05", "запись раньше конца окна — иначе движок её не учтёт"


def test_an_approved_post_waiting_for_its_slot_keeps_its_topic_taken(home):
    """Дневник не предлагает тему поста, который уже одобрен и ждёт слота; журнал движка при этом не меняется."""
    media = str(home / "reel.mp4")
    manifest = {"board": "robbox-post-p20261220-246", "kind": "story", "channel": "robbox", "topics": ["dialog"],
                "clips": ["bridge-overview"], "media": media}  # fmt: skip
    (home / "queue" / "903-post.md").write_text(
        "---\nstatus: approved\nmedia: " + media + "\nnot_before: 2026-12-22T10:00:00Z\nmessage_id:\n"
        "hashtags: #роббокс #дневник\nposted_at:\nfeed_studio: " + json.dumps(manifest, ensure_ascii=False) + "\n---\n"
        "<b>Заголовок</b>\n\nТекст.\n\n#роббокс #дневник\n",
        encoding="utf-8",
    )
    assert feed_ledger.snapshot(home / "queue", home / "state.json", "robbox", out=lambda _line: None) == [], (
        "журнал движка считает показом только подтверждённую публикацию"
    )
    entries = feed_ledger.approved_entries(home / "queue", "robbox", NOW, out=lambda _line: None)
    assert [(entry["status"], entry["topics"], entry["clips"]) for entry in entries] == [("published", ["dialog"], ["bridge-overview"])]
    assert entries[0]["at"] < NOW.isoformat()
    leads = feed_reel.story_leads(2, run=Engine(), now=NOW)
    assert [lead["key"] for lead in leads] == ["pr:6290", "pr:6166"], "тема одобренного поста занята"


def test_a_story_draft_waiting_for_shifu_keeps_its_topic_taken_for_the_diary(home):
    """Дневник не берёт сюжет черновика, который ещё ждёт решения: иначе у Шифу две копии одного сюжета."""
    media = str(home / "story.mp4")
    manifest = {"board": "robbox-story-2026-12-21", "kind": "story", "channel": "robbox", "topics": ["dialog"],
                "clips": ["bridge-guest"], "media": media}  # fmt: skip
    state = {"posts": {"s20261221": {"status": "proposed", "media_path": media, "feed_studio": manifest,
                                     "feed_studio_delivered": {"media": media, "at": "2026-12-21T07:01:00Z"}}}}  # fmt: skip
    (home / "state.json").write_text(json.dumps(state, ensure_ascii=False), encoding="utf-8")
    leads = feed_reel.story_leads(2, run=Engine(), now=NOW)
    assert [lead["key"] for lead in leads] == ["pr:6290", "pr:6166"], "тема открытого черновика занята"
    state["posts"]["s20261221"]["status"] = "expired"
    (home / "state.json").write_text(json.dumps(state, ensure_ascii=False), encoding="utf-8")
    assert [lead["key"] for lead in feed_reel.story_leads(2, run=Engine(), now=NOW)] == ["pr:6285", "pr:6290"]


def test_no_engine_or_no_story_gives_an_empty_list(home, monkeypatch):
    assert feed_reel.story_leads(2, run=Engine(code=1), now=NOW) == []
    only = Engine()
    only.STORIES = Engine.STORIES[:1]
    assert [lead["key"] for lead in feed_reel.story_leads(2, run=only, now=NOW)] == ["pr:6285"]
    monkeypatch.setenv("STUDIO_FEED_REEL", "0")
    assert feed_reel.story_leads(2, run=Engine(), now=NOW) == []


def test_the_draft_job_writes_the_engine_topic_and_remembers_it_for_the_journal(home, monkeypatch, tmp_path):
    import studio_progress as sp

    facts_path = tmp_path / "facts.json"
    facts_path.write_text(json.dumps({"visible_facts": FACTS[:2]}, ensure_ascii=False), encoding="utf-8")
    state_path = tmp_path / "studio-state.json"
    st.save_state(state_path, {})
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path / "run"))
    monkeypatch.setattr(sp, "MIN_INTERVAL", 0.0)
    topic = dict(FACTS[2], story_topics=["nav"], story_channel="robbox")
    seen = {}
    monkeypatch.setattr(draft, "pick_topic", lambda facts, state: topic)

    def build_post(facts, shifu_rules=None, fact=None):
        seen["fact"] = fact
        return {"title": "Робот догоняет человека", "body_html": "<b>Робот догоняет человека</b>\n\nОн едет к тому, кого видел. #роббокс #навигация",
                "tags": ["#роббокс", "#навигация"], "media_ref": "", "fact_keys": ["pr:6290"], "fact_dicts": [fact],
                "source": "PR #6290 (u)", "why": "", "checks": {"numbers": 0, "numbers_ok": 0, "length": 40}, "attempts": 1}  # fmt: skip

    monkeypatch.setattr(draft, "build_post", build_post)

    def attach(post, facts, progress):
        seen["media_facts"] = [fact["key"] for fact in facts]
        post["media_path"] = str(tmp_path / "card.png")
        Path(post["media_path"]).write_bytes(b"png")

    monkeypatch.setattr(jobs, "_attach_media", attach)

    class Bot:
        def __init__(self):
            self.calls = []

        def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
            self.calls.append(("sendMessage", text))
            return {"ok": True, "result": {"message_id": 1}}

        def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
            self.calls.append(("editMessageText", text))
            return {"ok": True}

        def send_chat_action(self, chat_id, action):
            return {"ok": True}

        def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
            self.calls.append(("sendMedia", str(path)))
            return {"ok": True, "result": {"message_id": 2}}

    bot = Bot()
    assert jobs.draft_job(bot, state_path, facts_path, chat_id=495039871, out=lambda _line: None)
    assert seen["fact"] is topic and seen["media_facts"] == ["pr:5794", "pr:6285", "pr:6290"], "событие темы — в фактах для картинки"
    record = next(iter(st.load_state(state_path)["posts"].values()))
    assert record["feed_studio"]["topics"] == ["nav"] and record["feed_studio"]["media"] == record["media_path"]
    progress = [call[1] for call in bot.calls if call[0] in ("sendMessage", "editMessageText")][-1]
    assert "Тема — PR #6290 (сюжет движка «nav»)" in progress


def test_when_the_second_story_was_already_told_the_diary_takes_the_third_not_the_strongest():
    """Сильнейший дневник берёт, только когда заняты и второй, и третий.

    У черновика дневника в журнале слота лишь слабый штраф (множитель 0,895): возьми дневник сильнейшую тему,
    слот сюжета в 07:00Z предложил бы Шифу второй черновик о том же.
    """
    third = {"key": "pr:6166", "topics": ["bridge"], "channel": "robbox", "title": "Карточка «кто перед роботом»"}
    facts = FACTS + [pr(6166, "feat(bridge): карточка показывает, кто перед роботом")]
    second_told = {"covered": {"pr:6290": {}}}
    picked = draft.pick_topic(facts, second_told, leads=LEADS + [third])
    assert picked["key"] == "pr:6166" and picked["story_topics"] == ["bridge"]
    both_told = {"covered": {"pr:6290": {}}, "posts": {"p1": {"status": "proposed", "fact_keys": ["pr:6166"]}}}
    assert draft.pick_topic(facts, both_told, leads=LEADS + [third])["key"] == "pr:6285", "заняты оба — тогда сильнейший"
    assert draft.pick_topic(facts, {}, leads=LEADS + [third])["key"] == "pr:6290", "второй свободен — берём второй"


def test_the_diary_asks_the_engine_for_three_stories(monkeypatch):
    asked = []

    def story_leads(count=2):
        asked.append(count)
        return []

    monkeypatch.setattr(feed_reel, "story_leads", story_leads)
    assert draft.pick_topic(FACTS, {})["key"] == "pr:5794", "движок молчит — выбор по фактам"
    assert asked == [draft.LEADS_ASKED] == [3]

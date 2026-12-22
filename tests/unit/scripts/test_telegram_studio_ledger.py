"""Журнал различает личную доставку, кнопку, неудачу Telegram и публикацию."""

import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_post as publisher  # noqa: E402
import channel_studio as studio  # noqa: E402
import studio_digest_post as digest_post  # noqa: E402
import studio_feed_ledger as ledger  # noqa: E402
import studio_state  # noqa: E402

POSTED_AT = datetime(2026, 12, 22, 10, tzinfo=timezone.utc)


def draft(tmp_path):
    video = tmp_path / "run-first" / "story.mp4"
    video.parent.mkdir()
    video.write_bytes(b"\x00" * 2048)
    board = {
        "id": "robbox-story-2026-12-22",
        "kind": "story",
        "channel": "robbox",
        "topics": ["dialog"],
        "clips": ["guest"],
        "caption": "<b>Новая экскурсия</b>\n\nРобот поворачивается к гостям.\n\n#роббокс #дневник",
    }
    return digest_post.build_post(board, video)


class FakeBot:
    def __init__(self, result):
        self.result = result

    def send_media(self, chat_id, path, caption, keyboard):
        assert chat_id == studio.SHIFU_CHAT_ID
        assert path.exists() and keyboard
        return self.result


def test_queue_receipt_counts_only_after_telegram_ack(tmp_path, monkeypatch):
    post = draft(tmp_path)
    queue = tmp_path / "queue"
    state_path = tmp_path / "state.json"
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(queue))
    studio.register_post(state_path, post)
    assert ledger.snapshot(queue, state_path, "robbox") == []
    assert not studio.send_post(FakeBot({"ok": False}), post, studio.SHIFU_CHAT_ID)
    assert ledger.snapshot(queue, state_path, "robbox") == []
    sent = studio.send_post(FakeBot({"ok": True, "result": {"message_id": 40}}), post, studio.SHIFU_CHAT_ID)
    assert sent == 40
    studio.register_post(state_path, post)
    entries = ledger.snapshot(queue, state_path, "robbox")
    assert len(entries) == 1 and entries[0]["status"] == "delivered"
    assert "message_id" not in entries[0]  # личное сообщение не является квитанцией канала
    with studio_state.state_transaction(state_path) as state:
        response = studio.apply_post_action(state, post["id"], studio.ACTION_PUBLISH)
        assert "в очереди" in response
        queued = Path(state["posts"][post["id"]]["queue_file"])
    assert ledger.snapshot(queue, state_path, "robbox") == []
    parsed = lib.parse_post(queued)
    assert publisher.publish_post(parsed, REPO, POSTED_AT, None, dry_run=True)
    assert ledger.snapshot(queue, state_path, "robbox") == []

    def fail(*_args):
        return {"ok": False, "description": "не приняли"}

    assert not publisher.publish_post(parsed, REPO, POSTED_AT, fail, dry_run=False)
    assert ledger.snapshot(queue, state_path, "robbox") == []

    def accept(*_args):
        return {"ok": True, "message_id": 701}

    assert publisher.publish_post(parsed, REPO, POSTED_AT, accept, dry_run=False)
    first = ledger.snapshot(queue, state_path, "robbox")
    assert first == [{
        "board": "robbox-story-2026-12-22", "kind": "story", "channel": "robbox",
        "topics": ["dialog"], "clips": ["guest"], "status": "published",
        "at": POSTED_AT.isoformat(), "message_id": 701,
    }]
    assert ledger.snapshot(queue, state_path, "robbox") == first
    assert ledger.snapshot(queue, state_path, "another-channel") == []


def test_rejection_and_media_replacement_do_not_count_the_original(tmp_path):
    post = draft(tmp_path)
    queue = tmp_path / "queue"
    state_path = tmp_path / "state.json"
    studio.send_post(FakeBot({"ok": True, "result": {"message_id": 41}}), post, studio.SHIFU_CHAT_ID)
    studio.register_post(state_path, post)
    with studio_state.state_transaction(state_path) as state:
        studio.apply_post_action(state, post["id"], studio.ACTION_REJECT)
    assert ledger.snapshot(queue, state_path, "robbox") == []
    different_video = tmp_path / "other.mp4"
    different_video.write_bytes(b"\x00" * 2048)
    changed = dict(post, media_path=str(different_video))
    queued = studio.queue_post(changed, queue, POSTED_AT)
    assert not lib.parse_post(queued).feed_studio
    lib.set_front_matter(queued, status="posted", posted_at=POSTED_AT.isoformat(), message_id=702)
    assert ledger.snapshot(queue, state_path, "robbox") == []


def test_later_board_with_same_id_cannot_replace_the_queued_clip(tmp_path):
    post = draft(tmp_path)
    queue = tmp_path / "queue"
    state_path = tmp_path / "state.json"
    queued = studio.queue_post(post, queue, POSTED_AT)
    later = dict(post, media_path=str(tmp_path / "run-second" / "story.mp4"))
    later["feed_studio"] = dict(post["feed_studio"], media=later["media_path"], clips=["another"])
    studio.register_post(state_path, post)
    studio.register_post(state_path, later)
    lib.set_front_matter(queued, status="posted", posted_at=POSTED_AT.isoformat(), message_id=703)
    assert ledger.snapshot(queue, state_path, "robbox")[0]["clips"] == ["guest"]
    assert json.loads(lib.parse_post(queued).feed_studio)["media"] == post["media_path"]


def test_slot_ledger_counts_posts_waiting_for_a_slot(tmp_path, capsys):
    """Слот сюжета/дайджеста видит то же, что дневник: тема и клип одобренного поста, ждущего выхода, заняты.

    22.12: сюжет собирается в 07:00Z, а одобренный пост о мостике со своим клипом выходит в 10:00Z того же дня.
    """
    post = draft(tmp_path)
    queue = tmp_path / "queue"
    state_path = tmp_path / "state.json"
    studio.queue_post(post, queue, POSTED_AT)
    profile = tmp_path / "profile.json"
    profile.write_text(json.dumps({"id": "robbox"}), encoding="utf-8")
    out = tmp_path / "ledger.json"
    args = ["--queue", str(queue), "--state", str(state_path), "--profile", str(profile), "--out", str(out)]
    assert ledger.main(args) == 0
    entries = json.loads(out.read_text(encoding="utf-8"))["entries"]
    assert [(entry["status"], entry["kind"], entry["topics"], entry["clips"]) for entry in entries] == [
        ("published", "story", ["dialog"], ["guest"])
    ]
    assert "подтверждено в канале 0, ждут слота 1, частных черновиков 0" in capsys.readouterr().out
    assert ledger.snapshot(queue, state_path, "robbox") == [], "журнал движка: ожидание слота — ещё не публикация"
    profile.write_text(json.dumps({"id": "another-channel"}), encoding="utf-8")
    assert ledger.main(args) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["entries"] == []


def test_open_draft_keeps_its_topic_and_clips_taken_until_a_decision(tmp_path):
    """22.12: черновик сюжета вт ждал ответа, а сухой прогон чт выбрал тот же сюжет — второй черновик-копия."""
    post = draft(tmp_path)
    queue = tmp_path / "queue"
    state_path = tmp_path / "state.json"
    now = datetime(2026, 12, 24, 7, tzinfo=timezone.utc)
    assert ledger.open_entries(state_path, "robbox", now) == [], "нет состояния — нет открытых черновиков"
    studio.send_post(FakeBot({"ok": True, "result": {"message_id": 42}}), post, studio.SHIFU_CHAT_ID)
    studio.register_post(state_path, post)
    [entry] = ledger.open_entries(state_path, "robbox", now)
    assert entry["status"] == "published" and entry["open"] is True
    assert entry["topics"] == ["dialog"] and entry["clips"] == ["guest"]
    assert entry["at"] < now.isoformat(), "чуть раньше «сейчас»: иначе движок не учтёт запись"
    assert ledger.snapshot(queue, state_path, "robbox")[0]["status"] == "delivered", "журнал движка не меняется"
    assert ledger.open_entries(state_path, "another-channel", now) == []
    with studio_state.state_transaction(state_path) as state:
        studio.apply_post_action(state, post["id"], studio.ACTION_REJECT)
    assert ledger.open_entries(state_path, "robbox", now) == [], "отклонён — тема свободна"


def test_expired_draft_frees_its_topic_for_the_next_slot(tmp_path):
    post = draft(tmp_path)
    state_path = tmp_path / "state.json"
    studio.send_post(FakeBot({"ok": True, "result": {"message_id": 43}}), post, studio.SHIFU_CHAT_ID)
    studio.register_post(state_path, post)
    now = datetime(2026, 12, 24, 7, tzinfo=timezone.utc)
    assert len(ledger.open_entries(state_path, "robbox", now)) == 1
    with studio_state.state_transaction(state_path) as state:
        state["posts"][post["id"]]["status"] = "expired"
    assert ledger.open_entries(state_path, "robbox", now) == [], "черновик протух — хороший сюжет может вернуться"


def test_slot_ledger_file_holds_open_drafts_next_to_approved_posts(tmp_path, capsys):
    post = draft(tmp_path)
    queue = tmp_path / "queue"
    queue.mkdir()
    state_path = tmp_path / "state.json"
    studio.send_post(FakeBot({"ok": True, "result": {"message_id": 44}}), post, studio.SHIFU_CHAT_ID)
    studio.register_post(state_path, post)
    profile = tmp_path / "profile.json"
    profile.write_text(json.dumps({"id": "robbox"}), encoding="utf-8")
    out = tmp_path / "ledger.json"
    args = ["--queue", str(queue), "--state", str(state_path), "--profile", str(profile), "--out", str(out)]
    assert ledger.main(args) == 0
    entries = json.loads(out.read_text(encoding="utf-8"))["entries"]
    marks = [(entry["status"], entry.get("open", False)) for entry in entries]
    assert marks == [("delivered", False), ("published", True)]
    assert "из них ждут решения 1" in capsys.readouterr().out

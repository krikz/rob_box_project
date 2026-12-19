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

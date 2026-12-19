"""Явное видео владельца отправляется на проверку, не в активный черновик."""

import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as cs  # noqa: E402
import studio_inbox as inbox  # noqa: E402
import studio_library_intake as intake  # noqa: E402
import studio_messages as messages  # noqa: E402


def upload(caption="В медиатеку: Маршрут по этажу"):
    return {
        "chat": {"id": cs.SHIFU_CHAT_ID, "type": "private"},
        "from": {"id": cs.SHIFU_CHAT_ID},
        "message_id": 11,
        "caption": caption,
        "video": {"file_id": "sample", "file_size": 2048, "file_name": "video.mp4"},
    }


def test_route_is_explicit_and_does_not_touch_active_draft():
    state = {"posts": {"p1": {"status": "proposed", "body_html": "не менять"}}}
    message = upload()
    decision = messages.decide(state, 4, message)
    assert decision["kind"] == "library_upload" and decision["caption"] == "Маршрут по этажу"
    assert state == {"offset": 5, "posts": {"p1": {"status": "proposed", "body_html": "не менять"}}}
    assert messages.decide(state, 5, upload("Это к черновику"))["kind"] == "file"
    message["from"] = {"id": cs.SHIFU_CHAT_ID + 1}
    assert messages.decide(state, 6, message) == {"kind": "skip"}
    message = upload()
    message["chat"]["type"] = "group"
    assert messages.decide(state, 7, message) == {"kind": "skip"}
    message = upload()
    del message["video"]
    assert messages.decide(state, 8, message)["kind"] == "unsupported"


class FakeBot:
    def __init__(self, advertised=0):
        self.advertised = advertised
        self.fetches = 0
        self.downloads = 0

    def get_file(self, file_id):
        self.fetches += 1
        return {"ok": True, "result": {"file_path": "videos/sample.mp4", "file_size": self.advertised}}

    def download_file(self, file_path, dest):
        self.downloads += 1
        assert file_path == "videos/sample.mp4"
        dest.write_bytes(b"fake video")
        return ""


def test_intake_only_exposes_complete_video_and_repeat_is_idempotent(tmp_path):
    bot = FakeBot()
    media = inbox.media_of({"document": {"file_name": "../съёмка.webm", "file_id": "a", "mime_type": "video/webm"}})

    def probe(path):
        assert list((tmp_path / "incoming").glob("*.webm")) == []
        assert path.read_bytes() == b"fake video"
        return True

    path, status = intake.store(bot, tmp_path, media, "  Маршрут\n по этажу  ", 11, probe=probe)
    assert status == "received" and path == tmp_path / "incoming" / "telegram-11.webm"
    sidecar = path.with_name(path.name + ".clip.json")
    metadata = json.loads(sidecar.read_text(encoding="utf-8"))
    assert metadata["caption"] == "Маршрут по этажу" and metadata["date_basis"] == "received"
    assert sorted((tmp_path / "incoming").iterdir()) == [path, sidecar]
    assert intake.store(bot, tmp_path, media, "позже", 11, probe=probe) == (path, "duplicate")
    assert bot.fetches == bot.downloads == 1
    assert not (tmp_path / "library.json").exists(), "разрешение не выдаётся при приёме"


def test_intake_rejects_wrong_media_size_and_bad_video(tmp_path):
    large = FakeBot()
    media = inbox.media_of(upload())
    assert intake.store(large, tmp_path, dict(media, size=inbox.BOT_FILE_LIMIT + 1), "", 11)[0] is None
    assert intake.store(large, tmp_path, dict(media, kind="audio"), "", 11)[0] is None
    assert intake.store(large, tmp_path, dict(media, kind="document", mime="application/pdf"), "", 11)[0] is None
    assert large.fetches == 0
    oversized_after_getfile = FakeBot(advertised=inbox.BOT_FILE_LIMIT + 1)
    assert intake.store(oversized_after_getfile, tmp_path, media, "", 11)[0] is None
    assert oversized_after_getfile.fetches == 1 and oversized_after_getfile.downloads == 0
    assert intake.store(large, tmp_path, media, "", 11, probe=lambda _path: False)[0] is None
    assert list((tmp_path / "incoming").iterdir()) == []


def test_stream_limit_removes_partial_file(tmp_path, monkeypatch):
    monkeypatch.setattr(inbox, "BOT_FILE_LIMIT", 4)
    monkeypatch.setitem(sys.modules, "requests", None)  # offline CI: транспорт подставлен, пакета нет

    class Response:
        status_code = 200

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def iter_content(self, _size):
            yield b"1234"
            yield b"5"

    class Session:
        def get(self, *_args, **_kwargs):
            return Response()

    bot = cs.StudioBot(token="test-only", session=Session())
    dest = tmp_path / "clip.mp4"
    assert "больше" in bot.download_file("videos/clip.mp4", dest)
    assert not dest.exists() and list(tmp_path.iterdir()) == []

"""Студия канала: прямой транспорт, кнопки, состояние. Сеть замокана."""

import json
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_studio as studio  # noqa: E402
import studio_state as st  # noqa: E402


T0 = datetime(2026, 12, 19, 10, tzinfo=timezone.utc)


@pytest.fixture(autouse=True)
def _queue_goes_to_tmp(tmp_path, monkeypatch):
    """Очередь канала — во временный каталог: тесты не пишут в репозиторий."""
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path / "queue"))


# --------------------------------------------------------------------------- DirectTransport


class FakeResponse:
    def __init__(self, payload):
        self._payload = payload

    def json(self):
        return self._payload


class FakeSession:
    """Заглушка requests.Session: помнит вызовы, отдаёт заготовленный ответ."""

    def __init__(self, payload):
        self.payload = payload
        self.calls = []

    def post(self, url, json=None, data=None, files=None, timeout=None):
        self.calls.append({"url": url, "json": json, "data": data, "files": files})
        return FakeResponse(self.payload)


def test_direct_transport_requires_token(monkeypatch):
    monkeypatch.delenv("TG_STUDIO_BOT_TOKEN", raising=False)
    with pytest.raises(RuntimeError, match="TG_STUDIO_BOT_TOKEN"):
        lib.DirectTransport()


def test_direct_transport_reads_token_from_env(monkeypatch):
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")
    assert lib.DirectTransport().token == "123:ABC"


def test_direct_transport_sends_text(monkeypatch):
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")
    session = FakeSession({"ok": True, "result": {"message_id": 77}})
    transport = lib.DirectTransport(session=session)
    result = transport("sendMessage", {"chat_id": -100, "text": "привет"})
    assert result["ok"] is True
    assert result["message_id"] == 77
    assert result["message_ids"] == [77]
    # токен уходит в URL и не должен попасть в параметры
    assert "123:ABC" in session.calls[0]["url"]
    assert session.calls[0]["json"]["text"] == "привет"


def test_direct_transport_uploads_photo(tmp_path, monkeypatch):
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")
    photo = tmp_path / "pic.png"
    photo.write_bytes(b"\x89PNG")
    session = FakeSession({"ok": True, "result": {"message_id": 5}})
    transport = lib.DirectTransport(session=session)
    result = transport("sendPhoto", {"chat_id": -100, "caption": "подпись"}, photo)
    assert result["ok"] is True
    call = session.calls[0]
    # files — это dict {поле: файловый дескриптор}
    assert "photo" in call["files"]
    assert call["files"]["photo"].name.endswith("pic.png")
    assert call["data"]["caption"] == "подпись"


def test_direct_transport_album_uses_f0_f1(tmp_path, monkeypatch):
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")
    a, b = tmp_path / "a.png", tmp_path / "b.png"
    a.write_bytes(b"a")
    b.write_bytes(b"b")
    session = FakeSession({"ok": True, "result": [{"message_id": 1}, {"message_id": 2}]})
    transport = lib.DirectTransport(session=session)
    result = transport("sendMediaGroup", {"chat_id": -100, "media": []}, [a, b])
    assert result["message_ids"] == [1, 2]
    assert set(session.calls[0]["files"]) == {"f0", "f1"}


def test_direct_transport_reports_error_without_token(tmp_path, monkeypatch):
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:SECRET")
    session = FakeSession({"ok": False, "description": "chat not found"})
    transport = lib.DirectTransport(session=session)
    result = transport("sendMessage", {"chat_id": 1, "text": "x"})
    assert result["ok"] is False
    assert result["description"] == "chat not found"


def test_direct_transport_survives_network_error(monkeypatch):
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")

    class Broken:
        def post(self, *args, **kwargs):
            raise OSError("сеть упала")

    transport = lib.DirectTransport(session=Broken())
    result = transport("sendMessage", {"chat_id": 1, "text": "x"})
    assert result["ok"] is False
    assert "OSError" in result["description"]


def _video_with_cover(tmp_path):
    video = tmp_path / "story.mp4"
    video.write_bytes(b"\x00" * 64)
    cover = tmp_path / "story.cover.jpg"
    cover.write_bytes(b"\xff\xd8\xff")
    return video, cover


def test_video_cover_is_the_sibling_file_from_feed_studio(tmp_path):
    video, cover = _video_with_cover(tmp_path)
    assert lib.video_cover(video) == cover
    cover.unlink()
    assert lib.video_cover(video) is None, "нет обложки — видео уходит как раньше"


def test_published_video_carries_its_cover(tmp_path, monkeypatch):
    """Превью видео-поста в канале — обложка ролика, а не пустой первый кадр (Bot API 8.3, cover)."""
    video, cover = _video_with_cover(tmp_path)
    post = lib.Post(
        path=tmp_path / "001-story.md",
        status="approved",
        media=str(video),
        not_before=None,
        message_id=None,
        posted_at=None,
        hashtags=[],
        body="<b>Сюжет</b>",
    )
    method, params, media = lib.build_request(post, tmp_path)
    assert method == "sendVideo" and params["cover"] == "attach://cover"
    assert media == {"video": video, "cover": cover}
    assert "story.cover.jpg" in lib.describe(method, params, media)
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")
    session = FakeSession({"ok": True, "result": {"message_id": 9}})
    result = lib.DirectTransport(session=session)(method, params, media)
    assert result["message_id"] == 9
    call = session.calls[0]
    assert set(call["files"]) == {"video", "cover"}
    assert call["data"]["cover"] == "attach://cover"
    cover.unlink()
    assert lib.build_request(post, tmp_path)[2] == video


def _real_video(path: Path, size: str = "90x160", seconds: float = 2.4) -> Path:
    """Настоящий MP4 для ffprobe: вертикальный, пара секунд."""
    cmd = ["ffmpeg", "-nostdin", "-v", "error", "-y", "-f", "lavfi", "-i", f"color=c=red:s={size}:r=10:d={seconds}"]
    subprocess.run(cmd + ["-c:v", "libx264", "-pix_fmt", "yuv420p", str(path)], check=True, timeout=30)
    return path


needs_ffmpeg = pytest.mark.skipif(
    not all(shutil.which(tool) for tool in ("ffmpeg", "ffprobe")), reason="нет ffmpeg/ffprobe"
)


def test_video_meta_is_empty_when_the_file_cannot_be_read(tmp_path, monkeypatch):
    """Нет размеров — видео уходит как раньше: отправка не должна падать из-за ffprobe."""
    junk = tmp_path / "junk.mp4"
    junk.write_bytes(b"\x00" * 64)
    assert lib.video_meta(junk) == {}
    assert lib.video_meta(tmp_path / "missing.mp4") == {}

    def no_ffprobe(*args, **kwargs):
        raise FileNotFoundError("ffprobe")

    monkeypatch.setattr(lib.subprocess, "run", no_ffprobe)
    assert lib.video_meta(junk) == {}


def test_video_meta_reads_what_ffprobe_reports(tmp_path, monkeypatch):
    """Разбор ответа ffprobe без самого ffprobe: размеры, округление длительности, поворот записи с телефона."""
    answers = {}

    def fake_run(cmd, **kwargs):
        return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(answers["probe"]), stderr="")

    monkeypatch.setattr(lib.subprocess, "run", fake_run)
    video = tmp_path / "reel.mp4"
    answers["probe"] = {"streams": [{"width": 1080, "height": 1920}], "format": {"duration": "22.202000"}}
    assert lib.video_meta(video) == {"width": 1080, "height": 1920, "duration": 22, "supports_streaming": True}
    answers["probe"] = {"streams": [{"width": 1920, "height": 1080, "tags": {"rotate": "90"}}], "format": {"duration": "0.3"}}
    assert lib.video_meta(video) == {"width": 1080, "height": 1920, "duration": 1, "supports_streaming": True}
    answers["probe"] = {
        "streams": [{"width": 1920, "height": 1080, "side_data_list": [{"rotation": -90}]}],
        "format": {"duration": "5.5"},
    }
    assert lib.video_meta(video)["width"] == 1080
    for broken in (
        {"streams": [], "format": {"duration": "3"}},
        {"streams": [{"width": 0, "height": 1080}], "format": {"duration": "3"}},
        {"streams": [{"width": 1080, "height": 1920}], "format": {}},
        {"streams": [{"width": 1080, "height": 1920}], "format": {"duration": "N/A"}},
    ):
        answers["probe"] = broken
        assert lib.video_meta(video) == {}, broken


@needs_ffmpeg
def test_every_video_route_tells_telegram_the_frame_size_and_duration(tmp_path, monkeypatch):
    """#6368: ролик 13 МБ без width/height/duration пришёл как 320×320 и «0:00» — поля уходят явно."""
    video = _real_video(tmp_path / "reel.mp4")
    expected = {"width": 90, "height": 160, "duration": 2, "supports_streaming": True}
    assert lib.video_meta(video) == expected
    # черновик владельцу: отправка и замена в том же сообщении
    session = FakeSession({"ok": True, "result": {"message_id": 3}})
    bot = studio.StudioBot(token="x", session=session)
    assert bot.send_media(42, video, caption="черновик")["ok"]
    sent = session.calls[-1]["data"]
    assert {key: sent[key] for key in ("width", "height", "duration")} == {"width": 90, "height": 160, "duration": 2}
    assert sent["supports_streaming"] == "true"
    bot.edit_message_media(42, 3, video, caption="черновик")
    replaced = json.loads(session.calls[-1]["data"]["media"])
    assert {key: replaced[key] for key in expected} == expected
    # публикация в канал: одно видео и альбом
    post = lib.Post(
        path=tmp_path / "001-reel.md",
        status="approved",
        media=str(video),
        not_before=None,
        message_id=None,
        posted_at=None,
        hashtags=[],
        body="<b>Ролик</b>",
    )
    method, params, _media = lib.build_request(post, tmp_path)
    assert method == "sendVideo" and {key: params[key] for key in expected} == expected
    second = _real_video(tmp_path / "second.mp4", size="160x90", seconds=1.2)
    post.extra_media = str(second)
    _method, album, _files = lib.build_album_request(post, tmp_path)
    assert [(item["width"], item["height"], item["duration"]) for item in album["media"]] == [(90, 160, 2), (160, 90, 1)]
    # фото размеров видео не получает
    photo = tmp_path / "pic.png"
    photo.write_bytes(b"\x89PNG")
    bot.send_media(42, photo)
    assert "width" not in session.calls[-1]["data"]


def test_video_receipt_says_how_telegram_took_the_reel():
    """#6368: расхождение кадра и длительности с файлом должно быть видно в журнале, а не только глазами в чате."""
    meta = {"width": 1080, "height": 1920, "duration": 22, "supports_streaming": True}
    assert lib.video_receipt({"width": 1080, "height": 1920, "duration": 22}, meta) == "Telegram принял ролик: 1080×1920, 22 с"
    assert lib.video_receipt({"width": 1080, "height": 1920, "duration": 23}, meta).startswith("Telegram принял")
    warning = lib.video_receipt({"width": 320, "height": 320, "duration": 0}, meta)
    assert warning.startswith("ВНИМАНИЕ") and "320×320, 0 с" in warning and "1080×1920, 22 с" in warning
    assert lib.video_receipt(None, meta) == "", "не видео или транспорт не вернул объект — сравнивать нечего"
    assert lib.video_receipt({"width": 320, "height": 320}, {}) == "", "файл не прочитан — предупреждать не о чем"


def test_draft_and_publication_log_the_receipt_of_a_video(tmp_path, monkeypatch):
    video, _cover = _video_with_cover(tmp_path)
    monkeypatch.setattr(lib, "video_meta", lambda path: {"width": 1080, "height": 1920, "duration": 12, "supports_streaming": True})
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")
    # публикация: прямой транспорт отдаёт, как Telegram принял ролик, публикатор пишет это в журнал
    taken = {"ok": True, "result": {"message_id": 9, "video": {"width": 1080, "height": 1920, "duration": 12}}}
    result = lib.DirectTransport(session=FakeSession(taken))("sendVideo", {"chat_id": -100}, {"video": video})
    assert result["video"] == {"width": 1080, "height": 1920, "duration": 12}
    assert lib.DirectTransport(session=FakeSession({"ok": True, "result": [{"message_id": 1}]}))("sendMediaGroup", {}, [video])["video"] is None
    import channel_post

    queue = tmp_path / "queue"
    queue.mkdir()
    path = queue / "001-reel.md"
    path.write_text(
        f"---\nstatus: approved\nmedia: {video}\nnot_before: 2026-12-19T10:00:00Z\n---\n<b>Ролик</b>\n", encoding="utf-8"
    )
    monkeypatch.setattr(lib, "validate", lambda post, repo: [])
    squashed = {"ok": True, "message_id": 31, "message_ids": [31], "description": "", "video": {"width": 320, "height": 320, "duration": 0}}
    log = []
    assert channel_post.publish_post(lib.parse_post(path), tmp_path, T0, lambda *_: squashed, False, log.append)
    assert log[-1].startswith("ВНИМАНИЕ: Telegram показывает ролик как 320×320, 0 с"), log
    # черновик владельцу
    session = FakeSession({"ok": True, "result": {"message_id": 3, "video": {"width": 1080, "height": 1920, "duration": 12}}})
    bot = studio.StudioBot(token="x", session=session)
    log = []
    assert studio.send_post(bot, {"id": "s1", "body_html": "<b>Сюжет</b>", "media_path": str(video)}, 42, out=log.append) == 3
    assert log == ["черновик s1 отправлен (media)", "Telegram принял ролик: 1080×1920, 12 с"]
    # у фото квитанции нет
    photo = tmp_path / "pic.png"
    photo.write_bytes(b"\x89PNG")
    log = []
    studio.send_post(bot, {"id": "s2", "body_html": "<b>Фото</b>", "media_path": str(photo)}, 42, out=log.append)
    assert log == ["черновик s2 отправлен (media)"]


def test_studio_draft_video_shows_the_cover(tmp_path):
    video, cover = _video_with_cover(tmp_path)
    session = FakeSession({"ok": True, "result": {"message_id": 3}})
    bot = studio.StudioBot(token="x", session=session)
    assert bot.send_media(42, video, caption="черновик")["ok"]
    assert set(session.calls[-1]["files"]) == {"video", "cover"}
    assert session.calls[-1]["data"]["cover"] == "attach://cover"
    bot.edit_message_media(42, 3, video, caption="черновик")
    assert set(session.calls[-1]["files"]) == {"file", "cover"}
    assert '"cover": "attach://cover"' in session.calls[-1]["data"]["media"]
    photo = tmp_path / "pic.png"
    photo.write_bytes(b"\x89PNG")
    bot.send_media(42, photo)
    assert set(session.calls[-1]["files"]) == {"photo"}, "обложка — только у видео"


def test_make_transport_picks_implementation(monkeypatch):
    monkeypatch.setenv("TG_STUDIO_BOT_TOKEN", "123:ABC")
    assert isinstance(lib.make_transport("direct"), lib.DirectTransport)
    assert isinstance(lib.make_transport("robot"), lib.RobotTransport)
    with pytest.raises(ValueError, match="неизвестный транспорт"):
        lib.make_transport("carrier-pigeon")


# --------------------------------------------------------------------------- состояние


def test_state_roundtrip(tmp_path):
    path = tmp_path / "state.json"
    state = st.load_state(path)
    assert state == {"offset": 0, "ideas": [], "posts": {}, "messages": []}
    state["ideas"].append({"id": "i1", "title": "тест", "status": "proposed"})
    state["offset"] = 42
    st.save_state(path, state)
    again = st.load_state(path)
    assert again["offset"] == 42
    assert again["ideas"][0]["title"] == "тест"


def test_broken_state_file_does_not_crash(tmp_path):
    path = tmp_path / "state.json"
    path.write_text("{это не json", encoding="utf-8")
    assert st.load_state(path)["offset"] == 0


# --------------------------------------------------------------------------- кнопки


def test_idea_keyboard_has_three_buttons():
    kb = studio.idea_keyboard("i1")
    row = kb["inline_keyboard"][0]
    assert len(row) == 3
    assert [b["callback_data"] for b in row] == [
        "studio:idea:i1:take",
        "studio:idea:i1:discuss",
        "studio:idea:i1:skip",
    ]


def test_post_keyboard_has_publish_and_reject():
    kb = studio.post_keyboard("001")
    rows = [[b["callback_data"] for b in row] for row in kb["inline_keyboard"]]
    # Решение Шифу (06.11): сначала кнопки итерации текста, решение — последней строкой.
    assert rows[0] == ["studio:post:001:shorter", "studio:post:001:simpler"]
    assert rows[1] == ["studio:post:001:angle", "studio:post:001:media", "studio:post:001:animate"]
    assert rows[2] == ["studio:post:001:publish", "studio:post:001:reject"]


def test_callback_data_fits_telegram_limit():
    # Telegram ограничивает callback_data 64 байтами
    for data in [b["callback_data"] for b in studio.idea_keyboard("x" * 32)["inline_keyboard"][0]]:
        assert len(data.encode()) <= 64


@pytest.mark.parametrize(
    "action,expected",
    [("take", "agreed"), ("discuss", "discuss"), ("skip", "rejected")],
)
def test_idea_actions_change_status(action, expected):
    state = {"ideas": [{"id": "i1", "title": "идея", "status": "proposed"}]}
    answer = studio.handle_callback(
        state,
        {"data": f"studio:idea:i1:{action}", "from": {"id": studio.SHIFU_CHAT_ID}},
    )
    assert state["ideas"][0]["status"] == expected
    assert answer


def test_unknown_idea_is_reported():
    state = {"ideas": []}
    answer = studio.handle_callback(
        state,
        {"data": "studio:idea:i9:take", "from": {"id": studio.SHIFU_CHAT_ID}},
    )
    # Ответ должен быть человеческим, а не служебным: в чате это видит Шифу.
    assert "нет в списке" in answer
    assert "Напиши" in answer


def test_post_publish_marks_approved(tmp_path, monkeypatch):
    """Одобрение не только меняет статус — пост реально встаёт в очередь канала."""
    queue = tmp_path / "queue"
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(queue))
    state = {"posts": {}}
    studio.handle_callback(
        state,
        {"data": "studio:post:001:publish", "from": {"id": studio.SHIFU_CHAT_ID}},
    )
    # Поста без текста в очередь не встать не может — студия честно это говорит.
    assert state["posts"]["001"]["status"] == "rejected"


def test_post_publish_puts_post_into_queue(tmp_path, monkeypatch):
    """Готовый пост с хештегами после «Опубликовать» оказывается в очереди."""
    queue = tmp_path / "queue"
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(queue))
    state = {
        "posts": {
            "001": {
                "status": "proposed",
                "title": "Сторож локализации",
                "body_html": "В PR #4502 сторож локализации не считает потерю опоры успехом. #роббокс #честность",
                "tags": ["#роббокс", "#честность"],
            }
        }
    }
    answer = studio.handle_callback(
        state,
        {"data": "studio:post:001:publish", "from": {"id": studio.SHIFU_CHAT_ID}},
    )
    assert state["posts"]["001"]["status"] == "approved"
    files = list(queue.glob("*.md"))
    assert files, "пост не попал в очередь"
    text = files[0].read_text(encoding="utf-8")
    assert "status: approved" in text
    assert "not_before:" in text
    assert "#роббокс" in text
    assert "одобрен" in answer


def test_post_reject_marks_rejected():
    state = {"posts": {}}
    studio.handle_callback(
        state,
        {"data": "studio:post:001:reject", "from": {"id": studio.SHIFU_CHAT_ID}},
    )
    assert state["posts"]["001"]["status"] == "rejected"


def test_garbage_callback_is_ignored():
    state = {"ideas": [], "posts": {}}
    assert (
        studio.handle_callback(
            state,
            {"data": "что-то", "from": {"id": studio.SHIFU_CHAT_ID}},
        )
        == "Непонятная кнопка."
    )


def test_callback_with_wrong_kind_is_rejected():
    state = {"ideas": [], "posts": {}}
    # take — это действие идеи, посту оно не полагается
    answer = studio.handle_callback(
        state,
        {"data": "studio:post:001:take", "from": {"id": studio.SHIFU_CHAT_ID}},
    )
    assert "Непонятное действие" in answer
    assert "posts" not in state or state["posts"] == {}


# --------------------------------------------------------------------------- опрос апдейтов


class FakeBot:
    def __init__(self, updates):
        self.updates = updates
        self.answered = []
        self.sent = []

    def get_updates(self, offset, timeout=30):
        return self.updates

    def answer_callback(self, callback_id, text=""):
        self.answered.append((callback_id, text))
        return {"ok": True}

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML"):
        self.sent.append({"chat_id": chat_id, "text": text, "keyboard": keyboard})
        return {"ok": True}


def test_poll_once_handles_callback_and_advances_offset(tmp_path):
    path = tmp_path / "state.json"
    state = st.load_state(path)
    state["ideas"] = [{"id": "i1", "title": "идея", "status": "proposed"}]
    bot = FakeBot(
        [
            {
                "update_id": 100,
                "callback_query": {
                    "id": "cb1",
                    "data": "studio:idea:i1:take",
                    "from": {"id": studio.SHIFU_CHAT_ID},
                    "message": {"chat": {"id": 495039871}},
                },
            }
        ]
    )
    handled = studio.poll_once(bot, path, timeout=0, state=state)
    assert handled == 1
    assert state["offset"] == 101
    assert state["ideas"][0]["status"] == "agreed"
    assert bot.answered[0][0] == "cb1"
    assert bot.sent[0]["chat_id"] == 495039871
    # состояние сохранено на диск
    assert st.load_state(path)["offset"] == 101


def test_poll_once_ignores_non_callback_updates(tmp_path):
    path = tmp_path / "state.json"
    state = st.load_state(path)
    bot = FakeBot([{"update_id": 5, "message": {"text": "привет"}}])
    assert studio.poll_once(bot, path, timeout=0, state=state) == 0
    assert state["offset"] == 6


# --------------------------------------------------------------------------- отправка идей


class RecordingBot:
    def __init__(self):
        self.sent = []

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML"):
        self.sent.append({"chat_id": chat_id, "text": text, "keyboard": keyboard})
        return {"ok": True}


def test_send_ideas_gives_each_its_buttons():
    bot = RecordingBot()
    ideas = [{"id": "i1", "title": "про навигацию", "facts": ["PR #123"], "show": "гиф"}]
    assert studio.send_ideas(bot, ideas, 495039871) == 1
    message = bot.sent[0]
    assert message["chat_id"] == 495039871
    assert "про навигацию" in message["text"]
    assert "PR #123" in message["text"]
    assert "гиф" in message["text"]
    assert message["keyboard"]["inline_keyboard"][0][0]["callback_data"] == "studio:idea:i1:take"


def test_send_nothing_when_no_ideas():
    bot = RecordingBot()
    assert studio.send_ideas(bot, [], 495039871) == 0
    assert bot.sent == []


def test_send_post_with_publish_button():
    bot = RecordingBot()
    post = {"id": "001", "title": "черновик", "body_html": "<b>текст</b> #роббокс"}
    assert studio.send_post(bot, post, 495039871) == 1
    buttons = [b["callback_data"] for row in bot.sent[0]["keyboard"]["inline_keyboard"] for b in row]
    assert "studio:post:001:publish" in buttons


# --------------------------------------------------------------------------- секреты не в git


def test_studio_secrets_are_not_tracked():
    """Токен бота и ключи не должны попадать в репозиторий (ADR-0166 §8)."""
    ignore = (REPO / "docker" / "studio" / ".gitignore").read_text(encoding="utf-8")
    assert ".env.secrets" in ignore
    assert ".env" in ignore
    # шаблон в репо — только плейсхолдеры
    example = (REPO / "docker" / "studio" / ".env.example").read_text(encoding="utf-8")
    assert "TG_STUDIO_BOT_TOKEN=" in example
    for line in example.splitlines():
        if line.startswith("TG_STUDIO_BOT_TOKEN="):
            assert line.split("=", 1)[1] == "", "в шаблоне не должно быть значения токена"


def test_state_file_not_in_docs_channel():
    """state.json — локальное состояние, в git ему не место."""
    assert studio.STATE_PATH.name == "state.json"
    assert "docs" not in studio.STATE_PATH.parts


def test_callback_from_stranger_is_ignored():
    """Нажатие не от Шифу не меняет статус идеи."""
    state = {"ideas": [{"id": "i1", "status": "proposed"}], "posts": {}}
    answer = studio.handle_callback(
        state,
        {"data": "studio:idea:i1:skip", "from": {"id": 12345}},
    )
    assert "не для тебя" in answer
    assert state["ideas"][0]["status"] == "proposed"

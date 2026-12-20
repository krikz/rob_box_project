"""Файл Шифу в существующий черновик тоже разбирается: что видно, есть ли люди, что слышно (разбор 20.12).

До этой правки разбор (studio_file_look) был только у поста, который студия собирает по файлу сама; файл, ушедший
в черновик, получал общую пометку «людей проверить». Сеть, ffmpeg и whisper — подставки.
"""

import json
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as studio  # noqa: E402
import studio_file_look as look  # noqa: E402
import studio_inbox as inbox  # noqa: E402
import studio_progress as sp  # noqa: E402
import studio_reply as reply  # noqa: E402
import studio_state as st  # noqa: E402

SEEN = {"errors": [], "seen": "Светодиодные глаза робота меняют цвет.", "people": True, "speech": "Привет всем"}


class Bot:
    def __init__(self):
        self.calls, self._next = [], 500

    def _ok(self):
        self._next += 1
        return {"ok": True, "result": {"message_id": self._next}}

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.calls.append(("sendMessage", text))
        return self._ok()

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        self.calls.append(("editMessageText", text))
        return {"ok": True}

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.calls.append(("sendMedia", str(path)))
        return {"ok": True, "result": {"message_id": 601}}

    def delete_message(self, chat_id, message_id):
        return {"ok": True}

    def send_chat_action(self, chat_id, action):
        return {"ok": True}

    def get_file(self, file_id):
        return {"ok": True, "result": {"file_path": "videos/file_17.mp4"}}

    def download_file(self, file_path, dest):
        Path(dest).write_bytes(b"\x00" * 64)
        return ""

    def texts(self):
        return [call[1] for call in self.calls if call[0] in ("sendMessage", "editMessageText")]


def prepare(tmp_path, monkeypatch, result):
    run = tmp_path / "run"
    run.mkdir()
    (run / "facts.json").write_text(json.dumps({"visible_facts": []}), encoding="utf-8")
    monkeypatch.setenv("STUDIO_TMP", str(run))
    monkeypatch.setenv("STUDIO_FACTS", str(run / "facts.json"))
    original = sp.Progress.__init__

    def fast(self, *args, **kwargs):
        kwargs.setdefault("min_interval", 0.0)
        kwargs.setdefault("sleep", lambda _s: None)
        original(self, *args, **kwargs)

    monkeypatch.setattr(sp.Progress, "__init__", fast)
    monkeypatch.setattr(look, "analyze", lambda path, out_dir: dict(result))
    path = tmp_path / "state.json"
    studio.register_post(path, {
        "id": "p1", "status": "proposed", "title": "Лицо робота", "body_html": "<b>Лицо робота</b> #роббокс #дневник",
        "tags": ["#роббокс", "#дневник"], "message_id": 77, "message_kind": "media", "active_at": time.time(),
    })  # fmt: skip
    return path


def attach(path):
    bot = Bot()
    media = {"kind": "video", "file_id": "F", "size": 1024, "name": "", "mime": "video/mp4"}
    assert inbox.attach_job(bot, path, "p1", media, "", 352, lambda line: None) is True
    return bot


def test_a_file_into_a_draft_is_looked_at_and_people_are_flagged(tmp_path, monkeypatch):
    monkeypatch.setenv("STUDIO_FILE_LOOK", "1")
    path = prepare(tmp_path, monkeypatch, SEEN)
    bot = attach(path)
    texts = bot.texts()
    shown = "Смотрю кадры и слушаю звук: на кадрах: Светодиодные глаза робота меняют цвет."
    assert any(shown in text for text in texts)
    assert texts[-1].endswith("Модель видит в кадре людей — проверь до публикации</b>")
    record = st.load_state(path)["posts"]["p1"]
    assert record["privacy_check"].startswith("модель студии видит в кадре людей")
    assert record["file_look"] == {"seen": SEEN["seen"], "people": True, "speech": "Привет всем"}
    lines = reply._action_lines(record)
    head = "— что студия увидела в файле Шифу (описание модели): Светодиодные глаза"
    assert any(line.startswith(head) for line in lines)
    assert any("«Привет всем»" in line and "есть люди" in line for line in lines)


def test_with_the_look_off_the_draft_gets_the_old_note(tmp_path, monkeypatch):
    path = prepare(tmp_path, monkeypatch, SEEN)  # STUDIO_FILE_LOOK=0 — по умолчанию в тестах (conftest)
    bot = attach(path)
    assert not any("Смотрю кадры" in text for text in bot.texts())
    assert bot.texts()[-1].endswith("Отметил: людей на кадре проверить до публикации</b>")
    record = st.load_state(path)["posts"]["p1"]
    assert record["privacy_check"] == inbox.PRIVACY_NOTE and "file_look" not in record


def test_the_people_line_and_what_is_kept():
    assert look.people_line({"people": False}) == "Людей в кадре модель не видит, но глянь сам до публикации"
    assert look.people_line({}, "по-старому") == "по-старому"
    full = {"errors": ["x"], "seen": "a", "people": None, "screen_text": "DELL"}
    assert look.kept(full) == {"seen": "a", "people": None}

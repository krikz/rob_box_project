"""Пока файл Шифу ждёт слов, «опубликуй» и «пришли пост» — команды черновикам, а не описание файла (разбор 20.12).

Заявка на пост по файлу берёт слова Шифу полчаса после файла. Фраза «опубликуй черновик про навигацию» без reply
ушла бы в описание файла, и черновик не опубликовался бы. Сеть не нужна.
"""

import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as cs  # noqa: E402
import studio_file_post as file_post  # noqa: E402
import studio_messages as messages  # noqa: E402


def message(message_id, text, reply_to=None):
    item = {"chat": {"id": cs.SHIFU_CHAT_ID}, "message_id": message_id, "text": text}
    if reply_to:
        item["reply_to_message"] = {"message_id": reply_to}
    return item


def waiting_state(with_draft=True):
    state = {"posts": {}}
    if with_draft:
        draft = {"id": "p1", "status": "proposed", "title": "Навигация", "body_html": "<b>Навигация</b>",
                 "message_id": 77, "active_at": time.time() - 3600}  # fmt: skip
        state["posts"]["p1"] = draft
    file_post.expect(state, {"kind": "video"}, 341, "")
    state["intake"].update(path="/run/341.mp4", name="341.mp4", phase="wait", ask_message_id=342)
    return state


def test_publish_and_send_post_go_to_the_drafts():
    state = waiting_state()
    assert messages.decide(state, 1, message(10, "Опубликуй черновик про навигацию"))["kind"] == "confirm"
    assert messages.decide(state, 2, message(11, "пришли пост"))["kind"] == "action"
    assert state["intake"]["notes"] == [], "в описание файла команды черновикам не попали"


def test_everything_else_and_replies_to_the_file_describe_it():
    state = waiting_state()
    assert messages.decide(state, 3, message(12, "Робот на кухне, без музыки"))["kind"] == "describe"
    answer = messages.decide(state, 4, message(13, "опубликуй это", reply_to=342))
    assert answer["kind"] == "describe", "ответ на вопрос о файле"
    assert state["intake"]["notes"] == ["Робот на кухне, без музыки", "опубликуй это"]


def test_without_drafts_even_publish_words_describe_the_file():
    state = waiting_state(with_draft=False)
    assert messages.decide(state, 5, message(14, "Это робот на кухне, опубликуй"))["kind"] == "describe"

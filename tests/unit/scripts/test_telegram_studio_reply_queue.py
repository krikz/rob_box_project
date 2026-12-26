"""Ответчик студии знает очередь канала: что выйдет и когда, что вышло последним (разбор 20.12).

В очереди стояли три поста на вт, чт и сб, а ответчик о ней не знал: на «что выйдет и когда?» ему нечем было
ответить, кроме выдумки. Сеть не нужна.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import studio_reply as reply  # noqa: E402


def post(queue, name, status, not_before, body, posted_at=""):
    head = [
        "---",
        f"status: {status}",
        "media:",
        f"not_before: {not_before}",
        "message_id: 31" if status == "posted" else "message_id:",
        "hashtags: #роббокс #дневник",
        f"posted_at: {posted_at}",
        "---",
    ]
    (queue / name).write_text("\n".join(head) + "\n" + body + "\n", encoding="utf-8")


def test_the_prompt_lists_what_comes_out_and_when(tmp_path, monkeypatch):
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path))
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path / "run"))
    monkeypatch.setattr(reply, "session_facts", lambda: [])
    tags = " #роббокс #дневник"
    post(tmp_path, "902-chimera.md", "posted", "2026-12-19T10:00:00Z", "<b>Химера теперь провайдер речи.</b>" + tags,
         "2026-12-19T10:00:30+00:00")  # fmt: skip
    hypno = "<b>Гипножаба на лице робота</b>\n\nТекст." + tags
    post(tmp_path, "904-post.md", "approved", "2026-12-24T10:00:00Z", hypno)
    post(tmp_path, "903-post.md", "approved", "2026-12-22T10:00:00Z", "<b>Робот показывает, кто перед ним</b>" + tags)
    prompt = reply.build_prompt("что выйдет на этой неделе?", {}, {})
    assert "Очередь канала (по одному посту в слот, вт/чт/сб в 11:00 по GMT+1; файлы очереди" in prompt
    tuesday = prompt.index("— 22.12 в 11:00 по GMT+1: «Робот показывает, кто перед ним»")
    assert tuesday < prompt.index("— 24.12 в 11:00 по GMT+1: «Гипножаба на лице робота»"), "по сроку, а не по номеру"
    last = "Последний вышедший пост — 19.12 в 11:00 по GMT+1: «Химера теперь провайдер речи»"
    assert last in prompt
    assert "904-post.md" not in prompt


def test_an_empty_or_missing_queue_is_said_plainly(tmp_path, monkeypatch):
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path))
    assert reply._queue_lines()[1] == "— одобренных постов в очереди нет: следующий выйдет, когда Шифу одобрит черновик"
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path / "missing"))
    assert reply._queue_lines()[1].startswith("— одобренных постов в очереди нет")
    (tmp_path / "905-broken.md").write_text("не пост", encoding="utf-8")
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path))
    assert reply._queue_lines() == [], "битый файл очереди — молчим об очереди, а не падаем"


def test_long_headlines_are_cut_on_a_word():
    long = "<b>" + "очень длинный заголовок поста " * 6 + "</b>"
    assert lib.headline(long).endswith("…") and len(lib.headline(long)) <= 90
    assert lib.headline("без жирного заголовка") == "без жирного заголовка"


def test_each_queued_post_says_what_it_comes_out_with(tmp_path, monkeypatch):
    """20.12: про «Гипножабу» ответчик сказал «в ролике робот читает рэп» — это видео другого поста."""
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path))
    tags = " #роббокс #дневник"
    inbox = "/home/builder/run/media/inbox"
    for name, day, media, title in (
        ("903-post.md", "22", "/home/builder/run/media/video/p1-reel-b.mp4", "Робот показывает, кто перед ним"),
        ("904-post.md", "24", f"{inbox}/341-file_15.mp4", "Гипножаба на лице робота"),
        ("905-post.md", "26", f"{inbox}/351-file_16.mp4", "Робот читает рэп Химерой"),
        ("906-post.md", "29", "/home/builder/run/media/p2-card.png", "Карточка"),
    ):
        post(tmp_path, name, "approved", f"2026-12-{day}T10:00:00Z", f"<b>{title}</b>" + tags)
        path = tmp_path / name
        path.write_text(path.read_text(encoding="utf-8").replace("media:\n", f"media: {media}\n"), encoding="utf-8")
    lines = reply._queue_lines()
    assert lines[1] == "— 22.12 в 11:00 по GMT+1: «Робот показывает, кто перед ним» — ролик студии"
    assert lines[2] == "— 24.12 в 11:00 по GMT+1: «Гипножаба на лице робота» — видео от Шифу (341-file_15.mp4)"
    assert lines[3] == "— 26.12 в 11:00 по GMT+1: «Робот читает рэп Химерой» — видео от Шифу (351-file_16.mp4)"
    assert lines[4] == "— 29.12 в 11:00 по GMT+1: «Карточка» — картинка студии"


def test_the_last_file_says_where_it_is_and_whether_it_was_looked_at():
    import time

    intake = {"name": "351-file_16.mp4", "kind": "video", "phase": "done", "post_id": "p2", "message_id": 351,
              "at": time.time()}  # fmt: skip
    state = {"intake": intake, "posts": {"p2": {"status": "approved"}}}
    (line,) = reply._file_lines(state)
    assert "он в посте p2: пост одобрен и стоит в очереди канала" in line
    assert "Кадры и звук этого файла студия не разбирала — что на нём, известно только со слов Шифу" in line
    looked = dict(intake, look={"seen": "Светодиодное лицо робота", "people": False})
    (line,) = reply._file_lines({"intake": looked, "posts": {"p2": {"status": "proposed"}}})
    assert "он в черновике p2" in line and "не разбирала" not in line and "Светодиодное лицо робота" in line

"""Ответчик студии знает очередь канала: что выйдет и когда, что вышло последним (разбор 20.12).

В очереди стояли три поста на вт, чт и сб, а ответчик о ней не знал: на «что выйдет и когда?» ему нечем было
ответить, кроме выдумки. Сеть не нужна.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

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
    assert reply._headline(long).endswith("…") and len(reply._headline(long)) <= 90
    assert reply._headline("без жирного заголовка") == "без жирного заголовка"

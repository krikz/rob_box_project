"""Номер поста в очереди канала — любой длины: после 999-… идёт 1000-…, и публикатор его видит (#5319).

Студия нумерует свои посты с 900 и потолка не имеет. Публикатор читал только имена с тремя цифрами
(``glob("[0-9][0-9][0-9]-*.md")``, ``int(name[:3])``): пост «1000-….md» он не увидел бы, а бот при этом
ответил бы Шифу «пост в очереди канала». Сеть не нужна.
"""

import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_post  # noqa: E402
import channel_studio as studio  # noqa: E402

UTC = timezone.utc
T0 = datetime(2026, 11, 10, 10, 0, tzinfo=UTC)


def make_post(queue: Path, name: str, status: str = "approved", **extra) -> Path:
    meta = {
        "status": status,
        "media": "",
        "not_before": "2026-11-10T10:00:00Z",
        "message_id": "",
        "hashtags": "#роббокс #дневник",
    }
    meta.update(extra)
    head = "\n".join(f"{key}: {value}" for key, value in meta.items())
    path = queue / name
    path.write_text(f"---\n{head}\n---\n<b>{name}</b> #роббокс #дневник\n", encoding="utf-8")
    return path


def test_post_number_1000_is_in_the_queue(tmp_path):
    make_post(
        tmp_path, "999-last-three.md", status="posted", message_id="7", posted_at=(T0 - timedelta(days=9)).isoformat()
    )
    make_post(tmp_path, "1000-first-four.md")

    names = [post.name for post in lib.load_queue(tmp_path)]

    assert names == ["999-last-three.md", "1000-first-four.md"]


def test_queue_is_ordered_by_number_not_by_name(tmp_path):
    """По алфавиту «1000-…» раньше «900-…»: публикатор взял бы тысячный пост вперёд девятисотого."""
    for name in ("1001-d.md", "900-a.md", "1000-c.md", "999-b.md", "012-early.md"):
        make_post(tmp_path, name)

    posts = lib.load_queue(tmp_path)

    assert [post.name for post in posts] == ["012-early.md", "900-a.md", "999-b.md", "1000-c.md", "1001-d.md"]
    assert lib.pick_next(posts, T0).name == "012-early.md"


def test_number_of_reads_all_leading_digits(tmp_path):
    """Раньше ``int(name[:3])``: у «1000-…» выходил номер 100."""
    posts = {post.name: post for post in lib.load_queue(_queue_with(tmp_path, "012-a.md", "999-b.md", "1000-c.md"))}

    assert lib.number_of(posts["012-a.md"]) == 12
    assert lib.number_of(posts["999-b.md"]) == 999
    assert lib.number_of(posts["1000-c.md"]) == 1000


def _queue_with(queue: Path, *names: str) -> Path:
    for name in names:
        make_post(queue, name)
    return queue


def test_files_that_are_not_posts_stay_out_of_the_queue(tmp_path):
    """Номер — три цифры и больше, затем дефис. Остальное в каталоге очереди публикатор не читает."""
    make_post(tmp_path, "900-post.md")
    for name in ("README.md", "12-note.md", "9-x.md", "abc-900.md", "900.md", "900-post.txt"):
        (tmp_path / name).write_text("не пост: front matter нет", encoding="utf-8")

    assert [post.name for post in lib.load_queue(tmp_path)] == ["900-post.md"]
    assert lib.queue_number("README.md") is None
    assert lib.queue_number("12-note.md") is None
    assert lib.queue_number("1000-post.md") == 1000


def test_studio_post_after_999_reaches_the_publisher(tmp_path):
    """Случай из карточки целиком: 999 опубликован, студия кладёт следующий пост — публикатор его берёт."""
    make_post(tmp_path, "999-post.md", status="posted", message_id="7", posted_at=(T0 - timedelta(days=9)).isoformat())

    created = studio.queue_post(
        {"id": "p1", "title": "post", "body_html": "<b>текст</b> #роббокс #дневник"}, tmp_path, now=T0
    )

    assert created is not None and created.name == "1000-post.md"
    slot = lib.parse_post(created).not_before
    choice = lib.next_post(lib.load_queue(tmp_path), slot)
    assert choice.post is not None and choice.post.name == "1000-post.md", lib.skip_text(choice, slot)

    out = []
    code = channel_post.run(tmp_path, tmp_path, slot, None, True, out=out.append)
    assert code == 0
    assert out[0] == "DRY-RUN: было бы отправлено 1000-post.md"


def test_republish_from_number_sees_four_digit_posts(tmp_path):
    """``--republish-from 1000`` раньше считал номер поста «1000-…» равным 100 и пропускал его."""
    make_post(tmp_path, "999-a.md")
    make_post(tmp_path, "1000-b.md")

    after_999 = [post.name for post in lib.load_queue(tmp_path) if lib.number_of(post) >= 1000]

    assert after_999 == ["1000-b.md"]

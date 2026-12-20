"""Срок нового поста — слот, в который он действительно выйдет, а не «ближайший слот» (разбор 20.12).

Публикатор выпускает один пост за запуск: первый по номеру одобренный с наступившим сроком, и не чаще раза
в 48 ч. 20.12 Шифу одобрил за день два поста — оба получили ``not_before`` вторника, и студия пообещала обоим
вторник, хотя второй мог выйти только в четверг. Сеть не нужна.
"""

import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_studio as studio  # noqa: E402

UTC = timezone.utc
SUNDAY = datetime(2026, 12, 20, 12, 2, tzinfo=UTC)
TUESDAY = datetime(2026, 12, 22, 10, 0, tzinfo=UTC)
THURSDAY = datetime(2026, 12, 24, 10, 0, tzinfo=UTC)
SATURDAY = datetime(2026, 12, 26, 10, 0, tzinfo=UTC)


def stamp(moment: datetime) -> str:
    return moment.strftime("%Y-%m-%dT%H:%M:%SZ")


def make_post(queue: Path, name: str, status: str = "approved", **extra) -> Path:
    queue.mkdir(parents=True, exist_ok=True)
    meta = {"status": status, "media": "", "not_before": stamp(TUESDAY), "message_id": "", "hashtags": "#роббокс"}
    meta.update(extra)
    head = "\n".join(f"{key}: {value}" for key, value in meta.items())
    path = queue / name
    path.write_text(f"---\n{head}\n---\n<b>{name}</b> #роббокс #дневник\n", encoding="utf-8")
    return path


def draft(post_id: str) -> dict:
    return {"id": post_id, "title": "post", "body_html": f"<b>{post_id}</b> #роббокс #дневник"}


def publish_at(queue: Path, moment: datetime) -> str:
    """Запуск публикатора в слот: имя вышедшего поста (он помечается posted) или пустая строка."""
    choice = lib.next_post(lib.load_queue(queue), moment)
    if choice.post is None:
        return ""
    lib.set_front_matter(choice.post.path, status="posted", message_id=1, posted_at=moment.isoformat())
    return choice.post.name


def test_first_post_takes_the_nearest_slot(tmp_path):
    created = studio.queue_post(draft("p1"), tmp_path / "queue", now=SUNDAY)

    assert lib.parse_post(created).not_before == TUESDAY


def test_second_approved_post_gets_the_next_slot(tmp_path):
    """Случай 20.12 целиком: вторник занят постом 903 — новый пост встаёт на четверг и выходит в четверг."""
    queue = tmp_path / "queue"
    make_post(queue, "903-post.md")

    created = studio.queue_post(draft("p2"), queue, now=SUNDAY)

    assert created.name == "904-post.md"
    assert lib.parse_post(created).not_before == THURSDAY
    assert publish_at(queue, TUESDAY + timedelta(seconds=30)) == "903-post.md"
    assert publish_at(queue, THURSDAY + timedelta(seconds=30)) == "904-post.md"


def test_third_post_goes_to_saturday(tmp_path):
    queue = tmp_path / "queue"
    make_post(queue, "903-post.md")
    make_post(queue, "904-post.md", not_before=stamp(THURSDAY))

    created = studio.queue_post(draft("p3"), queue, now=SUNDAY)

    assert lib.parse_post(created).not_before == SATURDAY


def test_overdue_posts_take_their_slots_first(tmp_path):
    """Одобренные посты с прошедшим сроком тоже выходят по одному за слот — новый встаёт за ними."""
    queue = tmp_path / "queue"
    make_post(queue, "901-a.md", not_before="2026-12-15T10:00:00Z")
    make_post(queue, "902-b.md", not_before="2026-12-17T10:00:00Z")

    created = studio.queue_post(draft("p3"), queue, now=SUNDAY)

    assert lib.parse_post(created).not_before == SATURDAY
    assert publish_at(queue, TUESDAY) == "901-a.md"
    assert publish_at(queue, THURSDAY) == "902-b.md"
    assert publish_at(queue, SATURDAY) == created.name


def test_slot_too_close_to_the_last_publication_is_skipped(tmp_path):
    """Вне расписания пост вышел в понедельник днём: во вторник публикатор промолчит (пауза 48 ч) — срок четверг."""
    queue = tmp_path / "queue"
    monday = datetime(2026, 12, 21, 15, 0, 20, tzinfo=UTC)
    make_post(queue, "903-post.md", status="posted", message_id="31", posted_at=monday.isoformat())

    created = studio.queue_post(draft("p2"), queue, now=monday + timedelta(hours=1))

    assert lib.parse_post(created).not_before == THURSDAY
    assert publish_at(queue, TUESDAY) == ""
    assert publish_at(queue, THURSDAY) == created.name


def test_regular_rhythm_keeps_the_next_slot(tmp_path):
    """Прошлый пост вышел в слот во вторник: четверг ровно через 48 ч — он свободен."""
    queue = tmp_path / "queue"
    posted_at = (TUESDAY + timedelta(seconds=39)).isoformat()
    make_post(queue, "903-post.md", status="posted", message_id="31", posted_at=posted_at)

    created = studio.queue_post(draft("p2"), queue, now=TUESDAY + timedelta(hours=2))

    assert lib.parse_post(created).not_before == THURSDAY


def test_later_dated_post_does_not_hold_the_nearest_slot(tmp_path):
    """Пост с дальним сроком ближайший слот не занимает: к вторнику он ещё не готов."""
    queue = tmp_path / "queue"
    make_post(queue, "903-post.md", not_before=stamp(SATURDAY))

    created = studio.queue_post(draft("p2"), queue, now=SUNDAY)

    assert lib.parse_post(created).not_before == TUESDAY


def test_approve_answer_names_the_slot_the_post_really_gets(tmp_path, monkeypatch):
    """Ответ на кнопку «Опубликовать» называет слот из файла очереди — у второго поста это уже не вторник."""
    queue = tmp_path / "queue"
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(queue))
    first = studio.queue_post(draft("p1"), queue)
    taken = lib.parse_post(first).not_before
    state = {"posts": {"p2": dict(draft("p2"), status="proposed", tags=["#роббокс", "#дневник"])}}

    answer = studio.apply_post_action(state, "p2", studio.ACTION_PUBLISH)

    record = state["posts"]["p2"]
    second = lib.parse_post(Path(record["queue_file"])).not_before
    assert second == studio.next_slot(taken) and second > taken
    assert record["not_before"] == stamp(second)
    assert lib.slot_text(second) in answer and lib.slot_text(taken) not in answer


def test_unreadable_queue_file_falls_back_to_the_nearest_slot(tmp_path):
    """Битый файл в очереди не мешает поставить пост: срок — ближайший слот, как раньше."""
    queue = tmp_path / "queue"
    queue.mkdir()
    (queue / "903-broken.md").write_text("---\nstatus: approved\n---\nбез срока\n", encoding="utf-8")

    assert studio.free_slot(queue, SUNDAY) == TUESDAY

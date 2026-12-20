"""Правило «48 ч» считается по часам кронов, а не по секундам меток.

Сессия студии идёт каждый день в 02:00Z, а метку доставки ставит в конце прошлой сессии (02:01:09): через
двое суток выходило 47:59, и черновик приходил раз в трое суток (09, 12, 15, 18.12 — журнал крона). Так же
публикатор: слот 10:00Z, метка публикации 10:00:39, следующий слот через двое суток стартует в 10:00:30 —
вторник → четверг не проходил бы.
"""

import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import studio_state as st  # noqa: E402

UTC = timezone.utc


def test_session_delivers_every_second_day_despite_the_minute_of_the_last_delivery():
    last = "2026-12-18T02:01:09Z"  # метка доставки из state.json на хосте студии
    assert st.delivery_too_soon(last, now=datetime(2026, 12, 19, 2, 0, 47, tzinfo=UTC)), "сутки — рано"
    assert not st.delivery_too_soon(last, now=datetime(2026, 12, 20, 2, 0, 47, tzinfo=UTC)), "двое суток — пора"
    assert st.delivery_too_soon(last, now=datetime(2026, 12, 20, 1, 59, 0, tzinfo=UTC)), "до часа доставки — рано"
    assert not st.delivery_too_soon("", now=datetime(2026, 12, 20, tzinfo=UTC)), "метки нет — доставка положена"
    assert not st.delivery_too_soon("не дата", now=datetime(2026, 12, 20, tzinfo=UTC))
    assert st.delivery_too_soon("2026-12-18T02:01:09", now=datetime(2026, 12, 19, 2, 1, tzinfo=UTC)), "без пояса — UTC"


def test_draft_of_one_session_expires_in_the_session_two_days_later():
    record = {"id": "p1", "status": "proposed", "created_at": "2026-12-18T02:01:05Z", "fact_keys": ["pr:1"]}
    state = {"posts": {"p1": record}, "pending": []}
    assert st.expire_stale_drafts(state, when="2026-12-19T02:00:47Z") == []
    assert st.expire_stale_drafts(state, when="2026-12-20T02:00:47Z") == ["p1"], "раньше — только через трое суток"


def test_session_script_asks_the_state_module():
    script = (REPO / "scripts" / "telegram" / "studio_session.sh").read_text(encoding="utf-8")
    assert "st.delivery_too_soon(sys.argv[1])" in script and "TOO_SOON" in script
    assert "hours < 48" not in script, "секундное сравнение и было поломкой"


def _queue(tmp_path, posted_at):
    """Очередь из опубликованного поста и одобренного следующего — как в docs/channel/queue."""
    head = "---\nstatus: {status}\nmedia:\nnot_before: {slot}\nmessage_id: {message_id}\nhashtags: #роббокс #дневник\n{extra}---\n"
    body = "<b>Пост</b> #роббокс #дневник\n"
    (tmp_path / "001-p.md").write_text(
        head.format(status="posted", slot="2026-12-22T10:00:00Z", message_id=50, extra=f"posted_at: {posted_at}\n") + body,
        encoding="utf-8",
    )
    (tmp_path / "002-p.md").write_text(
        head.format(status="approved", slot="2026-12-24T10:00:00Z", message_id="", extra="") + body, encoding="utf-8"
    )
    return lib.load_queue(tmp_path)


def test_tuesday_post_does_not_push_thursday_slot_to_saturday(tmp_path):
    posts = _queue(tmp_path, "2026-12-22T10:00:39.125056+00:00")
    thursday = datetime(2026, 12, 24, 10, 0, 30, tzinfo=UTC)
    choice = lib.next_post(posts, thursday)
    assert choice.post is not None and choice.post.name == "002-p.md" and choice.gap_until is None
    wednesday = thursday - timedelta(days=1)
    early = lib.next_post(posts, wednesday)
    assert early.post is None and early.gap_until == datetime(2026, 12, 24, 10, 0, tzinfo=UTC)
    assert lib.MIN_GAP == timedelta(hours=48), "само правило не меняется"

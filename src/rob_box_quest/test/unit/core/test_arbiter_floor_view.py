"""Руль по снимкам арбитра и срок их свежести (``ArbiterFloorView``, #5594 и #5621).

Консоль на роботе срока не имеет (``max_age_s = 0``): арбитр на той же плате, и вид ведёт себя как до #5621.
Консоль площадки слышит арбитр только через линк до робота: снимок старше срока знанием не считается.
"""

from __future__ import annotations

from rob_box_quest.core.floor import ArbiterFloorView, ArbiterSilence, AvatarFloorSnapshot


class _Clock:
    def __init__(self, now: float = 100.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def _site_view(clock: _Clock, max_age_s: float = 3.0) -> ArbiterFloorView:
    return ArbiterFloorView(max_age_s=max_age_s, now_fn=clock)


# ── консоль на роботе: срока свежести нет ────────────────────────────────────


def test_without_max_age_the_view_is_never_silent():
    clock = _Clock()
    view = ArbiterFloorView(now_fn=clock)

    assert view.requires_arbiter is False
    assert view.is_silent() is False, "снимков не было, но срока нет — молчанием это не считается"
    assert view.holder_hint("quest:me") == "quest:me", "без арбитра отвечает местная заглушка, как до #5621"

    view.update(AvatarFloorSnapshot(teleop_holder="telegram:7"))
    clock.advance(3600.0)

    assert view.is_silent() is False
    assert view.take_silence() is None
    assert view.holder_hint("quest:me") == "telegram:7"
    assert view.holds("telegram:7") is True


# ── консоль площадки: срок свежести включён ──────────────────────────────────


def test_no_snapshot_yet_means_floor_is_unknown():
    view = _site_view(_Clock())

    assert view.requires_arbiter is True
    assert view.is_silent() is True
    assert view.holder_hint("quest:me") is None, "местная заглушка на площадке руль не называет"
    assert view.holds("quest:me") is False
    assert view.take_silence() is None, "знания о руле не было — терять нечего, события нет"


def test_fresh_snapshot_names_the_holder():
    clock = _Clock()
    view = _site_view(clock)
    view.update(AvatarFloorSnapshot(teleop_holder="quest:me"))
    clock.advance(2.9)

    assert view.is_silent() is False
    assert view.holds("quest:me") is True
    assert view.holds("quest:other") is False
    assert view.holds(None) is False
    assert view.holder() == "quest:me"
    assert view.take_silence() is None


def test_silence_is_reported_once_with_the_last_known_holder():
    clock = _Clock()
    view = _site_view(clock)
    view.update(AvatarFloorSnapshot(teleop_holder="quest:me"))
    clock.advance(3.5)

    silence = view.take_silence()

    assert silence == ArbiterSilence(holder="quest:me", silent_s=3.5)
    assert view.take_silence() is None, "об одном молчании сообщают один раз"
    assert view.is_silent() is True
    assert view.holds("quest:me") is False, "устаревший снимок руля не даёт"
    assert view.holder() is None
    assert view.holder_hint("quest:me") is None


def test_exactly_at_the_limit_the_snapshot_is_still_fresh():
    clock = _Clock()
    view = _site_view(clock, max_age_s=3.0)
    view.update(AvatarFloorSnapshot(teleop_holder=None))
    clock.advance(3.0)

    assert view.is_silent() is False
    assert view.take_silence() is None


def test_silence_with_a_free_floor_names_no_holder():
    clock = _Clock()
    view = _site_view(clock)
    view.update(AvatarFloorSnapshot(teleop_holder=None))
    clock.advance(10.0)

    assert view.take_silence() == ArbiterSilence(holder=None, silent_s=10.0)


def test_first_snapshot_after_silence_is_not_compared_with_the_stale_one():
    """Держатель о потере извещён в момент молчания; снимок «руль свободен» после него — не вторая потеря."""
    clock = _Clock()
    view = _site_view(clock)
    view.update(AvatarFloorSnapshot(teleop_holder="quest:me"))
    clock.advance(5.0)
    assert view.take_silence() is not None

    diff = view.update(AvatarFloorSnapshot(teleop_holder=None))

    assert diff.teleop_lost is False
    assert diff.teleop_holder_changed is False
    assert view.is_silent() is False
    assert view.holder_hint("quest:me") is None, "арбитр говорит «свободен»"


def test_a_new_silence_after_recovery_is_reported_again():
    clock = _Clock()
    view = _site_view(clock)
    view.update(AvatarFloorSnapshot(teleop_holder="quest:me"))
    clock.advance(4.0)
    assert view.take_silence() is not None

    view.update(AvatarFloorSnapshot(teleop_holder="telegram:7"))
    clock.advance(4.0)

    assert view.take_silence() == ArbiterSilence(holder="telegram:7", silent_s=4.0)


def test_loss_between_two_fresh_snapshots_is_still_a_diff():
    """Срок свежести не трогает обычный путь #5594: арбитр снял руль — разница «был наш — стал ничей»."""
    clock = _Clock()
    view = _site_view(clock)
    view.update(AvatarFloorSnapshot(teleop_holder="quest:me"))
    clock.advance(1.0)

    diff = view.update(AvatarFloorSnapshot(teleop_holder=None))

    assert diff.teleop_lost is True
    assert diff.prev_teleop_holder == "quest:me"


def test_gap_stats_count_intervals_between_snapshots_and_restart():
    clock = _Clock()
    view = _site_view(clock)
    assert view.take_gap_stats() == (0, 0.0)

    view.update(AvatarFloorSnapshot())
    clock.advance(1.0)
    view.update(AvatarFloorSnapshot())
    clock.advance(2.25)
    view.update(AvatarFloorSnapshot())

    assert view.take_gap_stats() == (2, 2.25)
    assert view.take_gap_stats() == (0, 0.0), "счёт начинается заново"

    clock.advance(0.5)
    view.update(AvatarFloorSnapshot())
    assert view.take_gap_stats() == (1, 0.5)


def test_negative_max_age_means_no_limit():
    view = ArbiterFloorView(max_age_s=-1.0)
    assert view.requires_arbiter is False
    assert view.max_age_s == 0.0

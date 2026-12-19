"""#5379 шаг 2: сторож локализации — чистое решение (rob_box_teleop.localization_guard)."""

from rob_box_teleop import localization_guard as lg

CONFIG = lg.GuardConfig(odom_gap_s=0.5, loc_gap_s=5.0, open_steady_s=1.0)


def _stream(state, start, end, odom_period=0.1, loc_period=None):
    """Ровный /odom (и, если задано, localization_pose) с ``start`` по ``end``; такт сторожа на каждое /odom."""
    decisions = []
    t = start
    next_loc = start if loc_period else None
    while t <= end + 1e-9:
        state = lg.on_odom(state, t, CONFIG)
        if next_loc is not None and t >= next_loc - 1e-9:
            state = lg.on_loc(state, t)
            next_loc += loc_period
        decision = lg.tick(state, t, CONFIG)
        state = decision.state
        decisions.append((t, decision))
        t = round(t + odom_period, 6)
    return state, decisions


def test_starts_closed_and_opens_after_steady_odom_and_a_pose():
    state, decisions = _stream(lg.GuardState(), 0.0, 3.0, loc_period=1.0)
    opened = [t for t, d in decisions if d.changed and not d.state.closed]
    assert opened == [1.0]  # /odom ровно 1 с, поза уже пришла (в 0.0)
    assert not state.closed


def test_steady_odom_without_a_pose_keeps_it_closed():
    state, _ = _stream(lg.GuardState(), 0.0, 3.0)
    assert state.closed and state.reason == lg.REASON_START


def test_odom_gap_closes_and_reopens_only_after_a_new_pose():
    state, _ = _stream(lg.GuardState(), 0.0, 3.0, loc_period=1.0)
    assert not state.closed
    decision = lg.tick(state, 3.0 + 0.6, CONFIG)  # /odom молчит 0.6 с
    assert decision.changed and decision.state.closed and decision.state.reason == lg.REASON_ODOM_GAP
    state = decision.state
    # контейнер поднялся: /odom снова идёт, а поза узла — только через 7 с
    state, decisions = _stream(state, 10.0, 16.0)
    assert state.closed
    state = lg.on_loc(state, 16.0)  # узел карты обработал первый кадр
    decision = lg.tick(state, 16.0, CONFIG)
    assert decision.changed and not decision.state.closed
    assert "после 12.4 с закрытия" in decision.note


def test_pose_before_the_gap_does_not_open():
    state, _ = _stream(lg.GuardState(), 0.0, 3.0, loc_period=1.0)
    state = lg.tick(state, 3.7, CONFIG).state  # закрыт по разрыву /odom
    assert state.closed and not state.loc_since_close
    state, _ = _stream(state, 4.0, 6.0)  # /odom вернулся, позы нет
    assert state.closed


def test_short_odom_jitter_does_not_close():
    state, _ = _stream(lg.GuardState(), 0.0, 3.0, loc_period=1.0)
    for t in (3.2, 3.6, 4.05, 4.5):  # промежутки до 0.45 с
        state = lg.on_odom(state, t, CONFIG)
        decision = lg.tick(state, t, CONFIG)
        assert not decision.changed
        state = decision.state
    assert not state.closed


def test_silent_map_node_with_live_odom_closes_by_pose_gap():
    state, _ = _stream(lg.GuardState(), 0.0, 3.0, loc_period=1.0)
    state, decisions = _stream(state, 3.1, 9.0)  # /odom идёт, поза узла молчит с 3.0
    closed = [(t, d) for t, d in decisions if d.changed and d.state.closed]
    assert len(closed) == 1
    t, decision = closed[0]
    assert decision.state.reason == lg.REASON_LOC_GAP and 8.0 < t <= 8.2


def test_never_seen_odom_after_open_closes():
    state = lg.GuardState(closed=False, odom_last=None, loc_last=0.0)
    decision = lg.tick(state, 1.0, CONFIG)
    assert decision.changed and decision.state.closed and "никогда" in decision.note

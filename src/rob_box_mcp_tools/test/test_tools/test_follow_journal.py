"""Журнал слежения (``core.follow_journal``): что уходит в данные исхода и как часто - в журнал (#6036)."""

from dataclasses import replace

import pytest

from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl
from rob_box_mcp_tools.core import follow_who as who
from rob_box_mcp_tools.core.follow_journal import FollowJournal

pytestmark = pytest.mark.unit


def test_steps_and_goals_are_counted_and_the_log_is_not_flooded():
    """Две секунды по четыре шага в секунду человек виден, потом в кадре - кто-то другой."""
    clock, said = [100.0], []
    journal = FollowJournal(said.append, lambda: clock[0])
    track = fl.Track((2.0, 0.0), 10.0, seen_at=100.0)
    plan = ap.plan_approach((0.0, 0.0), 0.0, track.point, ap.STOP_DISTANCE_M, slack_m=0.0)
    for _ in range(8):
        clock[0] += 0.25
        before, track = track, replace(track, seen_at=clock[0])
        journal.step(before, track, 1, [fl.Candidate((2.0, 0.0), 10.0)])
        journal.goal((0.0, 0.0), track, plan)
    assert len(said) == 2 and all("цель (0.80, 0.00) direct" in line for line in said)
    clock[0] += 1.0
    journal.step(track, track, 2, [fl.Candidate((5.0, 1.0), 13.0)])
    assert "человек не найден: кадров 2, точек 1" in said[-1] and "[(5.0, 1.0)]" in said[-1]
    journal.step(track, track, 0, [])
    assert len(said) == 3, "кадров с человеком не было - и сказать нечего"
    counts = {"frames": 0, "points": 9, "matched": 8, "pose_failures": 0, "goal_direct": 8}
    assert journal.summary() == {"followed_s": 3.0, "goal_updates": 8, "follow_counts": counts}


def test_the_log_tells_whom_the_robot_does_not_follow_and_where_he_was_found():
    """#7023: робот стоит, а человек в кадре есть - по журналу видно, что это посторонний."""
    said = []
    journal = FollowJournal(said.append, lambda: 100.0)
    stranger = fl.Candidate((5.0, 1.0), 12.0)
    lost = fl.Track((2.0, 0.0), 10.0, seen_at=98.0, course=0.0, others=(who.Other(stranger, (stranger,), 5, True),))
    journal.step(lost, lost, 1, [stranger])
    assert said[-1].endswith("точки [(5.0, 1.0)], посторонние [(5.0, 1.0)]")
    journal.step(lost, replace(lost, point=(3.0, 0.5), seen_at=100.0, course=None), 1, [fl.Candidate((3.0, 0.5), 13.0)])
    assert said[-1].endswith("нашёлся у (3.00, 0.50)") and journal.counts["matched"] == 1

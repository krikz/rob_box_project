"""Журнал одного слежения (#6036): счётчики для данных исхода и строки «где робот, человек и цель».

Модуль без ROS, решений не принимает. По счётчикам видно, почему слежение потеряло человека: сколько кадров с ним
пришло, по скольким посчитана точка, сколько совпало с тем, за кем едем, и каких целей сколько ушло в Nav2. Их и строки
читают стенд (``docker/sim/run_follow_bench.sh``) и разбор журнала после пола.
"""

from __future__ import annotations

import collections
import math
from typing import Any, Callable, Dict, List, Sequence

from . import approach as ap
from . import follow as fl

#: Строка о том, где робот, человек и цель, - не чаще, с.
LOG_PERIOD_S = 1.0


def _places(seen: Sequence[fl.Candidate]) -> List[ap.Vec2]:
    return [(round(one.point[0], 2), round(one.point[1], 2)) for one in seen]


def _likeness(track: fl.Track, seen: Sequence[fl.Candidate]) -> str:
    """Насколько каждый одет, как он (#7610); зрение молчит или судить рано - пусто."""
    likes = [track.clothes.like(one.look) for one in seen]
    if all(like is None for like in likes):
        return ""
    return ", одеты как он на [" + ", ".join("?" if like is None else f"{like:.2f}" for like in likes) + "]"


class FollowJournal:
    """Счётчики и строки журнала от принятой Nav2 цели до конца слежения."""

    def __init__(self, log: Callable[[str], None], clock: Callable[[], float]) -> None:
        self._log = log
        self._clock = clock
        self._begun = clock()
        self._logged_at = -math.inf
        self.counts = collections.Counter(frames=0, points=0, dressed=0, matched=0, pose_failures=0)

    def followed_s(self) -> float:
        """Сколько уже едем, с."""
        return self._clock() - self._begun

    def step(self, before: fl.Track, track: fl.Track, frames: int, candidates: Sequence[fl.Candidate]) -> None:
        """Что дал шаг: ``frames`` кадров, ``candidates`` точек; ``before`` и ``track`` - человек до и после него."""
        self.counts["points"] += len(candidates)
        self.counts["dressed"] += sum(one.look is not None for one in candidates)
        if track.seen_at != before.seen_at:
            self.counts["matched"] += 1
        elif frames:
            strangers = [other.steps[-1] for other in track.others if other.stranger]
            self._line(
                f"человек не найден: кадров {frames}, точек {len(candidates)}, "
                f"трек ({track.point[0]:.2f}, {track.point[1]:.2f}), точки {_places(candidates)}"
                f"{_likeness(track, candidates)}, посторонние {_places(strangers)}"
            )
        self._search(before, track)

    def goal(self, robot: ap.Vec2, track: fl.Track, plan: ap.ApproachPlan) -> None:
        """Цель ушла в Nav2."""
        self.counts[f"goal_{plan.option}"] += 1
        self._line(
            f"робот ({robot[0]:.2f}, {robot[1]:.2f}) человек ({track.point[0]:.2f}, {track.point[1]:.2f}) "
            f"v=({track.velocity[0]:.2f}, {track.velocity[1]:.2f}) "
            f"цель ({plan.goal[0]:.2f}, {plan.goal[1]:.2f}) {plan.option}{_likeness(track, [track.last])}"
        )

    def summary(self) -> Dict[str, Any]:
        """Поля данных исхода."""
        goals = sum(count for name, count in self.counts.items() if name.startswith("goal_"))
        return {
            "followed_s": round(self.followed_s(), 1),
            "goal_updates": goals,
            "follow_counts": dict(self.counts),
        }

    def _search(self, before: fl.Track, track: fl.Track) -> None:
        """Он скрылся, нашёлся или робот осматривается: на стенде и на полу видно, где и куда."""
        if track.course is None and before.course is not None:
            self._log(f"🧍 нашёлся у ({track.point[0]:.2f}, {track.point[1]:.2f})")
        if track.course is not None and before.course is None:
            self._log(
                f"🧍 скрылся у ({before.point[0]:.2f}, {before.point[1]:.2f}), шёл на "
                f"{math.degrees(track.course):.0f}° - ищу у ({track.point[0]:.2f}, {track.point[1]:.2f})"
            )
        if track.looks and track.looks != before.looks:
            self._log(f"🧍 осматриваюсь: {math.degrees(ap.wrap(track.looks[0])):.0f}°")

    def _line(self, line: str) -> None:
        now = self._clock()
        if now - self._logged_at >= LOG_PERIOD_S:
            self._logged_at = now
            self._log(f"🧍 {line}")

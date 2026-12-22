"""Цель снял сторож продвижения: «к точке не пробраться», а не «движение отменили» (rob_box_project#6753).

Живой Nav2 1.5.4: цель за стеной, которой нет на карте, - робот бродил до срока 200 с. Наблюдатель продвижения в
``followpath_watchdog`` (rob_box_project#6803) снимает такую цель; Nav2 отвечает CANCELED, и тул навигации
(rob_box_mcp_tools) отдаст вид исхода ``goal_stalled`` вместо ``canceled``. Итог звучит и поздним, как у сторожа
локализации (#5379): тишина «о стопе уже сказал стоп» (#5524) - только у ``canceled`` своим стопом.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key
from rob_box_dialog.turn import outcome_phrase
from test_issue_5379_localization_guard import _trips
from test_issue_5632_long_trips import POINT, SNAP, TRIP, WINDOW_S

STALLED = {"outcome": kn.NAV_GOAL_STALLED, "reason": kn.NAV_GOAL_STALLED, "target": POINT}


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


def test_stalled_goal_is_a_failure_kind_with_its_own_words():
    assert kn.NAV_GOAL_STALLED == "goal_stalled"
    assert kn.NAV_GOAL_STALLED in kn.NAV_FAILURE_OUTCOMES
    assert kn.NAV_FAILED.key({kn.NAV_OUTCOME_FIELD: kn.NAV_GOAL_STALLED}) == "motion.not_reached.goal_stalled"


def test_trip_stopped_by_the_progress_watcher_is_said_late_with_the_reason():
    async def scenario():
        trips = _trips({"navigate_to_waypoint": ("rejected", STALLED)})
        await trips.executor.run([TRIP], SNAP, "t1")
        trips.release()
        await asyncio.sleep(WINDOW_S * 2)
        return trips

    trips = asyncio.run(scenario())
    assert trips.quiet == [], "сторож продвижения - не стоп агента: молчать не о чем"
    [late] = trips.late
    assert outcome_phrase([late]) == f"Не доехал до точки {POINT}: к ней не пробраться — остановился."


def test_move_without_a_point_says_why_without_slots():
    """Подъезд к человеку и шаг на метр - без точки: фраза класса ``motion.rejected.goal_stalled``, слотов нет."""
    result = ActionResult("turn-1", 0, "personality", kn.MOVE_DIRECTION_TOOL, kn.TOOL_CLASSES[kn.MOVE_DIRECTION_TOOL],
                          "rejected", kn.NAV_GOAL_STALLED,
                          {"outcome": kn.NAV_GOAL_STALLED, "direction": "вперёд", "distance": 1.0})
    assert phrase_key(result) == "motion.rejected.goal_stalled"
    assert phrase_from_result(result).text == "Не доехал: к точке не пробраться — остановился."
    (variant,) = phrases.catalog()["motion.rejected.goal_stalled"]
    assert "{" not in variant

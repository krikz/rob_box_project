"""Цель снял сторож локализации: «потерял карту, стою», а не «движение отменили» (rob_box_project#5379).

Сторож (#5912) отменяет цель, когда робот потерял, где он на карте. Nav2 отвечает CANCELED, и тул навигации отдавал
``outcome=canceled`` - робот говорил «Не доехал до точки …: движение отменили.», хотя никто ничего не отменял. Тул
(rob_box_mcp_tools) теперь отдаёт вид исхода ``localization_guard``, если за поездку сторож объявил «потерян». Этот
итог звучит и поздним: тишина «о стопе уже сказал стоп» (#5524) - только у ``canceled`` своим стопом.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.command import ToolCall
from rob_box_dialog.execute import Executor
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key
from rob_box_dialog.turn import outcome_phrase
from test_issue_5632_long_trips import POINT, SNAP, TRIP, WINDOW_S, Trips

GUARDED = {"outcome": kn.NAV_LOCALIZATION_GUARD, "reason": kn.NAV_LOCALIZATION_GUARD, "target": POINT}
STOP = ToolCall(kn.STOP_TOOL, {})
STOPPED = ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_CONFIRMED})


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


def _trips(outcomes):
    trips = Trips(outcomes)
    trips.quiet = []
    trips.executor = Executor(trips.send, on_late=trips.late.append, epoch=lambda: trips.epoch(),
                              on_quiet=trips.quiet.append)
    return trips


def test_guard_is_a_failure_kind_with_its_own_words():
    assert kn.NAV_LOCALIZATION_GUARD in kn.NAV_FAILURE_OUTCOMES
    assert kn.NAV_FAILED.key({kn.NAV_OUTCOME_FIELD: kn.NAV_LOCALIZATION_GUARD}) == "motion.not_reached.localization_guard"


def test_trip_stopped_by_the_guard_is_said_late_with_the_reason():
    async def scenario():
        trips = _trips({"navigate_to_waypoint": ("rejected", GUARDED)})
        await trips.executor.run([TRIP], SNAP, "t1")
        trips.release()
        await asyncio.sleep(WINDOW_S * 2)
        return trips

    trips = asyncio.run(scenario())
    assert trips.quiet == [], "сторож - не стоп агента: молчать не о чем"
    [late] = trips.late
    assert outcome_phrase([late]) == f"Не доехал до точки {POINT}: потерял, где нахожусь на карте, — стою."


def test_guard_outcome_is_said_even_after_the_agents_own_stop():
    """Человек сказал «стой», а цель к тому времени уже снял сторож: причина остановки - потеря карты, её и сказать."""
    async def scenario():
        trips = _trips({"navigate_to_waypoint": ("rejected", GUARDED), kn.STOP_TOOL: STOPPED})
        await trips.executor.run([TRIP], SNAP, "t1")
        await trips.executor.run([STOP], SNAP, "t2")
        trips.release()
        await asyncio.sleep(WINDOW_S * 2)
        return trips

    trips = asyncio.run(scenario())
    assert [result.data[kn.NAV_OUTCOME_FIELD] for result in trips.late] == [kn.NAV_LOCALIZATION_GUARD]
    assert trips.quiet == []



# -- «вперёд на метр» (move_direction): точки нет, фраза класса motion.rejected.<причина> (просьба vector 16.12) ------

LOST_REASONS = [
    (kn.NAV_LOCALIZATION_GUARD, "Не доехал: потерял, где нахожусь на карте, — стою."),
    ("localization_lost", "Не уверен, что доехал: потерял, где нахожусь на карте."),
]


@pytest.mark.parametrize("reason, said", LOST_REASONS)
def test_move_direction_without_the_map_says_why(reason, said):
    """Сторож снял цель «вперёд на метр» (Nav2: CANCELED) - не «движение отменили» и не «Не могу поехать.»."""
    result = ActionResult("turn-1", 0, "personality", kn.MOVE_DIRECTION_TOOL, kn.TOOL_CLASSES[kn.MOVE_DIRECTION_TOOL],
                          "rejected", reason, {"outcome": reason, "direction": "вперёд", "distance": 1.0})
    assert phrase_key(result) == f"motion.rejected.{reason}"
    assert phrase_from_result(result).text == said


def test_class_phrases_of_lost_localization_have_no_slots():
    """Фраза класса звучит у тула движения без точки: слотов в ней быть не может."""
    for reason, _said in LOST_REASONS:
        (variant,) = phrases.catalog()[f"motion.rejected.{reason}"]
        assert "{" not in variant

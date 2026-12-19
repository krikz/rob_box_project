"""rob_box_project#6137: «повернись налево на 50 градусов» — после поворота «Повернулся.», а не «Приехал.».

Стенд HIL 17.12.2026: ``move_direction`` поворачивал робота на месте, а итог звучал фразой класса движения
«Приехал.». Тул (#6138) кладёт в данные исхода ``kind=turn|move`` и ``turn_deg``; фразу выбирает код по данным
(ADR-0148, ``knowledge.TOOL_PHRASES``): поворот — ``motion.turned``, езда и отказы — ключи класса, как раньше.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key


def _result(status, reason=None, **data):
    return ActionResult("turn-1", 0, "personality", kn.MOVE_DIRECTION_TOOL, kn.TOOL_CLASSES[kn.MOVE_DIRECTION_TOOL],
                        status, reason, data)


def test_turn_in_place_says_turned():
    result = _result("done", direction="налево", angle=50, kind="turn", turn_deg=50.0)
    assert phrase_key(result) == "motion.turned"
    assert phrase_from_result(result).text == "Повернулся."


@pytest.mark.parametrize("data", [
    {"direction": "вперёд", "distance": 1.0, "kind": "move"},
    {"direction": "вперёд", "distance": 1.0},  # старый тул без kind
])
def test_drive_still_says_arrived(data):
    result = _result("done", **data)
    assert phrase_key(result) == "motion.done"
    assert phrase_from_result(result).text == "Приехал."


def test_refused_turn_keeps_the_class_reason():
    result = _result("rejected", "lock_held", outcome="lock_held", direction="налево", kind="turn")
    assert phrase_key(result) == "motion.rejected.lock_held"

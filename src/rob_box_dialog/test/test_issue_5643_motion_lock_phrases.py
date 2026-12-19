"""rob_box_project#5643: «вперёд на метр» при занятом руле называет причину, а не общее «Не могу поехать.».

Стенд 13.12.2026: руль у оператора (``/teleop_lock`` = True), ``twist_mux`` глушит ``cmd_vel``. Тулы движения отказывают
до цели с причиной ``lock_held`` / ``lock_unknown`` (``rob_box_mcp_tools.tools.navigation``). У поездки к точке и по
координатам фразы были (``motion.not_reached.lock_*``, с точкой), у ``move_direction`` точки нет - ключ класса
``motion.rejected.<причина>``, и без строк каталога звучало общее «Не могу поехать.».
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key


def _result(tool, reason, **data):
    return ActionResult("turn-1", 0, "personality", tool, kn.TOOL_CLASSES[tool], "rejected", reason,
                        {"outcome": reason, **data})


@pytest.mark.parametrize("reason, said", [
    ("lock_held", "Руль занят, не поеду."),
    ("lock_unknown", "Не вижу замок, не поеду."),
])
def test_move_direction_refused_by_the_lock_says_why(reason, said):
    result = _result(kn.MOVE_DIRECTION_TOOL, reason, direction="вперёд", distance=1.0)
    assert phrase_key(result) == f"motion.rejected.{reason}"
    utterance = phrase_from_result(result)
    assert utterance.text == said and utterance.emotion == "sad"


@pytest.mark.parametrize("reason, said", [
    ("lock_held", "Руль занят, не поеду к точке кухня."),
    ("lock_unknown", "Не вижу замок, не поеду к точке кухня."),
])
@pytest.mark.parametrize("tool", ["navigate_to_waypoint", "navigate_to_coordinates"])
def test_trip_to_a_point_keeps_its_phrase_with_the_point(tool, reason, said):
    result = _result(tool, reason, target="кухня")
    assert phrase_key(result) == f"motion.not_reached.{reason}"
    assert phrase_from_result(result).text == said


def test_lock_reasons_of_the_class_have_no_slots():
    """Фраза класса звучит у любого тула движения без точки: слотов в ней быть не может."""
    for reason in ("lock_held", "lock_unknown"):
        (variant,) = phrases.catalog()[f"motion.rejected.{reason}"]
        assert "{" not in variant

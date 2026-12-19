"""Событие хода ``action`` разворота к людям несёт счёт гостей (rob_box_project#6270, мостик `vector4` 19.12.2026).

Экскурсия на «ГОЛОВЕ» видна шагами («✓ столовая / ▶ поворот к людям / · аудитория 101»), а сколько гостей робот
насчитал после поворота - нет; это главное «дошли ли все» (правило ``tour``). Поле ``group`` {seen, expected}.
"""

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import ToolCall
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.turn import action_data

FACE = kn.FACE_GROUP_TOOL


def result(data, status="done", tool=FACE):
    return ActionResult("t1/0", 0, "personality", tool, kn.TOOL_CLASSES[tool], status, None, data)


def test_the_turn_to_people_tells_how_many_guests_of_how_many():
    """Данные тула со стенда 19.12.2026 13:48Z: ``expected`` 2, в группе 1, рядом посторонних нет."""
    data = {"expected": 2, "people": 1, "source": "lidar", "group": 1, "group_deg": [-2]}
    event = action_data(ToolCall(FACE, {"expected": 2}), result(data))
    assert event["group"] == {"seen": 1, "expected": 2}
    assert event["tool"] == FACE and event["status"] == "done"


def test_without_the_expected_number_only_the_count():
    event = action_data(ToolCall(FACE, {}), result({"people": 3, "group": 3}))
    assert event["group"] == {"seen": 3, "expected": None}


def test_no_count_no_field():
    assert "group" not in action_data(ToolCall(FACE, {"expected": 2}), result({"expected": 2}, status="rejected"))
    assert "group" not in action_data(ToolCall("play_animation", {}), result({"group": 2}, tool="play_animation"))

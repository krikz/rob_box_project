"""#5705: «едь в столовую» - это точка «столовая», а не «Не знаю точку столовую».

``navigate_to_waypoint`` искал точку по точному имени, а человек называет место в падеже и с предлогом. Имена ниже -
подписи этажа симулятора (HIL-реестр, карта «этаж полный»): на них владелец и будет говорить, куда ехать.
"""

import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import waypoint_names
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.waypoint_store import WaypointStore

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"

#: Подписи точек этажа (src/rob_box_sim/worlds/building.goals.yaml) с координатами.
FLOOR = {
    "холл": (0.0, 0.0), "вход": (-7.0, 0.0), "вахта": (-2.0, -4.2), "аудитория 101": (5.6, 2.6),
    "столовая": (6.0, -2.6), "аудитория 102": (13.35, 2.6), "деканат": (15.1, -2.6), "кафедра": (19.075, 2.6),
    "библиотека": (20.15, -2.6), "санузел": (25.075, -2.6), "лестница": (26.0, 2.6),
    **{f"аудитория {number}": (29.0 + 4.0 * (number - 201), 2.6) for number in range(201, 207)},
    **{f"аудитория {number}": (29.0 + 4.0 * (number - 207), -2.6) for number in range(207, 213)},
    "конец коридора": (50.5, 0.0),
}

RESOLVED = [
    # как в реестре: регистр, кавычки и точка - не помеха
    ("столовая", "столовая"), ("Столовая", "столовая"), ("«Столовая».", "столовая"), ("аудитория 101", "аудитория 101"),
    ("конец-коридора", "конец коридора"),
    # падежи
    ("холла", "холл"), ("холлу", "холл"), ("холле", "холл"), ("холлом", "холл"),
    ("входа", "вход"), ("входу", "вход"), ("входе", "вход"), ("входом", "вход"),
    ("вахту", "вахта"), ("вахте", "вахта"), ("вахты", "вахта"), ("вахтой", "вахта"),
    ("столовую", "столовая"), ("столовой", "столовая"),
    ("деканата", "деканат"), ("деканату", "деканат"), ("деканате", "деканат"), ("деканатом", "деканат"),
    ("кафедру", "кафедра"), ("кафедре", "кафедра"), ("кафедры", "кафедра"), ("кафедрой", "кафедра"),
    ("библиотеку", "библиотека"), ("библиотеке", "библиотека"), ("библиотеки", "библиотека"),
    ("библиотекой", "библиотека"),
    ("санузла", "санузел"), ("санузлу", "санузел"), ("санузле", "санузел"), ("санузлом", "санузел"),
    ("лестницу", "лестница"), ("лестнице", "лестница"), ("лестницы", "лестница"), ("лестницей", "лестница"),
    ("конца коридора", "конец коридора"), ("концу коридора", "конец коридора"), ("конце коридора", "конец коридора"),
    ("аудиторию 101", "аудитория 101"), ("аудитории 102", "аудитория 102"), ("аудиторией 212", "аудитория 212"),
    # предлог и слово «точка» перед именем
    ("в столовую", "столовая"), ("к лестнице", "лестница"), ("на вахту", "вахта"), ("ко входу", "вход"),
    ("до конца коридора", "конец коридора"), ("в точку столовая", "столовая"), ("к точке холл", "холл"),
    ("точка деканат", "деканат"), ("в аудиторию 205", "аудитория 205"),
    # порядок слов, связка «номер», один номер
    ("101 аудитория", "аудитория 101"), ("в аудиторию номер 101", "аудитория 101"), ("в 101", "аудитория 101"),
    ("207", "аудитория 207"),
]

NOT_RESOLVED = [
    "", "   ", "кухня", "зал",                       # такой точки нет
    "аудитория 103", "103", "10", "1011",            # номер сравнивается только точно
    "аудитория", "в аудиторию", "коридор",           # часть имени без номера - не выбор
    "кабинет 101",                                   # номер тот, слово другое
    "столовка", "входная", "холм",                   # похожее слово - не то же слово
]


@pytest.mark.unit
@pytest.mark.parametrize("said, name", RESOLVED)
def test_said_name_is_the_registry_point(said, name):
    assert waypoint_names.resolve(said, FLOOR) == waypoint_names.Match(name)


@pytest.mark.unit
@pytest.mark.parametrize("said", NOT_RESOLVED)
def test_no_such_point_is_not_guessed(said):
    assert waypoint_names.resolve(said, FLOOR).name is None


@pytest.mark.unit
def test_every_floor_point_is_itself_and_only_itself():
    for name in FLOOR:
        assert waypoint_names.resolve(name, FLOOR) == waypoint_names.Match(name)
        others = [other for other in FLOOR if other != name]
        assert waypoint_names.resolve(name, others).name is None, f"«{name}» принята за другую точку"


@pytest.mark.unit
def test_two_fitting_points_are_named_and_none_is_chosen():
    assert waypoint_names.resolve("залу", ["зал", "зала"]) == waypoint_names.Match(None, ("зал", "зала"))
    assert waypoint_names.resolve("зал", ["зал", "зала"]) == waypoint_names.Match("зал"), "точное имя - без спора"
    assert waypoint_names.resolve("в 2", ["аудитория 2", "этаж 2"]) == waypoint_names.Match(
        None, ("аудитория 2", "этаж 2")
    )
    assert waypoint_names.resolve("этаж 2", ["аудитория 2", "этаж 2"]) == waypoint_names.Match("этаж 2")


@pytest.mark.unit
def test_room_number_with_a_letter_is_another_room():
    rooms = ["аудитория 201", "аудитория 201а"]
    assert waypoint_names.resolve("в аудиторию 201", rooms) == waypoint_names.Match("аудитория 201")
    assert waypoint_names.resolve("в 201а", rooms) == waypoint_names.Match("аудитория 201а")
    assert waypoint_names.resolve("201", rooms) == waypoint_names.Match("аудитория 201")


@pytest.mark.unit
def test_yo_and_ye_are_one_letter():
    assert waypoint_names.resolve("в темную комнату", ["тёмная комната"]) == waypoint_names.Match("тёмная комната")
    assert waypoint_names.resolve("к ёлке", ["елка"]) == waypoint_names.Match("елка")


@pytest.mark.unit
def test_lead_word_that_is_part_of_the_name_stays():
    assert waypoint_names.resolve("к точке сбора", ["точка сбора"]) == waypoint_names.Match("точка сбора")
    assert waypoint_names.resolve("на место сбора", ["место сбора"]) == waypoint_names.Match("место сбора")


@pytest.mark.unit
def test_latin_and_short_names_match_only_as_written():
    names = ["Kitchen", "a1", "а", "юг"]
    assert waypoint_names.resolve("KITCHEN", names) == waypoint_names.Match("Kitchen")
    assert waypoint_names.resolve("на точку а", names) == waypoint_names.Match("а")
    assert waypoint_names.resolve("a", names).name is None
    assert waypoint_names.resolve("ая", names).name is None, "однобуквенное имя падежей не имеет"


@pytest.mark.unit
@pytest.mark.parametrize(
    "left, right, same",
    [
        ("конец", "конца", True), ("санузел", "санузлом", True), ("угол", "углу", True), ("дверь", "дверью", True),
        ("музей", "музея", True), ("синий", "синего", True), ("большой", "большому", True),
        ("зал", "зола", False), ("зал", "залив", False), ("холл", "холм", False), ("конь", "конец", False),
        ("кафе", "кафедра", False), ("декан", "деканат", False), ("вход", "входной", False),
        ("библиотека", "библиотекарь", False), ("столовая", "столы", False), ("вахта", "вахтер", False),
        ("101", "102", False), ("101", "101", True), ("а1", "а", False),
    ],
)
def test_same_word(left, right, same):
    assert waypoint_names.same_word(left, right) is same
    assert waypoint_names.same_word(right, left) is same


# ---------------------------------------------------------------- тул поездки


@pytest.fixture
def nav(monkeypatch):
    for name in (
        "rclpy", "rclpy.action", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "action_msgs", "action_msgs.srv", "action_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    monkeypatch.delitem(sys.modules, "rob_box_mcp_tools.tools.navigation", raising=False)
    spec = importlib.util.spec_from_file_location(
        "rob_box_mcp_tools.tools.navigation", _PKG / "tools" / "navigation.py"
    )
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def floor():
    store = WaypointStore(db_path=":memory:")
    for name, (x, y) in FLOOR.items():
        store.save_waypoint(name, x, y, 0.0, frame_id="map")
    yield store
    store.close()


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


class _NavClient:
    """Фейк Nav2: принимает цель, запоминает её и отвечает успехом."""

    def __init__(self):
        self.goals = []
        self._handle = types.SimpleNamespace(
            accepted=True,
            get_result_async=lambda: _Future(types.SimpleNamespace(status=ao.GOAL_STATUS_SUCCEEDED)),
            cancel_goal_async=lambda: None,
        )

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        return _Future(self._handle)


def _drive(nav, store, said):
    client = _NavClient()
    tool = nav.NavigateToWaypointTool.__new__(nav.NavigateToWaypointTool)
    tool.node = MagicMock()
    tool.nav_client = client
    tool.waypoint_store = store
    tool.controller_halt = lambda reason, rounds=2: ao.CANCEL_NO_ACTIVE_GOAL
    return tool.execute(said), client.goals, tool


def _logged(tool):
    return [str(call.args[0]) for call in tool.node.get_logger().info.call_args_list]


@pytest.mark.unit
@pytest.mark.parametrize(
    "said, name",
    [("столовую", "столовая"), ("в аудиторию 101", "аудитория 101"), ("к концу коридора", "конец коридора")],
)
def test_tool_drives_to_the_point_the_person_named(nav, floor, said, name):
    result, goals, tool = _drive(nav, floor, said)
    assert result.success is True
    assert len(goals) == 1
    position = goals[0].pose.pose.position
    assert (position.x, position.y) == pytest.approx(FLOOR[name])
    assert result.data[kn.NAV_TARGET_FIELD] == name, "в исходе - имя из реестра, его робот и назовёт"
    assert result.data["waypoint"] == name
    assert any(f"'{said}'" in line and f"'{name}'" in line for line in _logged(tool)), "подмена имени видна в журнале"


@pytest.mark.unit
def test_tool_takes_the_exact_name_without_matching(nav, floor, monkeypatch):
    def never(*_args, **_kwargs):
        raise AssertionError("точное имя не сопоставляется")

    monkeypatch.setattr(nav.waypoint_names, "resolve", never)
    result, goals, _tool = _drive(nav, floor, "Столовая")
    assert result.success is True and len(goals) == 1


@pytest.mark.unit
@pytest.mark.parametrize("said", ["кухню", "аудиторию 103", "аудиторию"])
def test_tool_refuses_an_unknown_point_and_does_not_move(nav, floor, said):
    result, goals, _tool = _drive(nav, floor, said)
    assert result.success is False and goals == []
    assert result.error == f"Неизвестная точка '{said}'"
    assert result.message.startswith("Доступные точки: ") and "столовая" in result.message
    assert result.data[kn.NAV_OUTCOME_FIELD] == kn.NAV_UNKNOWN_TARGET
    assert result.data[kn.NAV_TARGET_FIELD] == said, "в отказе - слово человека, а не догадка"


@pytest.mark.unit
def test_tool_refuses_when_two_points_fit(nav):
    store = WaypointStore(db_path=":memory:")
    try:
        store.save_waypoint("зал", 1.0, 1.0, 0.0, frame_id="map")
        store.save_waypoint("зала", 9.0, 9.0, 0.0, frame_id="map")
        result, goals, _tool = _drive(nav, store, "к залу")
    finally:
        store.close()
    assert result.success is False and goals == []
    assert result.message == "Подходят несколько точек: зал, зала"
    assert result.data[kn.NAV_OUTCOME_FIELD] == kn.NAV_UNKNOWN_TARGET


@pytest.mark.unit
def test_empty_registry_says_so(nav):
    store = WaypointStore(db_path=":memory:")
    try:
        result, goals, _tool = _drive(nav, store, "в столовую")
    finally:
        store.close()
    assert result.success is False and goals == []
    assert result.message == "Доступные точки: нет сохранённых точек"

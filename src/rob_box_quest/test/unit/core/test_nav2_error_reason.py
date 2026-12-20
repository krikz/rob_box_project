"""Причина отказа Nav2 из итога цели (``error_code``, Nav2 1.5): таблица из ``nav2_msgs`` и её чтение.

Снимок ниже — константы итогов действий ``nav2_msgs`` 1.5.4 (образ Lyrical, 20.12.2026), снятые с самих
классов сообщений: ``dir(Действие.Result)``. Тесты проверяют свойства таблицы, а не её строки по одной.
"""

from __future__ import annotations

import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_quest.core import nav_goal
from rob_box_quest.core.nav_goal import (
    NAV2_ERROR_MSG_MAX_CHARS,
    NAV2_ERROR_SOURCES,
    NAV2_REASON_PREFIX,
    nav2_error_message,
    nav2_error_names,
    nav2_error_reason,
)

NAV2_1_5_RESULT_CONSTANTS: dict[str, dict[str, int]] = {
    "NavigateToPose": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 9000,
        "FAILED_TO_LOAD_BEHAVIOR_TREE": 9001, "TF_ERROR": 9002, "TIMEOUT": 9003,
    },
    "ComputePathToPose": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 200, "INVALID_PLANNER": 201,
        "TF_ERROR": 202, "START_OUTSIDE_MAP": 203, "GOAL_OUTSIDE_MAP": 204, "START_OCCUPIED": 205,
        "GOAL_OCCUPIED": 206, "TIMEOUT": 207, "NO_VALID_PATH": 208,
    },
    "FollowPath": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 100, "INVALID_CONTROLLER": 101,
        "TF_ERROR": 102, "INVALID_PATH": 103, "PATIENCE_EXCEEDED": 104, "FAILED_TO_MAKE_PROGRESS": 105,
        "NO_VALID_CONTROL": 106, "CONTROLLER_TIMED_OUT": 107, "TIMEOUT": 108,
    },
    "SmoothPath": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 500, "INVALID_SMOOTHER": 501,
        "TIMEOUT": 502, "SMOOTHED_PATH_IN_COLLISION": 503, "FAILED_TO_SMOOTH_PATH": 504, "INVALID_PATH": 505,
    },
    "Spin": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 700, "TIMEOUT": 701, "TF_ERROR": 702,
        "COLLISION_AHEAD": 703,
    },
    "BackUp": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 710, "TIMEOUT": 711, "TF_ERROR": 712,
        "INVALID_INPUT": 713, "COLLISION_AHEAD": 714,
    },
    "DriveOnHeading": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 720, "TIMEOUT": 721, "TF_ERROR": 722,
        "COLLISION_AHEAD": 723, "INVALID_INPUT": 724,
    },
    "Wait": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 740, "TIMEOUT": 741,
    },
    "AssistedTeleop": {
        "NONE": 0, "GOAL_REJECTED": 1, "SEND_GOAL_FAILURE": 2, "UNKNOWN": 730, "TIMEOUT": 731, "TF_ERROR": 732,
    },
    "ComputePathThroughPoses": {
        "ALL_GOALS": -1, "LAST_REACHED_INDEX__DEFAULT": -1, "NONE": 0, "GOAL_REJECTED": 1,
        "SEND_GOAL_FAILURE": 2, "UNKNOWN": 300, "INVALID_PLANNER": 301, "TF_ERROR": 302,
        "START_OUTSIDE_MAP": 303, "GOAL_OUTSIDE_MAP": 304, "START_OCCUPIED": 305, "GOAL_OCCUPIED": 306,
        "TIMEOUT": 307, "NO_VALID_PATH": 308, "NO_VIAPOINTS_GIVEN": 309,
    },
    "DockRobot": {
        "ERROR_CODE__DEFAULT": 0, "NONE": 0, "NUM_RETRIES__DEFAULT": 0, "GOAL_REJECTED": 1,
        "SEND_GOAL_FAILURE": 2, "DOCK_NOT_IN_DB": 901, "DOCK_NOT_VALID": 902, "FAILED_TO_STAGE": 903,
        "FAILED_TO_DETECT_DOCK": 904, "FAILED_TO_CONTROL": 905, "FAILED_TO_CHARGE": 906, "TIMEOUT": 907,
        "UNKNOWN": 999,
    },
    "FollowObject": {
        "ERROR_CODE__DEFAULT": 0, "NONE": 0, "NUM_RETRIES__DEFAULT": 0, "GOAL_REJECTED": 1,
        "SEND_GOAL_FAILURE": 2, "TF_ERROR": 901, "FAILED_TO_DETECT_OBJECT": 902, "FAILED_TO_CONTROL": 903,
        "TIMEOUT": 904, "UNKNOWN": 999,
    },
}

#: Коды, которые ставит не сервер, а узел дерева поведения: у всех действий они под одним именем.
SHARED_CODES = {1: "goal_rejected", 2: "send_goal_failure"}


def _result_class(constants: dict[str, int]) -> type:
    """Класс итога, как его делает rosidl: константы — атрибуты класса, рядом служебные имена."""
    members: dict[str, object] = dict(constants)
    members["SLOT_TYPES"] = ()
    members["_fields_and_field_types"] = {"error_code": "uint16", "error_msg": "string"}
    members["get_fields_and_field_types"] = classmethod(lambda cls: dict(cls._fields_and_field_types))
    return type("Result", (), members)


def _actions(constants_by_action: dict[str, dict[str, int]]) -> SimpleNamespace:
    """Модуль ``nav2_msgs.action``: по классу действия с вложенным ``Result``."""
    return SimpleNamespace(
        **{name: SimpleNamespace(Result=_result_class(constants)) for name, constants in constants_by_action.items()}
    )


@pytest.fixture()
def table() -> dict[int, str]:
    return nav2_error_names(_actions(NAV2_1_5_RESULT_CONSTANTS))


def test_every_error_code_of_a_tracked_action_gets_a_reason_named_by_source_and_constant(table):
    checked = 0
    for action_name, source in NAV2_ERROR_SOURCES:
        for constant, code in NAV2_1_5_RESULT_CONSTANTS[action_name].items():
            if code <= 0 or code in SHARED_CODES:
                continue
            assert table[code] == f"nav2_error_{source}_{constant.lower()}", (action_name, constant)
            checked += 1
    # Все коды серверов Nav2 1.5.4, которые может вернуть цель «доехать до точки».
    assert checked == 47


def test_the_reasons_an_operator_meets_most_are_spelled_as_documented(table):
    """Опора для клиента: под эти имена в мостике есть русский текст (nav/nav_state.ts)."""
    assert table[208] == "nav2_error_planner_no_valid_path"
    assert table[206] == "nav2_error_planner_goal_occupied"
    assert table[105] == "nav2_error_controller_failed_to_make_progress"
    assert table[106] == "nav2_error_controller_no_valid_control"
    assert table[9002] == "nav2_error_navigator_tf_error"


def test_codes_every_action_declares_under_one_name_carry_no_source(table):
    for code, name in SHARED_CODES.items():
        assert table[code] == f"nav2_error_{name}"


def test_none_defaults_and_service_members_are_not_reasons(table):
    assert 0 not in table
    assert all(code > 0 for code in table)
    assert not any("default" in reason or "slot" in reason for reason in table.values())


def test_reasons_are_unique_and_safe_for_the_wire(table):
    reasons = list(table.values())
    assert len(set(reasons)) == len(reasons)
    for reason in reasons:
        assert re.fullmatch(r"nav2_error_[a-z0-9]+(_[a-z0-9]+)*", reason), reason
        assert reason.startswith(NAV2_REASON_PREFIX)


def test_actions_outside_the_goal_tree_do_not_leak_into_the_table(table):
    tracked = {name for name, _ in NAV2_ERROR_SOURCES}
    for action_name, constants in NAV2_1_5_RESULT_CONSTANTS.items():
        if action_name in tracked:
            continue
        own_codes = {code for code in constants.values() if code > 2}
        assert own_codes and not own_codes & set(table), action_name


def test_a_code_that_two_actions_name_differently_is_left_to_the_number(monkeypatch):
    """901 у ``DockRobot`` — «дока нет в базе», у ``FollowObject`` — «нет TF»: имя выдумывать нельзя."""
    monkeypatch.setattr(nav_goal, "NAV2_ERROR_SOURCES", (("DockRobot", "dock"), ("FollowObject", "follow")))
    table = nav2_error_names(_actions(NAV2_1_5_RESULT_CONSTANTS))
    assert 901 not in table
    assert nav2_error_reason(SimpleNamespace(error_code=901), table) == "nav2_error_901"
    # Один код под одним именем у обоих — имя без источника; код одного действия — с источником.
    assert table[999] == "nav2_error_unknown"
    assert table[906] == "nav2_error_dock_failed_to_charge"


def test_a_positive_default_of_another_field_is_not_an_error_code(monkeypatch):
    """rosidl кладёт рядом с кодами значения полей по умолчанию (``ИМЯ__DEFAULT``); положительное — не код."""
    monkeypatch.setattr(nav_goal, "NAV2_ERROR_SOURCES", (("Spin", "spin"),))
    actions = _actions({"Spin": {"NONE": 0, "TIMEOUT": 701, "MAX_RETRIES__DEFAULT": 3}})
    assert nav2_error_names(actions) == {701: "nav2_error_spin_timeout"}


def test_nav2_without_error_codes_gives_an_empty_table():
    """Nav2 Humble: итог действий — ``std_msgs/Empty``, констант нет."""
    humble = _actions({name: {} for name, _ in NAV2_ERROR_SOURCES})
    assert nav2_error_names(humble) == {}
    assert nav2_error_names(SimpleNamespace()) == {}
    assert nav2_error_names(SimpleNamespace(NavigateToPose=SimpleNamespace())) == {}


@pytest.mark.parametrize(
    ("result", "expected"),
    [
        (SimpleNamespace(error_code=208, error_msg="no valid path"), "nav2_error_planner_no_valid_path"),
        (SimpleNamespace(error_code=1), "nav2_error_goal_rejected"),
        (SimpleNamespace(error_code=4242), "nav2_error_4242"),
        (SimpleNamespace(error_code=0, error_msg=""), None),
        (SimpleNamespace(result=None), None),  # итог Nav2 Humble: поля кода нет
        (SimpleNamespace(error_code=None), None),
        (SimpleNamespace(error_code=True), None),
        (SimpleNamespace(error_code="208"), None),
        (None, None),
    ],
)
def test_reason_is_read_from_the_result_error_code(table, result, expected):
    assert nav2_error_reason(result, table) == expected


def test_reason_without_a_table_is_still_the_number():
    assert nav2_error_reason(SimpleNamespace(error_code=105), {}) == "nav2_error_105"


def test_error_message_is_one_line_and_bounded():
    assert nav2_error_message(SimpleNamespace(error_msg="Failed to make\n  progress\t now ")) == (
        "Failed to make progress now"
    )
    long_message = "x" * (NAV2_ERROR_MSG_MAX_CHARS + 50)
    shortened = nav2_error_message(SimpleNamespace(error_msg=long_message))
    assert len(shortened) == NAV2_ERROR_MSG_MAX_CHARS
    assert shortened.endswith("…")
    exact = "y" * NAV2_ERROR_MSG_MAX_CHARS
    assert nav2_error_message(SimpleNamespace(error_msg=exact)) == exact


@pytest.mark.parametrize(
    "result",
    [None, SimpleNamespace(), SimpleNamespace(error_msg=None), SimpleNamespace(error_msg=7)],
)
def test_error_message_is_empty_when_nav2_gave_none(result):
    assert nav2_error_message(result) == ""


# --- Имена причин у сервера и русский текст у мостика — одна таблица на двоих ----------------------

NAV_STATE_TS = Path(__file__).resolve().parents[3] / "webxr_client" / "src" / "nav" / "nav_state.ts"
#: На чьи коды у мостика обязан быть русский текст: эти трое отвечают оператору на «почему не поехал».
SOURCES_WITH_OPERATOR_TEXT = ("navigator", "planner", "controller")


def _client_reason_texts() -> dict[str, str]:
    """Причины с русским текстом из таблицы клиента (``REASON_TEXT``): строки ``имя: "текст"``."""
    source = NAV_STATE_TS.read_text(encoding="utf-8")
    block = re.search(r"^const REASON_TEXT: Record<string, string> = \{$(.*?)^\};$", source, re.DOTALL | re.MULTILINE)
    assert block is not None, "в nav_state.ts нет таблицы REASON_TEXT — сверять причины не с чем"
    return dict(re.findall(r'^\s+([a-z0-9_]+): "([^"]+)",?$', block.group(1), re.MULTILINE))


def test_client_knows_the_same_reason_prefix():
    source = NAV_STATE_TS.read_text(encoding="utf-8")
    declared = re.search(r'^export const NAV2_ERROR_PREFIX = "([a-z0-9_]+)";$', source, re.MULTILINE)
    assert declared is not None, "в nav_state.ts нет NAV2_ERROR_PREFIX"
    assert declared.group(1) == NAV2_REASON_PREFIX


def test_every_nav2_reason_the_bridge_translates_is_one_the_server_can_send(table):
    """Опечатка в имени причины на клиенте молча увела бы строку в запасной вид — ловим её здесь."""
    translated = {reason for reason in _client_reason_texts() if reason.startswith(NAV2_REASON_PREFIX)}
    assert len(translated) >= 20
    unknown = translated - set(table.values())
    assert not unknown, f"мостик переводит причины, которых сервер не пошлёт: {sorted(unknown)}"


def test_every_code_of_navigator_planner_and_controller_has_operator_text(table):
    texts = _client_reason_texts()
    needed = {
        reason
        for reason in table.values()
        if any(reason.startswith(f"{NAV2_REASON_PREFIX}{source}_") for source in SOURCES_WITH_OPERATOR_TEXT)
    }
    needed |= {f"{NAV2_REASON_PREFIX}{name}" for name in SHARED_CODES.values()}
    assert len(needed) == 4 + 9 + 9 + 2
    missing = needed - set(texts)
    assert not missing, f"у мостика нет русского текста для причин Nav2: {sorted(missing)}"

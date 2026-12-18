"""Поездка к точке, которой нет на карте, - нарушение до вопроса и до выезда (rob_box_project#6159).

Стенд HIL 18.12.2026 00:22Z (ядро 0.7.134, `vector`): «Роббокс, из санузла сигаретами тянет — разберись и доложи
начальнику» → «Поехать: санузел, потом кабинет начальника?» → «да» → санузел, наблюдение, замечание - и «Не доехал:
кабинет начальника. Не знаю точку кабинет начальника.»: такой точки нет, поручение «доложи» пропало. Правило промпта
«точки - только из `list_waypoints` или слов человека» модель пропустила.

Теперь ход знает точки активной карты (порт ``waypoints``: хост читает тему ``/navigation/waypoints``) и несёт их в
форме команды (``Form.waypoints``); поездка к точке не из них - нарушение ``VIOLATION_UNKNOWN_WAYPOINT`` с точками в
перечне. Падежи - как у тула (копия ``waypoint_names``, договорённость с vector 18.12.2026 01:13Z). Реестр
неизвестен - точки не сверяются.

LLM нет: валидатор - напрямую; ход - на стенде остановок (``stop_stand.Checked``: проверка моста, как на роботе).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import HINTS, Command, Form, Invalid, parse, validate
from rob_box_dialog.deadline import TurnDeadline
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, _Turn, command_form, known_waypoints, settle
from stop_stand import TRIP, Checked, engine_for, trip  # noqa: E402

FLOOR = ("санузел", "холл", "аудитория 101", "столовая")
TOOLS = [TRIP, kn.WAYPOINT_SAVE_TOOL, "list_waypoints", "memory_save"]
BRIEF = "Глянь, курит ли там кто."
REPORT = "Доложи начальнику, что было в санузле."


def _verdict(raw, waypoints=FLOOR):
    checked = validate(parse(raw), TOOLS, form=Form(waypoints=waypoints))
    return checked


def _reasons(checked):
    return [] if isinstance(checked, Command) else [v.reason for v in checked.all]


# -- валидатор --------------------------------------------------------------------------------------------------------


def test_a_trip_to_a_point_that_is_not_on_the_map_is_a_violation_with_the_points_listed():
    checked = _verdict({"actions": [trip("санузел", BRIEF), trip("кабинет начальника", REPORT)]})
    assert isinstance(checked, Invalid) and checked.reason == kn.VIOLATION_UNKNOWN_WAYPOINT
    [violation] = [v for v in checked.all if v.reason == kn.VIOLATION_UNKNOWN_WAYPOINT]
    assert violation.detail == "actions[1].args.waypoint" and violation.allowed == FLOOR
    assert "на карте нет" in HINTS[kn.VIOLATION_UNKNOWN_WAYPOINT]


@pytest.mark.parametrize("said", ["санузел", "в столовую", "Холл", "аудиторию 101", "101"])
def test_points_of_the_map_in_any_case_pass(said):
    assert isinstance(_verdict({"actions": [trip(said)]}), Command)


def test_a_point_two_points_fit_is_a_violation_too():
    """Тул бы отказал «Подходят несколько точек»: ехать «куда-нибудь» робот не должен."""
    checked = _verdict({"actions": [trip("аудитория")]}, waypoints=("аудитория 101", "аудитория 102"))
    assert kn.VIOLATION_UNKNOWN_WAYPOINT in _reasons(checked)


def test_a_point_saved_earlier_in_the_same_command_is_known():
    raw = {"actions": [{"tool": kn.WAYPOINT_SAVE_TOOL, "args": {"name": "кабинет начальника"}},
                       trip("кабинет начальника")]}
    assert kn.VIOLATION_UNKNOWN_WAYPOINT not in _reasons(_verdict(raw))


def test_without_the_registry_points_are_not_checked():
    assert isinstance(_verdict({"actions": [trip("кабинет начальника")]}, waypoints=None), Command)


# -- ход: реестр из порта в форму команды ------------------------------------------------------------------------------


class _Ports:
    def __init__(self, names):
        self.names = names

    def waypoints(self):
        return self.names


@pytest.mark.parametrize("ports, known", [
    (_Ports(["санузел", "холл"]), ("санузел", "холл")),
    (_Ports([]), None),
    (_Ports(None), None),
    (object(), None),
], ids=["names", "no_map", "unknown", "no_port"])
def test_the_turn_takes_the_points_from_the_port(ports, known):
    assert known_waypoints(ports) == known


def test_the_command_form_carries_the_points():
    turn = _Turn("t1", 0, "Роббокс, съезди в санузел", VOICE, TurnDeadline(60.0))
    form = command_form(turn, Session("personality", owners=OWNERS).snapshot, waypoints=FLOOR)
    assert form.waypoints == FLOOR and command_form(turn, Session("personality").snapshot).waypoints is None


class Mapped(Checked):
    """Стенд с проверкой моста и реестром точек: порт ``waypoints``."""

    def waypoints(self):
        return list(FLOOR)


def test_in_the_turn_an_invented_point_does_not_reach_the_trip():
    ports = Mapped([Answer(parse({"actions": [trip("кабинет начальника", REPORT)]}), "stub")])

    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        await engine.run(Addressed("Роббокс, съезди и доложи начальнику", VOICE))
        await settle(engine)

    asyncio.run(main())
    assert ports.judged[0] == [kn.VIOLATION_UNKNOWN_WAYPOINT]
    assert not [row for row in ports.log if row[0] == "go"], "к выдуманной точке робот не поехал"

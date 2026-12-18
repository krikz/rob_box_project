"""Поиск человека по имени, которого нет у знакомых, - нарушение до вопроса и до выезда (rob_box_project#6159).

Стенд HIL 18.12.2026 01:29–01:50Z (ядро 0.7.137, `vector`): «Роббокс, из санузла сигаретами тянет — разберись и доложи
начальнику» → «Поехать: санузел, потом начальник?» → «да» → санузел, наблюдение, замечание - и
``find_person(name="начальник")`` → «Не знаю человека по имени начальник»: в план попала роль, а не имя, доклад пропал
вторым шагом вереницы.

Теперь ход знает имена и клички знакомых лиц (порт ``people``: хост читает тему ``/perception/people/names``, vector
#6188) и несёт их в форме команды (``Form.people``); ``find_person``/``approach_person`` с именем не из них - нарушение
``VIOLATION_UNKNOWN_PERSON`` с именами в перечне. Падежи - как у тула (``waypoint_names``). Имён не знаем - не сверяем.

LLM нет: валидатор - напрямую; ход - на стенде остановок (``stop_stand.Checked``: проверка моста, как на роботе). Поиск
знакомого у робота открыт (#6157), в каталоге пакета скрыт - здесь он виден.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import HINTS, Command, Form, Invalid, parse, validate
from rob_box_dialog.deadline import TurnDeadline
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, _Turn, command_form, known_people, registry_label, settle
from stop_stand import TRIP, Checked, engine_for, trip  # noqa: E402

FIND, APPROACH = kn.FIND_TOOL, kn.APPROACH_TOOL
PEOPLE = ("Максим", "Пётр Сергеевич", "Седой усач")
TOOLS = [TRIP, FIND, APPROACH, "memory_search", "memory_save"]
BRIEF = "Глянь, курит ли там кто."
REPORT = "Доложи, что было в санузле."


@pytest.fixture(autouse=True)
def find_visible(monkeypatch):
    """Поиск знакомого у агента, как у робота после открытия (#6157); в каталоге пакета он скрыт."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FIND))


def _verdict(raw, people=PEOPLE):
    return validate(parse(raw), TOOLS, form=Form(people=people))


def _search(name, then=None):
    item = {"tool": FIND, "args": {"name": name}}
    if then:
        item[kn.STOP_BRIEF_FIELD] = then
    return item


# -- валидатор --------------------------------------------------------------------------------------------------------


def test_a_role_instead_of_a_name_is_a_violation_with_the_names_listed():
    checked = _verdict({"actions": [trip("санузел", BRIEF), _search("начальник", REPORT)]})
    assert isinstance(checked, Invalid) and checked.reason == kn.VIOLATION_UNKNOWN_PERSON
    [violation] = [v for v in checked.all if v.reason == kn.VIOLATION_UNKNOWN_PERSON]
    assert violation.detail == "actions[1].args.name" and violation.allowed == PEOPLE
    assert "«начальник»" in HINTS[kn.VIOLATION_UNKNOWN_PERSON]


@pytest.mark.parametrize("raw", [
    {"actions": [_search("Пётр Сергеевич")]},
    {"actions": [_search("Седой усач")]},
    {"actions": [{"tool": APPROACH, "args": {"name": "Максима"}}]},
    {"actions": [{"tool": APPROACH, "args": {}}]},
    {"actions": [trip("санузел", BRIEF), _search("Пётр Сергеевич", REPORT)]},
], ids=["name", "alias", "case", "no_name", "route"])
def test_known_names_and_a_drive_up_without_a_name_pass(raw):
    assert isinstance(_verdict(raw), Command)


def test_without_the_names_nothing_is_checked():
    assert isinstance(_verdict({"actions": [_search("начальник")]}, people=None), Command)


# -- ход: имена из порта в форму команды ------------------------------------------------------------------------------


class _Ports:
    def __init__(self, names):
        self.names = names

    def people(self):
        return self.names


@pytest.mark.parametrize("ports, known", [
    (_Ports(list(PEOPLE)), PEOPLE),
    (_Ports([]), None),
    (_Ports(None), None),
    (object(), None),
], ids=["names", "empty", "unknown", "no_port"])
def test_the_turn_takes_the_names_from_the_port(ports, known):
    assert known_people(ports) == known


def test_the_form_line_of_the_log_says_how_many_points_and_names_the_turn_knows():
    """По строке «форма команды» видно, дошли ли темы реестров до хоста: «?» - не знает."""
    assert registry_label(Form(waypoints=("холл", "санузел"), people=PEOPLE)) == " точки=2 имена=3"
    assert registry_label(Form()) == " точки=? имена=?"


def test_the_command_form_carries_the_names():
    turn = _Turn("t1", 0, "Роббокс, найди Максима", VOICE, TurnDeadline(60.0))
    form = command_form(turn, Session("personality", owners=OWNERS).snapshot, people=PEOPLE)
    assert form.people == PEOPLE and command_form(turn, Session("personality").snapshot).people is None


class Known(Checked):
    """Стенд с проверкой моста и именами знакомых: порт ``people``."""

    def people(self):
        return list(PEOPLE)


def test_in_the_turn_a_role_does_not_reach_the_search():
    ports = Known([Answer(parse({"actions": [trip("санузел", BRIEF), _search("начальник", REPORT)]}), "stub")])

    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        await engine.run(Addressed("Роббокс, съезди в санузел и доложи начальнику", VOICE))
        await settle(engine)

    asyncio.run(main())
    assert ports.judged[0] == [kn.VIOLATION_UNKNOWN_PERSON]
    assert not [row for row in ports.log if row[0] == "go"], "с ролью вместо имени робот не поехал"

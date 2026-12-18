"""Событие хода ``action`` у тулов встречи несёт ``label`` - имя человека (ядро 0.7.153; просьба vector4, KEK
18.12.2026 12:23Z/12:54Z).

Стенд HIL 18.12.2026 11:59Z: «Роббокс, доложи Петру Сергеевичу…» → одиночный ``find_person`` три минуты; экран
«ГОЛОВА» мостика показывал адресата только у шага вереницы, у одиночного тула имени в событии не было. Теперь у тулов
встречи (``knowledge.MEETING_TOOLS``) событие ``action`` несёт ``label`` по правилу подписи шага
(``action_chain.step_label``).
"""

import asyncio

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import ToolCall, parse
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, action_data, settle
from stop_stand import Ports  # noqa: E402

BOSS = "Пётр Сергеевич"


def _result(call, status="pending"):
    return ActionResult("t1/0", 0, "personality", call.tool, kn.TOOL_CLASSES[call.tool], status, None, dict(call.args))


def test_meeting_tools_carry_the_name_as_label():
    for tool in kn.MEETING_TOOLS:
        call = ToolCall(tool, {"name": BOSS})
        data = action_data(call, _result(call))
        assert data["label"] == BOSS and data["tool"] == tool and data["status"] == "pending"


def test_no_name_and_other_tools_have_no_label():
    nameless = ToolCall(kn.APPROACH_TOOL, {})
    trip = ToolCall("navigate_to_waypoint", {"waypoint": "санузел"})
    assert "label" not in action_data(nameless, _result(nameless))
    assert "label" not in action_data(trip, _result(trip))


class Events:
    def __init__(self):
        self.rows = []

    def write(self, kind, *, turn_id, epoch, agent, text, data):
        self.rows.append((kind, dict(data)))


def test_the_turn_event_of_a_single_search_names_the_person():
    plan = parse({"actions": [{"tool": kn.FIND_TOOL, "args": {"name": BOSS}}]})
    ports, events = Ports([Answer(plan, "stub")]), Events()

    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids),
                            events=events)
        ports.engine = engine
        await engine.run(Addressed("Роббокс, найди Петра Сергеевича", VOICE))
        await settle(engine)

    asyncio.run(main())
    actions = [data for kind, data in events.rows if kind == "action"]
    assert actions and actions[0]["tool"] == kn.FIND_TOOL and actions[0]["label"] == BOSS

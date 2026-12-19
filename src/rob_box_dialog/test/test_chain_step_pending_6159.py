"""Шаг вереницы начинается событием хода ``action`` со статусом ``pending`` (просьба vector4, KEK 18.12.2026 16:27Z).

Запись шлема владельца 18.12.2026 15:39-15:47Z: план «санузел → Пётр Сергеевич», шаг ``find_person`` шёл
15:42:22-15:47:03Z, но в проводе мостика не было ни одного ``action`` со статусом ``start``: шаг вереницы ждёт
настоящего итога (``execute.full_wait``), и событие ``action`` у него было одно - итоговое, после приезда. Доска задач
хоста была пуста, мостик показывал прохожую «перед роботом», а не адресата. Теперь шаг открывается событием
``pending`` (тул, класс, у тулов встречи - ``label``), итог шага тем же ходом его закрывает; вышел срок шага -
событие ``timeout``.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio
from types import SimpleNamespace

from rob_box_dialog import action_chain
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import ToolCall, parse
from rob_box_dialog.deadline import DeadlineExpired
from rob_box_dialog.e2e_events import KINDS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, _chain_step, settle, step_started
from stop_stand import Ports, trip  # noqa: E402 — стенд рядом

BOSS = "Пётр Сергеевич"
FIND = {"tool": kn.FIND_TOOL, "args": {"name": BOSS}}


class Events:
    """Писатель событий хода: копит (вид, ход, данные)."""

    def __init__(self):
        self.rows = []

    def write(self, kind, *, turn_id, epoch, agent, text="", data=None):
        assert kind in KINDS, f"вид {kind!r} неизвестен e2e-БД"
        self.rows.append((kind, turn_id, dict(data or {})))

    def actions(self):
        return [(turn_id, data) for kind, turn_id, data in self.rows if kind == "action"]


def run(ports, text, events):
    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids),
                            events=events)
        ports.engine = engine
        await engine.run(Addressed(text, VOICE))
        await asyncio.wait_for(settle(engine), 5.0)

    asyncio.run(main())


def test_step_start_is_pending_with_the_name_of_a_meeting_tool():
    call = ToolCall(kn.FIND_TOOL, {"name": BOSS})
    data = step_started(call)
    assert data == {"tool": kn.FIND_TOOL, "status": "pending", "reason": None,
                    "cls": kn.call_class(kn.FIND_TOOL, call.args), "label": BOSS}
    assert "label" not in step_started(ToolCall("navigate_to_waypoint", {"waypoint": "санузел"}))


def test_every_step_of_a_chain_opens_with_pending_and_closes_with_its_outcome():
    events = Events()
    ports = Ports([Answer(parse({"actions": [trip("санузел"), FIND]}), "stub")])
    run(ports, "Робот, съезди в санузел, потом найди Петра Сергеевича", events)
    assert ("go", "санузел") in ports.log and ("go", kn.FIND_TOOL) in ports.log, "вереница прошла оба шага"
    rows = [(data["tool"], data["status"], data.get("label")) for _turn, data in events.actions()]
    assert rows == [("navigate_to_waypoint", "pending", None), ("navigate_to_waypoint", "done", None),
                    (kn.FIND_TOOL, "pending", BOSS), (kn.FIND_TOOL, "done", BOSS)], rows
    assert len({turn_id for turn_id, _data in events.actions()}) == 1, "начало и итог шага - одним ходом (ключ доски)"


def test_a_step_that_ran_out_of_time_closes_its_pending():
    events = []

    async def expired(turn, actions, snap, ref=""):
        raise DeadlineExpired("actions", 1.0)

    engine = SimpleNamespace(_event=lambda kind, turn, text="", data=None: events.append((kind, dict(data))),
                             _execute=expired)
    step = action_chain.chain_of((ToolCall(kn.FIND_TOOL, {"name": BOSS}),
                                  ToolCall("navigate_to_waypoint", {"waypoint": "холл"}))).steps[0]
    outcome = asyncio.run(_chain_step(engine, SimpleNamespace(), step, SimpleNamespace(), "t1/c0"))
    assert outcome.status == "timeout"
    assert [(kind, data["status"], data["label"]) for kind, data in events] == [
        ("action", "pending", BOSS), ("action", "timeout", BOSS)]

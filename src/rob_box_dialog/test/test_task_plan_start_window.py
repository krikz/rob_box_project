"""План вереницы задания оператора ждёт окно старта первой поездки (стенд 16.12.2026 20:53:47Z).

«Задание от оператора: Подъедь к Васе и спроси, как у него дела» - вереница с поручением по приезде. План кода
«Подъезжаю: Вася.» ушёл в синтез сразу, тул отказал через 0,14 с (Васи нет среди знакомых лиц), итог вереницы задания
молчит (``knowledge.CHAIN_QUIET_SOURCES``), а ход продолжения промолчал (``passed``), видя план в окне «говорю сейчас»:
люди слышали одно ложное обещание. Теперь у верениц задания оператора, чей первый шаг - поездка к цели, подъезд или
слежение (``knowledge.CHAIN_PLAN_HOLD_TOOLS``), план ждёт окно старта шага (``knowledge.TRIP_START_WINDOW_S``): отказ
за окно - плана нет; окно прошло или шаг сделан - план звучит. У ходов людей план звучит сразу (rob_box_project#5789).

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio
import logging
from types import SimpleNamespace

import pytest

from rob_box_dialog import action_chain
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall, parse
from rob_box_dialog.e2e_events import KINDS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import (Answer, ChainPlan, ChainRun, TurnEngine, _opening_step, holds_plan, release_plan,
                                 settle)
from stop_stand import SPEAK, Ports, trip  # noqa: E402 — стенд рядом

TASK = "Задание от оператора: Подъедь к Васе и спроси, как у него дела."
ERRAND = "Задание от оператора: съезди в холл и скажи там привет."
APPROACH = {"tool": kn.APPROACH_TOOL, "args": {"name": "Вася"}, kn.STOP_BRIEF_FIELD: "спроси, как у него дела"}
APPROACH_PLAN = phrases.text("chain.plan.approach", items="Вася")
TRIP_PLAN = phrases.text("chain.plan.trip", items="холл")
#: Ход продолжения задания оператора (``turn.continue_task``): задание выполнено или его не выполнить.
SILENT = Answer(Command(passed="nothing_to_say"), "stub")
REFUSED = {kn.APPROACH_TOOL: ("rejected", "person_unknown")}


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", 0.25)  # окно старта; ответ «за окном» - через 1 с
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


class Slow(Ports):
    """Владелец поездки отвечает через ``delay`` секунд (имя точки или тула → секунды); запрос уходит сразу."""

    def __init__(self, answers, delay=None, **kwargs):
        super().__init__(answers, **kwargs)
        self.delay = dict(delay or {})

    async def execute(self, actions, snapshot, turn_id):
        results = await super().execute(actions, snapshot, turn_id)
        name = actions[0].args.get("waypoint") or actions[0].tool
        await asyncio.sleep(self.delay.get(name, 0.0))
        return results


class Events:
    """Писатель событий хода: копит (вид, текст, данные)."""

    def __init__(self):
        self.rows = []

    def write(self, kind, *, turn_id, epoch, agent, text="", data=None):
        assert kind in KINDS, f"вид {kind!r} неизвестен e2e-БД"
        self.rows.append((kind, text, dict(data or {})))

    def chain(self):
        return [(text, data) for kind, text, data in self.rows if kind == "chain"]


def run(ports, text, source, events=None):
    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids),
                            events=events)
        ports.engine = engine
        await engine.run(Addressed(text, source))
        await asyncio.wait_for(settle(engine), 5.0)
        return engine

    return asyncio.run(main())


def said(ports):
    return [text for kind, text in ports.log if kind == "say"]


def acts(ports):
    """Поездки и реплики по порядку - без запросов к модели."""
    return [row for row in ports.log if row[0] in ("go", "say")]


def command(*actions):
    return Answer(parse({"actions": list(actions)}), "stub")


def test_operator_task_refused_at_once_says_no_plan():
    events = Events()
    ports = Ports([command(APPROACH), SILENT], outcome=REFUSED)
    engine = run(ports, TASK, "operator", events)
    assert ("go", kn.APPROACH_TOOL) in ports.log
    assert said(ports) == [], "ни ложного «Подъезжаю: Вася.», ни служебного итога"
    assert not ports.answers, "ход продолжения задания был и промолчал"
    chain = events.chain()
    assert [data["phase"] for _text, data in chain] == ["plan", "step", "end"]
    assert chain[0] == ("", {"phase": "plan", "task": chain[0][1]["task"], "steps": ["Вася"]}), "план без слов"
    window = [entry.text() for entry in engine.log.window()]
    assert not any(APPROACH_PLAN in text for text in window), "в окне нет «говорю сейчас: Подъезжаю: Вася.»"
    assert any(text.startswith(kn.CHAIN_UNVOICED_MARK.split("{")[0]) for text in window), "итог - меткой в окне"


def test_operator_task_trip_says_its_plan_once_the_start_window_passed():
    ports = Slow([command(trip("холл"), {"tool": SPEAK, "args": {"text": "Привет!"}}), SILENT], delay={"холл": 1.0})
    run(ports, ERRAND, "operator")
    assert acts(ports)[:3] == [("go", "холл"), ("say", TRIP_PLAN), ("say", "Привет!")], "план - после окна, до приезда"
    assert said(ports) == [TRIP_PLAN, "Привет!"]


def test_operator_task_trip_done_within_the_window_still_says_its_plan():
    ports = Ports([command(trip("холл"), {"tool": SPEAK, "args": {"text": "Привет!"}}), SILENT])
    run(ports, ERRAND, "operator")
    assert acts(ports)[:3] == [("go", "холл"), ("say", TRIP_PLAN), ("say", "Привет!")]


def test_operator_task_refusal_after_the_window_comes_after_the_plan():
    ports = Slow([command(APPROACH), SILENT], delay={kn.APPROACH_TOOL: 1.0}, outcome=REFUSED)
    run(ports, TASK, "operator")
    assert said(ports) == [APPROACH_PLAN], "окно прошло без отказа - план прозвучал; итог задания молчит, как раньше"


def test_a_chain_asked_by_voice_says_its_plan_at_once():
    ports = Ports([command(APPROACH)], outcome=REFUSED)
    run(ports, "Робот, подъедь к Васе и спроси, как у него дела", VOICE)
    assert acts(ports)[:2] == [("say", APPROACH_PLAN), ("go", kn.APPROACH_TOOL)], "план до шага (rob_box_project#5789)"
    assert len(said(ports)) == 2 and said(ports)[1] != APPROACH_PLAN, "отказ поправляет звучащий итог"


def test_operator_task_with_another_first_step_says_its_plan_at_once():
    victory = {"tool": "play_animation", "args": {"animation": "victory"}}
    ports = Ports([command(victory, trip("холл"), {"tool": SPEAK, "args": {"text": "Привет!"}}), SILENT])
    run(ports, "Задание от оператора: покажи победу, съезди в холл и скажи там привет.", "operator")
    first, *steps = acts(ports)[:3]
    assert first[0] == "say" and steps == [("go", "play_animation"), ("go", "холл")], \
        "первый шаг - не поездка: план до шагов, как раньше"


@pytest.mark.parametrize("source, tool, held", [
    ("operator", kn.APPROACH_TOOL, True),
    ("operator", "navigate_to_waypoint", True),
    ("operator", kn.FOLLOW_TOOL, True),
    (kn.TASK_SOURCE, "navigate_to_coordinates", True),
    ("operator", kn.MOVE_DIRECTION_TOOL, False),
    ("operator", "play_animation", False),
    (VOICE, kn.APPROACH_TOOL, False),
    (VOICE, "navigate_to_waypoint", False),
])
def test_which_plans_wait_for_the_start_window(source, tool, held):
    chain = action_chain.Chain((action_chain.Step(ToolCall(tool, {}), kn.TOOL_CLASSES[tool], 1.0),), "errand")
    assert holds_plan(SimpleNamespace(source=source), chain) is held


def stub_engine(top=None, epoch=0, execute=None):
    spoken, events = [], []
    snapshot = SimpleNamespace(epoch=epoch, top=lambda kind: top if kind == "Silence" else None)
    engine = SimpleNamespace(session=SimpleNamespace(snapshot=snapshot), _log=logging.getLogger("test"),
                             _say=lambda turn, text, voice=None, emotion=None: spoken.append(text),
                             _event=lambda kind, turn, text="", data=None: events.append((kind, text, data)),
                             _execute=execute)
    return engine, spoken, events


def waiting_run():
    chain = action_chain.chain_of((ToolCall("navigate_to_waypoint", {"waypoint": "холл"}),))
    run_ = ChainRun(SimpleNamespace(epoch=0, turn_id="t1", source="operator"), plan=ChainPlan(TRIP_PLAN))
    return chain, run_


@pytest.mark.parametrize("top, epoch, refused, voiced", [
    (None, 0, False, True),
    (None, 0, True, False),
    (object(), 0, False, False),
    (None, 1, False, False),
], ids=["window_passed", "refused", "silence", "halted"])
def test_waiting_plan_is_voiced_only_when_nothing_made_it_moot(top, epoch, refused, voiced):
    engine, spoken, events = stub_engine(top=top, epoch=epoch)
    chain, chain_run = waiting_run()
    release_plan(engine, chain_run, chain, refused=refused)
    assert spoken == ([TRIP_PLAN] if voiced else [])
    assert chain_run.plan is None
    assert [(kind, text, data["phase"]) for kind, text, data in events] == [
        ("chain", TRIP_PLAN if voiced else "", "plan")]
    release_plan(engine, chain_run, chain, refused=refused)
    assert len(events) == 1, "план отпускается один раз"


def test_cancelled_chain_cancels_its_first_step_while_the_plan_waits():
    gone = []

    async def execute(turn, calls, snap, ref=None):
        try:
            await asyncio.Event().wait()
        except asyncio.CancelledError:
            gone.append(ref)
            raise

    engine, spoken, _events = stub_engine(execute=execute)
    chain, chain_run = waiting_run()

    async def main():
        step = asyncio.ensure_future(_opening_step(engine, chain_run, chain, chain.steps[0], None, "t1/c0"))
        await asyncio.sleep(0.01)
        step.cancel()
        with pytest.raises(asyncio.CancelledError):
            await step
        await asyncio.sleep(0.01)
        return list(gone)  # до конца цикла: asyncio.run гасит оставшиеся задачи сам

    assert asyncio.run(main()) == ["t1/c0"], "шаг погашен вместе с вереницей, а не брошен в пути"
    assert spoken == []


def test_hold_tools_are_the_trips_to_a_goal_the_approach_and_following():
    assert set(kn.CHAIN_PLAN_HOLD_TOOLS) == {"navigate_to_waypoint", "navigate_to_coordinates", kn.APPROACH_TOOL,
                                             *kn.FOLLOW_TOOLS, kn.FIND_TOOL}
    assert set(kn.CHAIN_PLAN_HOLD_TOOLS) <= set(kn.MOTION_TOOLS)
    assert kn.MOVE_DIRECTION_TOOL not in kn.CHAIN_PLAN_HOLD_TOOLS, "метр вперёд - секунды, план до шага"

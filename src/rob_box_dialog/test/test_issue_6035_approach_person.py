"""Подъезд к человеку в кадре - тул ``approach_person`` (rob_box_project#6035, просьба vector 16.12.2026 18:20Z).

Задание владельца личности на стенде 16.12 («увидел человека - подъезжай к нему сам и говори с ним»): ехать личность
умела только к точкам, по координатам и «вперёд на метр». Тул (``rob_box_mcp_tools.tools.approach``, PR #6044) смотрит,
кто в кадре передней камеры, и шлёт цель Nav2 к человеку. Ядру нужно знать тул: класс действия (без него валидатор
команды тул не исполнит), место в срезе по глаголу движения, вереница («подъедь к Маше и скажи привет») и фразы исхода
по данным тула - «Подъехал: передо мной Маша.», а не «Приехал.» класса. Подъезд к названному - доклад тому, кто
просил, а не обращение к подъехавшему (стенд HIL 17.12 14:26Z: после «Подъехал, Пётр Сергеевич.» модель приняла
следующий, неопознанный голос владельца за Петра Сергеевича).

LLM нет: ответы модели - заготовки, владельцы - заглушки.
"""

import asyncio

import pytest

from rob_box_core.tool_catalog import get_tool
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall, parse, validate
from rob_box_dialog.owners import owner_of
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import _driven, motion_named
from rob_box_dialog.turn import Answer, TurnEngine, settle

APPROACH = kn.APPROACH_TOOL
#: Срез хода с глаголом движения - как на стенде (12 тулов), с подъездом.
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
         "navigate_to_waypoint", "move_direction", APPROACH, "list_waypoints", "save_waypoint", "stop_navigation")


def _result(status, data, reason=None):
    """Исход тула, как его собирает исполнитель: аргументы вызова, данные тула поверх (``execute.owner_event``)."""
    return ActionResult("turn-1", 0, "personality", APPROACH, kn.TOOL_CLASSES[APPROACH], status, reason, data)


def _said(status, data, reason=None):
    told = phrase_from_result(_result(status, data, reason))
    return told.text if told is not None else None


# -- ядро знает тул -----------------------------------------------------------------------------------------------


def test_the_tool_is_a_motion_by_the_persons_verb():
    assert kn.TOOL_CLASSES[APPROACH] == "action.motion"
    assert APPROACH in kn.MOTION_TOOLS and APPROACH in kn.CHAIN_TRIP_TOOLS
    assert APPROACH not in kn.LATE_SPOKEN_TOOLS, "подъезд - метры: итог в ходе, в сроке класса"
    assert owner_of(APPROACH) == "navigation"
    assert get_tool(APPROACH).parameters["properties"].keys() == {"name", "distance"}


@pytest.mark.parametrize("text", ["подъедь ко мне", "подойди к Маше", "подъезжай к человеку", "иди сюда"])
def test_the_verb_puts_the_approach_into_the_slice_before_the_groups(text):
    assert motion_named(text)
    assert APPROACH in _driven(True) and APPROACH not in _driven(False)


def test_the_navigation_group_stays_small_and_where_am_i_has_its_own():
    assert APPROACH in kn.TOOL_GROUPS[kn.MOTION_GROUP].tools
    assert len(kn.TOOL_GROUPS[kn.MOTION_GROUP].tools) <= 6
    assert "get_current_pose" in kn.TOOL_GROUPS["pose"].tools


def test_approach_and_words_on_arrival_are_a_chain():
    """«Подъедь к Маше и скажи ей привет»: слова звучат по приезде, а не до поездки."""
    command = parse({"actions": [{"tool": APPROACH, "args": {"name": "Маша"}},
                                 {"tool": "speak_text", "args": {"text": "Привет, Маша!"}}]})
    assert validate(command, SLICE) == command
    [call] = command.actions
    assert call.tool == APPROACH and call.say == "Привет, Маша!"


def test_approach_with_a_brief_on_arrival_is_valid():
    command = parse({"actions": [{"tool": APPROACH, "args": {}, kn.STOP_BRIEF_FIELD: "поздоровайся и спроси, как дела"}]})
    assert validate(command, SLICE) == command


# -- фразы исхода по данным тула ------------------------------------------------------------------------------------


ARRIVED = {"name": None, "distance": 1.2, kn.NAV_TARGET_FIELD: "человек", kn.NAV_OUTCOME_FIELD: "succeeded",
           kn.NAV_ARRIVAL_FIELD: kn.NAV_ARRIVED, kn.APPROACH_TURN_ONLY_FIELD: False}


@pytest.mark.parametrize("data, said", [
    (ARRIVED, "Подъехал."),
    ({**ARRIVED, "name": "Маша", kn.NAV_TARGET_FIELD: "Маше"}, "Подъехал: передо мной Маша."),
    ({**ARRIVED, kn.APPROACH_TURN_ONLY_FIELD: True, kn.NAV_ARRIVAL_FIELD: kn.NAV_ALREADY_THERE},
     "Повернулся: ты и так рядом."),
    ({**ARRIVED, "name": "Маша", kn.APPROACH_TURN_ONLY_FIELD: True}, "Повернулся: Маша и так рядом."),
])
def test_success_is_said_by_the_tool_data_not_by_the_class(data, said):
    assert _said("done", data) == said


def _refused(kind, **extra):
    return {"name": "", "distance": 1.2, kn.NAV_TARGET_FIELD: "человек", kn.NAV_OUTCOME_FIELD: kind, **extra}


@pytest.mark.parametrize("data, said", [
    (_refused(kn.APPROACH_NO_PERSON), "Не вижу перед собой человека."),
    (_refused(kn.APPROACH_NOT_IN_VIEW, name="Маша", target="Маше"), "Маша сейчас не в кадре."),
    (_refused(kn.APPROACH_NOT_IN_VIEW, name=None, target="Маше"), "Не вижу в кадре: Маше."),
    (_refused(kn.APPROACH_UNKNOWN_NAME, name="Вася", target="Вася"), "Не знаю человека по имени Вася."),
    (_refused(kn.APPROACH_PEOPLE_UNAVAILABLE, name="Вася"), "Не могу узнать лица: служба лиц не отвечает."),
    (_refused(kn.APPROACH_VISION_SILENT), "Камера сейчас ничего не присылает."),
    (_refused(kn.APPROACH_NO_RANGE), "Вижу человека, но не понимаю, как до него далеко."),
])
def test_refusals_before_the_trip_have_their_own_words(data, said):
    assert _said("rejected", data, reason=data[kn.NAV_OUTCOME_FIELD]) == said


@pytest.mark.parametrize("kind, said", [
    ("aborted", "Не доехал: навигация прервалась."),
    ("lock_held", "Руль занят, не поеду."),
    (kn.NAV_LOCALIZATION_GUARD, "Не доехал: потерял, где нахожусь на карте, — стою."),
    ("server_unavailable", "Не могу поехать."),
])
def test_nav_refusals_are_the_class_words_as_for_a_step_forward(kind, said):
    """Отказ Nav2 и замка руля: точки у человека нет - фраза класса ``motion.rejected.<вид>``, как у шага на метр."""
    assert _said("rejected", _refused(kind), reason=kind) == said


def test_a_preempted_approach_is_silent_and_an_unknown_pose_is_the_class_refusal():
    assert phrase_key(_result("rejected", _refused(kn.NAV_PREEMPTED), reason=kn.NAV_PREEMPTED)) is None
    lost = {"name": "", kn.NAV_TARGET_FIELD: "человек", "pose_status": "no_transform", "frame_id": "map"}
    assert _said("rejected", lost, reason="Не могу определить позицию робота на карте: нет TF") == "Не могу поехать."


def test_every_refusal_kind_has_a_phrase_and_the_contract_values_hold():
    """Виды исхода - контракт с тулом (``rob_box_mcp_tools.tools.approach``): строки те же, что тул кладёт в данные."""
    assert kn.APPROACH_FAILURE_OUTCOMES == ("no_person_in_view", "person_not_in_view", "person_unknown",
                                            "people_unavailable", "vision_silent", "range_unknown")
    assert (kn.APPROACH_TURN_ONLY_FIELD, kn.APPROACH_NAME_FIELD) == ("turn_only", "name")
    for key in kn.APPROACH_FAILED.all_keys() + kn.APPROACH_DONE.all_keys():
        assert key in phrases.catalog(), key
    assert not set(kn.APPROACH_FAILURE_OUTCOMES) & set(kn.NAV_FAILURE_OUTCOMES)


# -- вереница с подъездом ---------------------------------------------------------------------------------------------


class Ports:
    """Модель - заготовки; владельцы отвечают ``done`` на каждый шаг."""

    def __init__(self, answers):
        self.answers = list(answers)
        self.said = []

    async def ask(self, messages, tools, timeout_s):
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        return [
            ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, c.tool, kn.TOOL_CLASSES[c.tool], "done",
                         None, dict(c.args))
            for n, c in enumerate(actions)
        ]

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.said.append(text)
        return f"sp{len(self.said)}"

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        return None


def _chain_summary(actions):
    ports = Ports([Answer(Command(speech=None, actions=actions), "stub")])

    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids))
        await engine.run(Addressed("Робот, подъедь к Маше, покажи победу, потом подъедь ко мне", VOICE))
        await settle(engine)

    asyncio.run(main())
    return ports.said[-1]


def test_the_chain_summary_says_whom_the_robot_drove_up_to():
    victory = ToolCall("play_animation", {"animation": "victory"})
    summary = _chain_summary((ToolCall(APPROACH, {"name": "Маша"}), victory, ToolCall(APPROACH, {})))
    assert summary.startswith(phrases.text(kn.CHAIN_DONE_PHRASE))
    assert phrases.text("chain.did.approach", items="Маша, человек") in summary

"""Задание оператора и метка оператора (rob_box_project#5917, #5895; стенд 16.12.2026 15:28-15:46Z, владелец в шлеме).

- Итог вереницы задания оператора (реплика ``source=operator`` от ``personality_task``) не звучит в динамики: его
  просил оператор, а он не у робота. 15:44:35Z личность в роли Бегемота доехала до аудитории 102 и сказала людям
  служебное «Готово. Доехал: аудитория 102. Сделал: настройка.» (владелец 15:53Z: «приехал и сказал какую-то хрень»).
  Итог остаётся меткой в окне хода.
- «Настройка» - так шаг вереницы называл анимацию (слово класса ``action.local``); теперь - «анимация», звук -
  «звук».
- В ходе ТАРС без имени в снимке говорит «оператор», а не «незнакомый голос»: на «давай этого человека назовём Вася»
  ТАРС ответил «Не знаю, кто ты, поэтому не запомню».

LLM нет: ответы модели - заготовки, владельцы - заглушки (как ``test_turn_chain_stop_4403``).
"""

import asyncio
from types import SimpleNamespace

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, settle
from rob_box_dialog.turn_log import speaker_label

TRIP = ToolCall("navigate_to_waypoint", {"waypoint": "аудитория 102"})
VICTORY = ToolCall("play_animation", {"animation": "victory"})
BACK = ToolCall("navigate_to_waypoint", {"waypoint": "холл"})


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


def run_chain(text, source):
    # второй ответ - ход продолжения задания оператора (``turn.continue_task``): задание выполнено
    ports = Ports([Answer(Command(speech=None, actions=(TRIP, VICTORY, BACK)), "stub"),
                   Answer(Command(passed="nothing_to_say"), "stub")])

    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids))
        await engine.run(Addressed(text, source))
        await settle(engine)
        return engine

    return ports, asyncio.run(main())


DONE = phrases.text(kn.CHAIN_DONE_PHRASE)


def test_operator_task_chain_summary_is_not_spoken_but_stays_in_the_window():
    ports, engine = run_chain("Задание от оператора: поезжай в аудиторию 102, покажи победу, вернись в холл",
                              "operator")
    assert not any(said.startswith(DONE) for said in ports.said)
    assert not ports.answers  # ход продолжения задания был и закрылся молчанием
    window = [entry.text() for entry in engine.log.window()]
    assert any(text.startswith(kn.CHAIN_UNVOICED_MARK.split("{")[0]) and DONE in text for text in window)


def test_a_chain_asked_by_voice_still_says_its_summary_and_calls_the_animation_an_animation():
    ports, _engine = run_chain("Робот, поезжай в аудиторию 102, покажи победу, вернись в холл", VOICE)
    summary = ports.said[-1]
    assert summary.startswith(DONE)
    assert phrases.text("chain.did.generic", items="анимация") in summary and "настройка" not in summary


def test_chain_nouns_name_animation_and_sound():
    assert kn.CHAIN_TOOL_NOUNS["play_animation"] == "анимация"
    assert kn.CHAIN_TOOL_NOUNS["play_sound"] == "звук"
    assert "operator" in kn.CHAIN_QUIET_SOURCES


def test_operator_without_a_name_is_the_operator_not_an_unknown_voice():
    nobody = SimpleNamespace(name=None, person_ref=None)
    assert speaker_label(nobody, kn.OPERATOR_AGENT) == kn.OPERATOR_SPEAKER_LABEL == "оператор"
    assert speaker_label(nobody, "personality") == kn.UNKNOWN_SPEAKER_LABEL
    assert speaker_label(nobody) == kn.UNKNOWN_SPEAKER_LABEL
    assert speaker_label(SimpleNamespace(name="Шифу", person_ref="p1"), kn.OPERATOR_AGENT) == "Шифу"
    assert kn.OPERATOR_SPEAKER_LABEL in kn.SPEAKER_LABELS_NOT_NAMES

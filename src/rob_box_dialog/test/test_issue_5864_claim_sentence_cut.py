"""Речь с утверждением записи без ``memory_save`` звучит без этих предложений (rob_box_project#5864).

Стенд этажа 15.12.2026 11:39:41Z (ядро 0.7.71): на остановке маршрута коммивояжёра модель сказала рекламу
(``verdict=speech``), а прозвучало «Этого я не сделал — скажи ещё раз, что нужно.»: в речи было «записываю…», ход
не звал ``memory_save``, и ``turn._content_lines`` глушил речь ЦЕЛИКОМ, а ``_spoken_outcome`` говорил фразу кода
(#5128) - без строки в журнале. Теперь уходят только предложения с утверждением; фраза кода - когда больше нечего
сказать (как «Запомнил, Борис: …» в #5128).
"""

import asyncio
import logging

from rob_box_dialog import fact_dictation
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine

PITCH = "Термос с подогревом — триста рублей, а сегодня двести пятьдесят!"
CLAIM = "Записываю вас первым покупателем."


class Ports:
    """Ответ модели и сказанное ходом."""

    def __init__(self, answers):
        self.answers, self.said = list(answers), []

    async def ask(self, messages, tools, timeout_s):
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        return []

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.said.append(text)
        return "sp"

    def stage(self, turn_id, epoch, stage, status, reason="", cls=None, llm_calls=0, provider="", source="",
              expression=None):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        return None


def _said(speech, text="Робот, что продаёшь?"):
    ports = Ports([Answer(Command(speech=speech), "deepseek")])
    asyncio.run(TurnEngine(Session("personality"), ports, system_prompt="Ты робот.").run(Addressed(text, VOICE)))
    return ports.said


def test_kept_speech_drops_only_the_claim_sentence():
    assert fact_dictation.kept_speech(f"{PITCH} {CLAIM}") == PITCH
    assert fact_dictation.kept_speech(f"{CLAIM} {PITCH}") == PITCH


def test_kept_speech_of_a_bare_claim_is_empty():
    assert fact_dictation.kept_speech("Запомнил, Борис: ты любишь чай.") == ""
    assert fact_dictation.kept_speech(CLAIM) == ""


def test_kept_speech_without_a_claim_is_the_speech():
    assert fact_dictation.kept_speech(PITCH) == PITCH
    assert fact_dictation.kept_speech(None) == ""


def test_the_pitch_sounds_without_the_claim_and_without_the_code_phrase():
    said = _said(f"{PITCH} {CLAIM}")
    assert said == [PITCH]
    assert phrases.text(kn.DONE_CLAIM_PHRASE) not in said


def test_a_bare_claim_still_gets_the_code_phrase():
    """#5128 как был: «Запомнил, Борис: …» при пустых действиях - фраза кода вместо лжи."""
    assert _said("Запомнил, Борис: ты любишь чай.", text="Робот, я Борис, люблю чай") == [
        phrases.text(kn.DONE_CLAIM_PHRASE)]


def test_speech_without_a_claim_is_untouched():
    assert _said(PITCH) == [PITCH]


def test_the_cut_is_logged(caplog):
    with caplog.at_level(logging.WARNING):
        _said(f"{PITCH} {CLAIM}")
    assert any("запись без memory_save" in record.getMessage() and "Записываю" in record.getMessage()
               for record in caplog.records)

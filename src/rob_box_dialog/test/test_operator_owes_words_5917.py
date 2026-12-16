"""Оператору в шлеме голый ответ лицом - молчание (rob_box_project#5917, сеанс владельца 16.12.2026 12:20-12:23Z).

На «у на экране ничего нет», «тарс», «давай добавим спецэффекты» ТАРС отвечал одной анимацией лица робота: пять ходов
без слов (консоль: ``idle reason=no_speech``), в шлеме тишина. Слов ждали только от агента с динамиками
(``turn.speaks_aloud``); теперь - от любого голосового выхода (``turn.answers_by_voice``: динамики и шлем). Лицо по
просьбе («покажи молча…») - по-прежнему ответ; чат Telegram (текст) - как был: его молчание после чтения ловит
``read_owed`` (#4295).
"""

import asyncio

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import Addressed
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, answers_by_voice

REPLY = "Черновика на экране нет, потому что я его ещё не отправил тулом. Сейчас покажу."


class Ports:
    def __init__(self, answers):
        self.answers = list(answers)
        self.said, self.asked, self.executed = [], 0, []

    async def ask(self, messages, tools, timeout_s):
        self.asked += 1
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        self.executed.append([a.tool for a in actions])
        return [ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, a.tool, kn.call_class(a.tool, a.args),
                             "done", None, {}) for n, a in enumerate(actions)]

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


def _animation():
    return Answer(Command(actions=(ToolCall("play_animation", {"animation": "surprised", "duration": 6}),)), "deepseek")


def _words():
    return Answer(Command(speech=REPLY), "deepseek")


def _run(ports, text, agent="operator", source="quest"):
    engine = TurnEngine(Session(agent), ports, system_prompt="Ты ТАРС.")
    return asyncio.run(engine.run(Addressed(text=text, source=source)))


def test_operator_bare_animation_is_sent_back_for_words():
    ports = Ports([_animation(), _words()])

    _run(ports, "у на экране ничего нет")

    assert ports.said == [REPLY]
    assert ports.asked == 2
    assert ports.executed == [], "голая анимация - нарушение, не исполняется"


def test_operator_face_on_request_is_still_an_answer():
    ports = Ports([_animation()])

    _run(ports, "покажи молча, что ты удивлён")

    assert ports.said == [] and ports.executed == [["play_animation"]]


def test_text_chat_keeps_its_rule():
    """Чат Telegram - текстовый канал: голая анимация без чтения остаётся ответом, как было."""
    ports = Ports([_animation()])

    _run(ports, "удивись", agent="telegram", source="telegram")

    assert ports.executed == [["play_animation"]]


def test_voice_agents_are_personality_and_operator():
    assert answers_by_voice(Session("personality").snapshot)
    assert answers_by_voice(Session("operator").snapshot)
    assert not answers_by_voice(Session("telegram").snapshot)

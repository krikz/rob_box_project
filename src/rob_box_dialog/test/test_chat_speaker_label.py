"""Автор реплики в чате Telegram без имени - «человек в чате», а не «незнакомый голос».

Чат 17.12.2026 15:40-15:44Z (находка vector4): реплики владельца из его чата шли агенту чата с меткой
«[говорит: незнакомый голос] …». Промпт чата говорит «человек пишет тебе в чат», биометрии у текста нет - метка о голосе
у робота путала модель. Как у ТАРС («оператор», rob_box_project#5895), метку без имени задаёт агент хода
(``knowledge.AGENT_SPEAKER_LABELS``); у Личности - по голосу, как было.

LLM нет: ответы модели - заготовки.
"""

import asyncio
from types import SimpleNamespace

from rob_box_dialog import foreign_name
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import Addressed
from rob_box_dialog.command import Command
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, settle
from rob_box_dialog.turn_log import speaker_label

NOBODY = SimpleNamespace(name=None, person_ref=None)


class Ports:
    """Модель - заготовки; запросы к ней запоминаются."""

    def __init__(self, answers):
        self.answers, self.asked, self.said = list(answers), [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append(messages)
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        return [ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, a.tool, kn.TOOL_CLASSES[a.tool], "done",
                             None, {}) for n, a in enumerate(actions)]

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


def test_the_chat_without_a_name_is_the_person_in_the_chat():
    assert speaker_label(NOBODY, kn.TEXT_CHANNEL_AGENT) == kn.CHAT_SPEAKER_LABEL == "человек в чате"
    assert speaker_label(SimpleNamespace(name=None, person_ref="p1"), kn.TEXT_CHANNEL_AGENT) == kn.CHAT_SPEAKER_LABEL


def test_a_name_still_wins_in_the_chat():
    assert speaker_label(SimpleNamespace(name="Денис", person_ref="p1"), kn.TEXT_CHANNEL_AGENT) == "Денис"


def test_other_agents_are_labelled_as_before():
    assert speaker_label(NOBODY, kn.OPERATOR_AGENT) == kn.OPERATOR_SPEAKER_LABEL
    assert speaker_label(NOBODY, "personality") == kn.UNKNOWN_SPEAKER_LABEL
    assert speaker_label(NOBODY) == kn.UNKNOWN_SPEAKER_LABEL
    assert speaker_label(SimpleNamespace(name=None, person_ref="p1"), "personality") == kn.NAMELESS_SPEAKER_LABEL


def test_the_chat_label_is_not_a_name():
    assert kn.CHAT_SPEAKER_LABEL in kn.SPEAKER_LABELS_NOT_NAMES
    assert foreign_name.name_keys([kn.CHAT_SPEAKER_LABEL]) == frozenset()


def test_the_chat_history_tags_the_last_message_as_the_person_in_the_chat():
    """Второй ход чата: прошлая реплика человека уходит модели с меткой «человек в чате»."""
    ports = Ports([Answer(Command(speech="Привет! Я здесь."), "stub"), Answer(Command(speech="Всё хорошо."), "stub")])

    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session(kn.TEXT_CHANNEL_AGENT), ports, system_prompt="Ты чат робота.",
                            new_id=lambda: next(ids))
        await engine.run(Addressed("привет, ты тут?", "telegram"))
        await settle(engine)
        await engine.run(Addressed("как дела", "telegram"))
        await settle(engine)

    asyncio.run(main())
    history = "\n".join(str(message.get("content")) for message in ports.asked[-1])
    assert f"[говорит: {kn.CHAT_SPEAKER_LABEL}] привет, ты тут?" in history
    assert kn.UNKNOWN_SPEAKER_LABEL not in history

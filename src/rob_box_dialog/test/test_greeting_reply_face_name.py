"""Ответ на приветствие при встрече: собеседник хода - тот, кого робот поприветствовал по лицу.

Вопрос владельцу (TG 15.12.2026 09:25Z): «в ЛЛМ уходит запись о том, что робот со мной здоровается?». Ответ:
приветствие «Добрый день, Денчик!» уходит в историю репликой робота, а в ходе ответа (``greeting_reply``) раздел
``speaker`` - «голос без имени»: голос не узнан или спорен, имя лица модели не передаётся. Слово владельца (TG 11:18Z)
на «передавать модели имя того, кого робот узнал по лицу, в ответе на приветствие»: «если это улучшит систему, то да».

Теперь ход-ответ в окне приветствия видит собеседником того, кого робот только что назвал вслух (кадр ``GreetingReply``),
и страж чужих имён (``foreign_keys``) это имя не режет. Голос, уверенно назвавший другого, не перебивается.
"""

import asyncio
import json

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import GREETING_REPLY, VOICE, Addressed
from rob_box_dialog.command import Command
from rob_box_dialog.session import Session, SpeakerRef
from rob_box_dialog.speaker_adapter import greeting_frame
from rob_box_dialog.turn import Answer, TurnEngine, greeted_name, greeting_sections

GREETED_AT = 1000.0
UNKNOWN = {"name": None, "name_state": "unknown"}


class Ports:
    """Ответы модели по очереди, запросы к ней и сказанное ходом."""

    def __init__(self, answers):
        self.answers, self.asked, self.said = list(answers), [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append(messages)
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


def _greeted_session(speaker=None):
    """Робот поприветствовал «Денчик» по лицу, окно ответа открыто (как ``test_issue_4509_greeting_reply._window``)."""
    session = Session("personality", clock=lambda: GREETED_AT + 3.0)
    session.push_scene("GreetingReply", "code", ttl_s=180.0, payload=greeting_frame("p1", "Денчик", "g1"))
    session.arm_scene("GreetingReply", kn.IDENTITY_MIC_GRACE_S + kn.REPLY_WINDOW_S,
                      {"asked_at": GREETED_AT + kn.IDENTITY_MIC_GRACE_S})
    session.set_speaker(speaker)
    return session


def _speaker_section(messages):
    """Раздел ``speaker`` из снимка хода в последнем сообщении запроса к модели."""
    content = messages[-1]["content"]
    start = content.index("<speaker>") + len("<speaker>")
    return json.loads(content[start:content.index("</speaker>")])


def _run(session, text, source, speech):
    ports = Ports([Answer(Command(speech=speech), "deepseek")])
    engine = TurnEngine(session, ports, system_prompt="Ты робот.",
                        sections=lambda snap, _text: {"speaker": dict(UNKNOWN)})
    asyncio.run(engine.run(Addressed(text, source)))
    return ports


def test_greeted_name_only_for_a_greeting_reply():
    snap = _greeted_session().snapshot
    assert greeted_name(snap, GREETING_REPLY) == "Денчик"
    assert greeted_name(snap, VOICE) == ""
    assert greeted_name(Session("personality").snapshot, GREETING_REPLY) == ""


def test_unknown_voice_gets_the_greeted_name():
    sections = greeting_sections({"speaker": dict(UNKNOWN), "providers": []}, _greeted_session().snapshot, "Денчик")
    assert sections["speaker"] == {"name": "Денчик", "name_state": "confirmed"}
    assert sections["providers"] == []


def test_a_voice_confirmed_as_someone_else_is_not_overridden():
    other = {"name": "Михаил", "name_state": "confirmed"}
    sections = greeting_sections({"speaker": dict(other)}, _greeted_session().snapshot, "Денчик")
    assert sections["speaker"] == other


def test_not_a_greeting_reply_keeps_the_sections():
    sections = {"speaker": dict(UNKNOWN)}
    assert greeting_sections(sections, _greeted_session().snapshot, "") is sections


def test_the_greeting_reply_turn_sees_the_greeted_name_and_may_say_it():
    """Ход целиком: в снимке хода ``speaker`` - «Денчик» подтверждён, и «И тебе привет, Денчик!» звучит как есть -
    страж чужих имён его не режет."""
    contested = SpeakerRef(person_ref=None, name=None, name_state="contested")
    ports = _run(_greeted_session(contested), "и тебе привет", GREETING_REPLY, "И тебе привет, Денчик!")
    assert _speaker_section(ports.asked[0]) == {"name": "Денчик", "name_state": "confirmed"}
    assert ports.said == ["И тебе привет, Денчик!"]


def test_a_wake_turn_in_the_same_window_keeps_the_voice_section():
    """Обращение с вейком в открытом окне - не ответ на приветствие: раздел от голоса, как был."""
    ports = _run(_greeted_session(), "робот, который час", VOICE, "Сейчас день.")
    assert _speaker_section(ports.asked[0]) == UNKNOWN


def test_the_guard_lets_the_greeted_name_through_and_still_bans_others():
    """``foreign_keys``: лицо «Денчик» среди прочитанного в ходе - чужое имя для неподтверждённого собеседника (#4388),
    но не тогда, когда робот сам только что поприветствовал «Денчик» по лицу. Остальные имена из кадра - по-прежнему
    чужие."""
    from rob_box_dialog.turn import _Turn, foreign_keys
    from rob_box_dialog.words import name_key

    seen = ({"tool": "get_perception_context", "data": {"faces": [{"name": "Денчик"}, {"name": "Литвин"}]}},)
    snap = _greeted_session(SpeakerRef(person_ref=None, name=None, name_state="contested")).snapshot
    plain = _Turn("t1", 0, "и тебе привет", GREETING_REPLY, deadline=None, seen=seen)
    greeted = _Turn("t2", 0, "и тебе привет", GREETING_REPLY, deadline=None, seen=seen, greeted="Денчик")
    assert name_key("Денчик") in foreign_keys((), plain, Command(), snap)
    banned = foreign_keys((), greeted, Command(), snap)
    assert name_key("Денчик") not in banned and name_key("Литвин") in banned

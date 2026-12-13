"""Промежуточная фраза и клип Химеры (rob_box_project#5572, пункты 2 и 3).

Живой ход 12.12.2026 14:15:43Z, ядро 0.7.51: «робот сделай офигенный битбокс про себя».

    14:15:49.813 промежуточная фраза: ждём llm 6.0 с                 (TTS берёт «Секунду, думаю.» в синтез)
    14:15:50.735 ответ модели: chimera_perform call качающий
    14:15:50.758 [sound_node] ▶️ Играю: beatbox_groove_16k.wav
    14:15:51.441 SpeechEvent started «Секунду, думаю.»              (уже поверх клипа)

Клип играет нода звука мимо очереди речи и приглушения, поэтому слова и клип смешались. Следующий ход
(14:18:40Z, «так что будет битбокс или нет») видел в окне ответом на просьбу одну заглушку
(``[7] assistant: 'Секунду, думаю.'``) и ответил «Битбокс был, но, похоже, зажевало».

Два правила: перед клипом незазвучавшая фраза хода снимается, а уже звучащую клип ждёт; заглушка в окне — не ответ,
ход с клипом оставляет в окне реплику о действии.
"""

import asyncio
import time

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, cancel_filler
from rob_box_dialog.turn_log import ASSISTANT, TurnLog, note_started, pending_fillers

HEARD = "робот сделай офигенный битбокс про себя"  # реплика Шифу, как её отдал STT
CLIP = {"action": "call", "creature": "битбокс", "call": "качающий"}
FILLER = "Секунду, думаю."
ASK_DELAY_S = 0.15  # модель отвечает позже срока промежуточной фразы
PROGRESS_S = 0.03


class _Ports:
    """Порты хода с лентой событий: что и в каком порядке ушло владельцам (``say``, ``cancel``, ``execute``)."""

    def __init__(self, actions, on_say=None):
        self.answer = Answer(Command(actions=tuple(actions)), "deepseek")
        self.tape, self.cancelled, self.on_say, self.count = [], [], on_say, 0

    async def ask(self, messages, tools, timeout_s):
        await asyncio.sleep(ASK_DELAY_S)
        self.tape.append(("answer", time.monotonic()))
        return self.answer

    async def execute(self, actions, snapshot, turn_id):
        self.tape.append(("execute", time.monotonic()))
        return [ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, a.tool, kn.TOOL_CLASSES[a.tool],
                             "pending", "started", dict(a.args)) for n, a in enumerate(actions)]

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.count += 1
        speech_id = f"sp{self.count}"
        self.tape.append(("say", speech_id, text))
        if self.on_say is not None:
            self.on_say(speech_id, text)
        return speech_id

    def cancel_speech(self, epoch, reason, boundary="as_requested", speech_id=""):
        self.tape.append(("cancel", speech_id))
        self.cancelled.append((epoch, boundary, speech_id))

    def stage(self, *args, **kwargs):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        return {"status": "pending"}


def _engine(ports):
    return TurnEngine(Session("personality", owners=OWNERS), ports, system_prompt="Ты робот.",
                      sing=lambda text, recent, playing: "")


def _kinds(ports):
    return [event[0] for event in ports.tape]


def _moment(ports, kind):
    return next(event[1] for event in ports.tape if event[0] == kind)


@pytest.fixture(autouse=True)
def _fast_progress(monkeypatch):
    monkeypatch.setattr(kn, "PROGRESS_AFTER_S", PROGRESS_S)


def test_a_filler_that_has_not_started_is_cancelled_before_the_clip():
    """Живой случай: фраза отдана, но ещё синтезируется — ответ готов, она устарела и снимается по своему id."""
    ports = _Ports([ToolCall(kn.CHIMERA_TOOL, CLIP)])
    engine = _engine(ports)
    asyncio.run(engine.run(Addressed(HEARD, VOICE)))
    assert _kinds(ports) == ["say", "answer", "cancel", "execute"], ports.tape
    said = ports.tape[0]
    assert said[1] == "sp1"
    assert ports.cancelled == [(0, "as_requested", "sp1")]  # ровно эта реплика, а не вся речь эпохи


def test_a_sounding_filler_is_waited_for_and_not_cut():
    """Фраза уже звучит — клип ждёт её конца: «Секунду, думаю.», потом бит, а не слова поверх бита."""
    ended = {}

    def owner_speaks(speech_id, text):
        def finish():
            ended["at"] = time.monotonic()
            engine.speech_ended(speech_id, len(text))

        loop = asyncio.get_event_loop()
        loop.call_later(0.02, engine.speech_started, speech_id)  # владелец речи начал фразу
        loop.call_later(0.35, finish)  # и договорил её уже после ответа модели

    ports = _Ports([ToolCall(kn.CHIMERA_TOOL, CLIP)], on_say=owner_speaks)
    engine = _engine(ports)
    asyncio.run(engine.run(Addressed(HEARD, VOICE)))
    assert _kinds(ports) == ["say", "answer", "execute"], ports.tape
    assert ports.cancelled == []
    assert _moment(ports, "answer") < ended["at"] <= _moment(ports, "execute")


def test_a_filler_that_never_ends_does_not_hold_the_clip(monkeypatch):
    """Событие конца фразы потеряно: клип ждёт не дольше ``FILLER_WAIT_S`` и идёт."""
    monkeypatch.setattr(kn, "FILLER_WAIT_S", 0.2)
    ports = _Ports([ToolCall(kn.CHIMERA_TOOL, CLIP)])
    ports.on_say = lambda speech_id, text: asyncio.get_event_loop().call_later(0.02, engine.speech_started, speech_id)
    engine = _engine(ports)
    asyncio.run(engine.run(Addressed(HEARD, VOICE)))
    assert _kinds(ports) == ["say", "answer", "execute"], ports.tape
    waited = _moment(ports, "execute") - _moment(ports, "answer")
    assert 0.2 <= waited < 1.0, waited
    assert ports.cancelled == []


def test_other_actions_leave_the_filler_alone():
    """Мутация: правило — только для клипа. Музыку и речь разводят приглушение и очередь речи, фраза доигрывает."""
    order = ToolCall("request_music", {"intent": "melody", "text": "джаз", "engine": "synth"})
    ports = _Ports([order])
    engine = _engine(ports)
    asyncio.run(engine.run(Addressed("робот включи джаз", VOICE)))
    assert "cancel" not in _kinds(ports) and ports.cancelled == []
    assert _moment(ports, "execute") - _moment(ports, "answer") < 0.1  # и не ждёт


def test_a_turn_without_a_filler_goes_straight_to_the_clip(monkeypatch):
    monkeypatch.setattr(kn, "PROGRESS_AFTER_S", 5.0)
    ports = _Ports([ToolCall(kn.CHIMERA_TOOL, CLIP)])
    asyncio.run(_engine(ports).run(Addressed(HEARD, VOICE)))
    assert _kinds(ports) == ["answer", "execute"], ports.tape


class _OldPorts(_Ports):
    """Порт, чей ``cancel_speech`` не умеет назвать реплику (чат, оператор, хосты до ``speech_id``)."""

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        self.tape.append(("cancel", "*"))
        self.cancelled.append((epoch, boundary, "*"))


def test_a_port_without_speech_id_is_not_asked_to_cancel_everything():
    """Мутация: гасить всю речь эпохи ради заглушки нельзя — такой порт не зовётся вовсе, клип идёт."""
    ports = _OldPorts([ToolCall(kn.CHIMERA_TOOL, CLIP)])
    asyncio.run(_engine(ports).run(Addressed(HEARD, VOICE)))
    assert _kinds(ports) == ["say", "answer", "execute"], ports.tape
    assert cancel_filler(ports, 0, "sp1") is False and ports.cancelled == []


def test_the_log_tells_pending_fillers_and_whether_they_sound():
    log = TurnLog()
    log.begin("t1", 0, HEARD)
    log.begin("t2", 0, "привет")
    note_started(log, "sp0")  # чужая реплика: мимо
    log.said("t1", "sp0", FILLER, filler=True)
    assert pending_fillers(log, "t1") == (("sp0", False),)  # «звучит» считается только у отданной реплики
    log.spoken("sp0", 0)
    log.said("t1", "sp1", FILLER, filler=True)
    log.said("t1", "sp2", "Ответ.")  # не заглушка
    log.said("t2", "sp3", FILLER, filler=True)  # заглушка другого хода
    assert pending_fillers(log, "t1") == (("sp1", False),)
    note_started(log, "sp1")
    assert pending_fillers(log, "t1") == (("sp1", True),)
    assert pending_fillers(log, "t2") == (("sp3", False),)
    log.spoken("sp1", len(FILLER))
    assert pending_fillers(log, "t1") == ()
    log.said("t1", "sp1", FILLER, filler=True)  # тот же id заново: «звучит» прежней реплики не унаследовано
    assert pending_fillers(log, "t1") == (("sp1", False),)
    log.reset()
    assert pending_fillers(log, "t2") == ()


def _window(log):
    return [(entry.role, entry.text()) for entry in log.window() if entry.role != "tool"]


def test_a_filler_is_not_the_answer_in_the_window():
    """Окно хода 14:15:43Z, каким его видел следующий ход: заглушка и больше ничего. Теперь — и реплика о клипе."""
    log = TurnLog()
    log.begin("t1", 0, "сделай офигенный битбокс про себя")
    log.said("t1", "sp1", FILLER, filler=True)
    log.spoken("sp1", len(FILLER))
    log.result("t1", ActionResult("t1/0", 0, "personality", kn.CHIMERA_TOOL, kn.TOOL_CLASSES[kn.CHIMERA_TOOL],
                                  "pending", "started", dict(CLIP)))
    assert _window(log) == [
        ("user", "сделай офигенный битбокс про себя"),
        (ASSISTANT, FILLER),
        (ASSISTANT, "[ответ действием: chimera_perform call (creature: битбокс; call: качающий) — идёт (started)]"),
    ]


def test_words_of_the_turn_still_replace_the_action_reply():
    """Мутация: реплика о действии — только когда слов ответа нет. Ход, который ответил словами, её не получает."""
    log = TurnLog()
    log.begin("t1", 0, "выключи музыку")
    log.said("t1", "sp1", FILLER, filler=True)
    log.spoken("sp1", len(FILLER))
    log.result("t1", ActionResult("t1/0", 0, "personality", "stop_music", "action.media", "done", None, {}))
    log.said("t1", "sp2", "Выключил музыку.")
    log.spoken("sp2", len("Выключил музыку."))
    assert _window(log) == [("user", "выключи музыку"), (ASSISTANT, FILLER), (ASSISTANT, "Выключил музыку.")]


def test_the_whole_live_turn_leaves_the_clip_in_the_window():
    """Ход целиком: владелец речи подтверждает снятие фразы (``cancelled``, 0 знаков) — заглушки в окне нет,
    реплика о клипе есть; следующий ход знает, что битбокс был."""
    ports = _Ports([ToolCall(kn.CHIMERA_TOOL, CLIP)])
    engine = _engine(ports)
    confirm = ports.cancel_speech

    def cancel_and_confirm(epoch, reason, boundary="as_requested", speech_id=""):
        confirm(epoch, reason, boundary, speech_id=speech_id)
        engine.speech_ended(speech_id, 0)

    ports.cancel_speech = cancel_and_confirm
    asyncio.run(engine.run(Addressed(HEARD, VOICE)))
    texts = [text for role, text in _window(engine.log) if role == ASSISTANT]
    assert texts == ["[ответ действием: chimera_perform call (creature: битбокс; call: качающий) — идёт (started)]"]

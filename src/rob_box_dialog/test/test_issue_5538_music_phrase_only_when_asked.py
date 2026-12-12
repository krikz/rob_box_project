"""Запасная фраза про музыку — только когда о музыке шла речь (rob_box_project#5538, п.2).

Живой ход 12.12.2026 09:46Z, ядро 0.7.49: на «Робот, расскажи в трёх предложениях, что ты умеешь» модель трижды
ответила рассказом «…ещё я включаю музыку…», гард обещаний трижды отбил его, и ход закрыл код::

    [WARN] невалидная команда music_promise → допустимых действий 0, итог скажет код
    📊 [turn] … reason=invalid_salvaged:music_promise
    «Сейчас музыка не играет.»

Сам гард на вопросе об умениях снят в 0.7.51 (п.1). Здесь — п.2: если модель сама пообещала ВКЛЮЧИТЬ музыку, человек о
музыке не говорил и она не играет, состояние плеера — ответ не на тот вопрос; код говорит общую фразу. Обещания стопа и
громкости и любое обещание на реплику о музыке получают правду о состоянии, как раньше (n709).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Invalid, Violation, parse, validate
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import MusicStateRef, Session
from rob_box_dialog.turn import Answer, TurnEngine, music_promise_key, start_unasked

SILENT = phrases.text(kn.MUSIC_PROMISE_PHRASES["silent"])
PLAYING = phrases.text(kn.MUSIC_PROMISE_PHRASES["playing"])
STOPPED = phrases.text(kn.MUSIC_PROMISE_PHRASES["stopped"])
GENERIC = phrases.text(kn.INVALID_COMMAND_PHRASE)
TOOLS = ("stop_music", "set_music_volume", "set_volume", "request_music", "dj_set", "music_library", "edit_music",
         "play_animation", "generate_music")
#: Ответ модели из живого хода (начало): обещание включить музыку внутри рассказа, тула нет.
SAID_START = "Я РОББОКС: могу рассказать время и новости. Ещё я включаю музыку и показываю эмоции."
SAID_VOLUME = "Раз Борис уснул — сделаю потише, чтобы не разбудить."


def _promise(speech: str) -> Invalid:
    """Нарушение обещания музыки — настоящим валидатором, а не собранное руками: вид и тулы в нём от ядра."""
    invalid = validate(parse({"speech": speech}), TOOLS)
    assert isinstance(invalid, Invalid) and invalid.reason == kn.VIOLATION_MUSIC_PROMISE, invalid
    return invalid


START, VOLUME = _promise(SAID_START), _promise(SAID_VOLUME)


def test_the_violation_carries_the_kind_of_the_promise_as_its_tools():
    """Посылка правила: вид обещания читается из нарушения (тулы, что его исполнили бы), не из слов модели."""
    start_tools, volume_tools = set(kn.MUSIC_PROMISES["start"].tools), set(kn.MUSIC_PROMISES["volume"].tools)
    assert set(START.all[0].allowed) <= start_tools and START.all[0].allowed
    assert set(VOLUME.all[0].allowed) <= volume_tools and VOLUME.all[0].allowed
    assert not start_tools & volume_tools


@pytest.mark.parametrize("text, unasked", [
    ("Робот, расскажи в трёх предложениях, что ты умеешь", True),   # живой ход: о музыке ни слова
    ("Робот, развлеки меня", True),
    ("Робот, включи что-нибудь", True),                              # общий глагол музыку не называет
    ("Робот, включи музыку", False),                                 # просили музыку: правда о плеере уместна
    ("Робот, поставь какой-нибудь бит", False),
    ("Робот, спой песню", False),
])
def test_a_start_promise_is_unasked_only_when_the_human_did_not_name_music(text, unasked):
    assert start_unasked(START, text) is unasked


def test_stop_and_volume_promises_are_never_unasked():
    """«Сделаю потише» при молчащем плеере — правда о состоянии нужна и без слова о музыке (n709: «уснул под неё»)."""
    assert not start_unasked(VOLUME, "Робот, борис уже уснул под нее")
    mixed = Invalid(kn.VIOLATION_MUSIC_PROMISE, "", violations=(
        Violation(kn.VIOLATION_MUSIC_PROMISE, "", (*kn.MUSIC_PROMISES["start"].tools, *kn.MUSIC_PROMISES["volume"].tools)),))
    assert not start_unasked(mixed, "Робот, развлеки меня")
    bare = Invalid(kn.VIOLATION_MUSIC_PROMISE, "speech обещает volume без тула")  # нарушение без тулов: вид неизвестен
    assert not start_unasked(bare, "Робот, развлеки меня")


@pytest.mark.parametrize("stopped, playing, unasked, said", [
    (False, False, True, GENERIC),     # не играет, о музыке не говорили: состояние плеера — не ответ
    (False, False, False, SILENT),
    (False, True, True, PLAYING),      # играет: обещание не исполнено — это о звучащем, говорим как раньше
    (True, False, True, STOPPED),      # ход сам выключил музыку: правда о сделанном
    (True, True, True, STOPPED),
])
def test_the_phrase_key(stopped, playing, unasked, said):
    assert phrases.text(music_promise_key(stopped, playing, unasked)) == said


def test_the_generic_phrase_is_not_a_promise_and_is_in_the_catalog():
    assert kn.INVALID_COMMAND_PHRASE in kn.PHRASE_KEYS
    assert validate(parse({"speech": GENERIC}), TOOLS).speech == GENERIC


class _Ports:
    """Транспорт хода: модель отвечает заготовкой, сказанное кодом — в ``said``."""

    def __init__(self, answers):
        self.answers, self.said, self.executed = list(answers), [], []

    async def ask(self, messages, tools, timeout_s):
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        self.executed += [call.tool for call in actions]
        return [ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, call.tool, kn.TOOL_CLASSES[call.tool],
                             "done", None, dict(call.args)) for n, call in enumerate(actions)]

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


def _run(text: str, invalid: Invalid, music: str = "idle"):
    ports = _Ports([Answer(invalid, "deepseek")])
    session = Session("personality")
    session.set_music(MusicStateRef(music))
    engine = TurnEngine(session, ports, system_prompt="Ты робот.")
    asyncio.run(engine.run(Addressed(text, VOICE)))
    return ports


def test_the_whole_turn_unasked_start_promise_ends_with_the_generic_phrase():
    """Ход целиком: повторы моста кончились нарушением обещания, о музыке человек не говорил, плеер молчит."""
    ports = _run("Робот, развлеки меня", START)
    assert ports.executed == [] and ports.said == [GENERIC]


def test_the_whole_turn_asked_music_still_hears_the_state_of_the_player():
    ports = _run("Робот, включи музыку", START)
    assert ports.said == [SILENT]


def test_the_whole_turn_volume_promise_over_silence_is_unchanged():
    ports = _run("Робот, борис уже уснул под нее", VOLUME)
    assert ports.said == [SILENT]


def test_the_whole_turn_unasked_start_promise_over_playing_music_is_unchanged():
    ports = _run("Робот, развлеки меня", START, music="playing")
    assert ports.said == [PLAYING]


def test_command_is_valid_type_guard():
    """Страховка заготовок: рассказ без обещания — валидная команда, тест не строится на случайном отказе."""
    assert isinstance(validate(parse({"speech": "Я умею рассказывать сказки."}), TOOLS), Command)

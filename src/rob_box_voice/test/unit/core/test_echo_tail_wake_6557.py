"""Вейк в хвосте эха (#6557): фраза из эхо-окна, начатая в хвосте эха, с вейком, которого робот не говорил, — человек.

Сцена из живого лога (робот на Lyrical, ``voice-assistant`` на Sound Pi, 20.12.2026, UTC)::

    13:40:39.865 SpeechEvent started  speech_id=d7b41ff9   ← «Ты Денчик! Имя твоё я помню, а голос пока н…» (97 знаков)
    13:40:51.745 SpeechEvent finished speech_id=d7b41ff9
    13:40:52.221 VAD: речь / 13:40:52.316 тишина            ← через 0,476 с после конца речи: в хвосте эха (0,5 с)
    13:40:52.621 VAD: речь / 13:40:52.715 тишина
    13:40:52.812 VAD: речь / 13:40:52.924 тишина
    13:40:55.926 Фраза 4.10с звучала только в эхо-окне после речи робота — распознаю, пропущу только стоп с вейком
    13:40:56.981 Эхо-окно: фраза 'робот а как ты узнала что у меня дэнчик зовут ты же уже должен был типа' … — молчу

Вопрос владельца пропал молча. Слова «робот» в реплике робота не было: эхо его не принесёт. Конец реплики в журнале
обрезан — в тесте она дописана, вейка в ней нет, как и в живой.
"""

from __future__ import annotations

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_dialog.words import has_wake_word
from rob_box_voice.core import echo_window as ew
from rob_box_voice.core.interrupt_request import InterruptOffer
from voice_robot_wake import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

M = install_dialog_msgs_stub()
WAKE = list(ROBOT_WAKE)
GRACE_S = 2.5

NAME_ID = "d7b41ff9"
NAME_LINE = "Ты Денчик! Имя твоё я помню, а голос пока не узнаю наверняка — поговори со мной ещё."
QUESTION = "робот а как ты узнала что у меня дэнчик зовут ты же уже должен был типа"


class Clock:
    def __init__(self) -> None:
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t

    def at(self, offset: float) -> "Clock":
        self.t = 1000.0 + offset
        return self


@pytest.fixture
def clock() -> Clock:
    return Clock()


@pytest.fixture
def window(clock: Clock) -> ew.EchoWindow:
    return ew.EchoWindow(GRACE_S, "hardware", clock=clock)


def _robot(window: ew.EchoWindow, clock: Clock, events) -> None:
    """``(t, "request", (sid, text))`` — запрос речи; ``(t, "started"|"finished", sid)``; ``(t, "vad", bool)``."""
    for t, kind, value in events:
        clock.at(t)
        if kind == "request":
            sid, line = value
            window.journal.on_request(
                M.SpeechRequest(speech_id=sid, text=line, commit=True, agent="personality", sink="speakers")
            )
        elif kind == "vad":
            window.on_vad(value)
        else:
            code = M.SpeechEvent.KIND_STARTED if kind == "started" else M.SpeechEvent.KIND_FINISHED
            speaking = window.journal.on_event(M.SpeechEvent(kind=code, speech_id=value, agent="personality"))
            if speaking is not None:
                window.on_speech(speaking)


def _question_scene(window: ew.EchoWindow, clock: Clock, line: str | None = NAME_LINE) -> ew.Admission:
    """13:40 20.12, время от ``started`` реплики робота (13:40:39.865); ``line=None`` — журнал запроса не видел."""
    events = [] if line is None else [(-0.9, "request", (NAME_ID, line))]
    events += [
        (0.0, "started", NAME_ID),
        (11.880, "finished", NAME_ID),
        (12.356, "vad", True),
        (12.451, "vad", False),
        (12.756, "vad", True),
        (12.850, "vad", False),
        (12.947, "vad", True),
        (13.059, "vad", False),
    ]
    _robot(window, clock, events)
    clock.at(16.061)
    return window.admit(duration_s=4.10)


def test_the_owners_question_from_the_echo_tail_reaches_the_dialog(window, clock):
    """Голос начался через 0,476 с — в хвосте эха, вердикт прежний; но «робот» робот не говорил: фраза идёт дальше."""
    assert has_wake_word(QUESTION, WAKE) and not has_wake_word(NAME_LINE, WAKE)
    admission = _question_scene(window, clock)
    assert admission.verdict == ew.STOP_ONLY
    assert "#6557" in admission.note
    assert admission.spoken == (ew.Spoken(NAME_ID, NAME_LINE),)
    assert admission.keeps(QUESTION, WAKE)
    assert admission.echo(QUESTION, WAKE, 4.10) is None
    assert admission.for_dialog(QUESTION, WAKE).text == QUESTION


def test_partial_with_a_wake_the_robot_did_not_say_offers_the_interrupt(window, clock):
    """Промежуточный результат той же фразы: диалог узнаёт о ней сразу, как и о любой фразе с вейком."""
    admission = _question_scene(window, clock)
    sent = []
    offer = InterruptOffer(sent.append, M.InterruptRequest, lambda: WAKE, lambda: None, clock=lambda: 1016.0)
    assert offer.offer("робот а как", "u1", admission)
    assert [msg.text_partial for msg in sent] == ["робот а как"]


@pytest.mark.parametrize(
    "line",
    [
        "Я робот, и голос твой пока не узнаю.",  # вейк в реплике робота: эхо может его принести — строго
        None,  # журнал запроса не видел: что говорил робот, не знаем — строго
    ],
)
def test_the_tail_stays_stop_only_when_the_robot_may_have_said_the_wake(window, clock, line):
    admission = _question_scene(window, clock, line)
    assert admission.verdict == ew.STOP_ONLY
    assert not admission.keeps(QUESTION, WAKE)
    echo = admission.echo(QUESTION, WAKE, 4.10)
    assert echo is not None and "[issue 989/#4072] Эхо-окно" in echo.note and "#6557" in echo.note


def test_a_tail_phrase_without_a_wake_is_still_an_echo(window, clock):
    admission = _question_scene(window, clock)
    assert not admission.keeps("а как ты узнала что меня дэнчик зовут", WAKE)
    assert admission.echo("а как ты узнала что меня дэнчик зовут", WAKE, 4.10) is not None


def test_a_clear_stop_still_passes_first(window, clock):
    admission = _question_scene(window, clock, "Я робот, и голос твой пока не узнаю.")
    assert admission.keeps("робот хватит", WAKE)
    assert admission.echo("робот хватит", WAKE, 4.10) is None


def test_a_short_fragment_during_speech_is_unchanged():
    """Обрывок короче 0,8 с при звучащей речи (ревью #4122) — только стоп, даже с вейком, которого робот не говорил."""
    admission = ew.decide({ew.SPEECH}, speaking=True, duration_s=0.5, aec_mode="hardware")
    admission = ew.Admission(admission.verdict, admission.note, spoken=(ew.Spoken(NAME_ID, NAME_LINE),))
    assert admission.verdict == ew.SHORT_STOP_ONLY
    assert not admission.keeps("робот а", WAKE)


@pytest.mark.parametrize(
    "text, spoken, expected",
    [
        (QUESTION, (ew.Spoken(NAME_ID, NAME_LINE),), True),
        (QUESTION, (), False),
        (QUESTION, (ew.Spoken(NAME_ID, NAME_LINE), ew.Spoken("x", "")), False),
        (QUESTION, (ew.Spoken(NAME_ID, NAME_LINE), ew.Spoken("y", "Роббокс на связи.")), False),
        ("а как ты узнала", (ew.Spoken(NAME_ID, NAME_LINE),), False),
    ],
)
def test_unsaid_wake(text, spoken, expected):
    assert ew.unsaid_wake(text, spoken, WAKE) is expected

"""Голос после хвоста эха (#6111): фраза, чей голос звучал только в эхо-окне, но начался позже хвоста эха, — человек.

Сцены из живого лога (Loki, ``voice-assistant`` на Sound Pi, UTC):

17.12, вейк в конце фразы — выброшена эхо-окном::

    10:15:14.922 SpeechEvent started speech_id=700b11b5  ← «Сейчас вайб обычный, без фоновой анимации. …»
    10:15:25.459 SpeechEvent finished speech_id=700b11b5
    10:15:26.991 VAD: речь / 10:15:27.087 тишина         ← через 1,53 с после конца речи
    10:15:27.695 VAD: речь / 10:15:27.791 тишина
    10:15:30.723 Фраза 5.08с звучала только в эхо-окне после речи робота — распознаю, пропущу только стоп с вейком
    10:15:32.237 Эхо-окно: фраза 'ну поменяй себе вайп гипножабый робот' … — молчу (эхо собственного голоса)

17.12, ответ на вопрос робота — выброшен так же::

    07:33:49.064 SpeechEvent started speech_id=19767dbb  ← «Доброе утро! … Как спалось?»
    07:33:57.965 SpeechEvent finished speech_id=19767dbb
    07:34:00.089 VAD: речь / 07:34:00.183 тишина         ← через 2,12 с
    07:34:03.227 Фраза 4.83с звучала только в эхо-окне …
    07:34:05.520 Эхо-окно: фраза 'без тебя плохо спалось' … — молчу

13.12, слова робота после хвоста — эхо по словам (фраза оператора «ха ха ха ха» продублирована ReSpeaker)::

    11:02:23.929 SpeechEvent started speech_id=8f282f71  ← «раз два три»
    11:02:25.090 SpeechEvent finished speech_id=8f282f71
    11:02:26.070 VAD: речь … 11:02:26.870 тишина         ← через 0,98 с, три всплеска
    11:02:29.441 SpeechEvent started speech_id=2abd7745  ← «ха ха ха ха»
    11:02:29.896 Фраза 4.86с звучала только в эхо-окне …
    11:02:31.319 Эхо-окно: фраза 'ха ха ха ха' … — молчу
"""

from __future__ import annotations

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_voice.core import echo_window as ew
from voice_robot_wake import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

M = install_dialog_msgs_stub()
WAKE = list(ROBOT_WAKE)
GRACE_S = 2.5

VIBE_ID = "700b11b5"
VIBE_LINE = "Сейчас вайб обычный, без фоновой анимации. Но гипножабу могу включить снова, если хочешь."
VIBE_ASK = "ну поменяй себе вайп гипножабый робот"

MORNING_ID = "19767dbb"
MORNING_LINE = "Доброе утро! Я РОББОКС, кексик — это не про меня, но звучит вкусно. Как спалось?"
MORNING_ANSWER = "без тебя плохо спалось"

COUNT_ID, LAUGH_ID = "8f282f71", "2abd7745"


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


def _vibe_scene(window: ew.EchoWindow, clock: Clock) -> ew.Admission:
    """10:15 17.12, время от ``started`` реплики робота (10:15:14.922)."""
    _robot(
        window,
        clock,
        [
            (-1.1, "request", (VIBE_ID, VIBE_LINE)),
            (0.0, "started", VIBE_ID),
            (10.537, "finished", VIBE_ID),
            (12.069, "vad", True),
            (12.165, "vad", False),
            (12.773, "vad", True),
            (12.869, "vad", False),
        ],
    )
    clock.at(15.801)
    return window.admit(duration_s=5.08)


def test_wake_phrase_started_after_the_echo_tail_goes_to_the_dialog(window, clock):
    """Голос начался через 1,53 с после речи робота — эхо так поздно не начинается: человек, не стоп-окно."""
    admission = _vibe_scene(window, clock)
    assert admission.verdict == ew.PASS
    assert "#6111" in admission.note and "1.53" in admission.note
    assert admission.heard == frozenset({ew.GRACE})
    assert admission.spoken == (ew.Spoken(VIBE_ID, VIBE_LINE),)  # слова сверяются с речью робота
    assert admission.keeps(VIBE_ASK, WAKE)
    assert admission.echo(VIBE_ASK, WAKE, 5.08) is None


def test_answer_to_the_robots_question_started_after_the_tail_goes_to_the_dialog(window, clock):
    """07:34 17.12, время от ``started`` (07:33:49.064): «…Как спалось?» — «без тебя плохо спалось» через 2,12 с."""
    _robot(
        window,
        clock,
        [
            (-1.1, "request", (MORNING_ID, MORNING_LINE)),
            (0.0, "started", MORNING_ID),
            (8.901, "finished", MORNING_ID),
            (11.025, "vad", True),
            (11.119, "vad", False),
        ],
    )
    clock.at(14.163)
    admission = window.admit(duration_s=4.83)
    assert admission.verdict == ew.PASS and "2.12" in admission.note
    assert admission.echo(MORNING_ANSWER, WAKE, 4.83) is None


def test_robot_words_started_after_the_tail_are_still_an_echo_by_words(window, clock):
    """11:02 13.12, время от ``started`` «раз два три» (11:02:23.929): голос через 0,98 с — не стоп-окно, но слова
    фразы — следующая реплика робота «ха ха ха ха», уже звучащая при доставке: эхо словами (#4145)."""
    _robot(
        window,
        clock,
        [
            (-1.154, "request", (COUNT_ID, "раз два три")),
            (0.0, "started", COUNT_ID),
            (1.161, "finished", COUNT_ID),
            (2.141, "vad", True),
            (2.331, "vad", False),
            (2.429, "vad", True),
            (2.637, "vad", False),
            (2.830, "vad", True),
            (2.941, "vad", False),
            (4.112, "request", (LAUGH_ID, "ха ха ха ха")),
            (5.512, "started", LAUGH_ID),
        ],
    )
    clock.at(5.967)
    admission = window.admit(duration_s=4.86)
    assert admission.verdict == ew.PASS and "во время TTS" in admission.note
    echo = admission.echo("ха ха ха ха", WAKE, 4.86)
    assert echo is not None and echo.speech_id == LAUGH_ID


@pytest.mark.parametrize(
    "began_s, verdict",
    [
        (0.2, ew.STOP_ONLY),  # эхо 0,2–0,6 с после конца реплики (#4072) — в хвосте
        (0.49, ew.STOP_ONLY),
        (ew.ECHO_TAIL_S, ew.PASS),  # граница — как у окна ответа (#4509)
        (2.12, ew.PASS),
        (None, ew.STOP_ONLY),  # начало неизвестно (кусок без фронтов, нет VAD) — как было
    ],
)
def test_only_the_echo_tail_keeps_the_stop_only_window(began_s, verdict):
    admission = ew.decide({ew.GRACE}, speaking=False, duration_s=4.0, aec_mode="hardware", began_s=began_s)
    assert admission.verdict == verdict


def test_voice_in_the_tail_passes_a_stop_or_a_wake_the_robot_did_not_say(window, clock):
    """Голос начался в хвосте эха (0,3 с) — стоп-окно как раньше: фраза без вейка молчит, стоп с вейком проходит; с
    #6557 проходит и вейк, которого в реплике робота не было («…гипножабый робот» после «Сейчас вайб обычный…»)."""
    _robot(
        window,
        clock,
        [
            (-1.1, "request", (VIBE_ID, VIBE_LINE)),
            (0.0, "started", VIBE_ID),
            (10.537, "finished", VIBE_ID),
            (10.837, "vad", True),
            (11.9, "vad", False),
        ],
    )
    clock.at(14.9)
    admission = window.admit(duration_s=4.5)
    assert admission.verdict == ew.STOP_ONLY
    assert not admission.keeps("ну поменяй себе вайп гипножабый", WAKE)
    assert admission.keeps(VIBE_ASK, WAKE)
    assert admission.keeps("робот стоп", WAKE)


def test_short_phrase_delivered_while_the_robot_speaks_again_stays_a_stop_candidate():
    """Голос после хвоста, но фраза короче порога и доехала, когда робот снова говорит, — короткий обрывок при
    звучащей речи (ревью #4122): проходит только ясный стоп с вейком."""
    admission = ew.decide({ew.GRACE}, speaking=True, duration_s=0.6, aec_mode="hardware", began_s=1.0)
    assert admission.verdict == ew.SHORT_STOP_ONLY


def test_reply_window_keeps_its_own_verdicts():
    """Окно ответа (#4509) решает по-своему: начатая позже хвоста — человек без сверки слов."""
    late = ew.decide({ew.GRACE}, speaking=False, duration_s=4.0, aec_mode="hardware", reply_open=True, began_s=1.5)
    early = ew.decide({ew.GRACE}, speaking=False, duration_s=4.0, aec_mode="hardware", reply_open=True, began_s=0.2)
    assert (late.verdict, early.verdict) == (ew.REPLY_AFTER, ew.REPLY)


def test_a_phrase_the_ear_noticed_is_judged_by_when_it_sounded(window, clock, monkeypatch):
    """#7419: у тихой фразы всплесков VAD нет, а доехала она через две секунды, уже за эхо-окном. Когда звучала - говорит ухо."""
    monkeypatch.setattr(ew.time, "time", clock)
    _robot(
        window,
        clock,
        [(-1.1, "request", (MORNING_ID, MORNING_LINE)), (0.0, "started", MORNING_ID), (8.9, "finished", MORNING_ID)],
    )
    clock.at(12.0)
    window.on_far(1000.0 + 9.5, 1000.0 + 10.5)
    admission = window.admit(duration_s=1.0)
    assert (admission.verdict, admission.heard) == (ew.PASS, frozenset({ew.GRACE}))
    assert admission.echo("звучит вкусно как спалось", WAKE, 1.0) is not None and admission.echo(MORNING_ANSWER, WAKE, 1.0) is None
    clock.at(32.0)
    window.on_far(1000.0 + 29.0, 1000.0 + 30.0)
    assert window.admit(duration_s=1.0).heard == frozenset({ew.FREE})

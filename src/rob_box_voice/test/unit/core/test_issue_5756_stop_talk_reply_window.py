"""#5756, шаг 2б: короткий ответ человека сразу за словами робота на остановке не отсеивается как их эхо.

Ядро диалога 0.7.67: робот на остановке маршрута сказал слова - вереница кладёт в сессию кадр ``StopTalk`` и ждёт
ответа; фраза без «робот» в окне - ход. Но ``stt_node`` фразу, чей голос звучал только в эхо-окне после речи робота
(2,5 с), пропускает лишь как стоп с вейком (#989, #4072). Типичный ответ в кабинете («Нет, спасибо») именно такой:
начат через полсекунды-секунду после вопроса и длится секунду. Поэтому ``dialog_node`` объявляет окно ответа
владельцу микрофона тем же событием, что после приветствия (#4509): ``stop_talk.watch`` → ``/dialog/reply_window``.

Здесь - связка «кадр сессии → событие → эхо-окно» на настоящих ``Session`` и ``EchoWindow``.
"""

from __future__ import annotations

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_dialog import knowledge as kn
from rob_box_dialog import stop_talk
from rob_box_voice.core import echo_window as ew

M = install_dialog_msgs_stub()

from rob_box_dialog.session import Session  # noqa: E402
from voice_robot_wake import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

WAKE = list(ROBOT_WAKE)
GRACE_S = 2.5
PITCH, PITCH_ID = "Здравствуйте! Печенье к чаю не желаете?", "pitch001"
ANSWER = "нет спасибо"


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


@pytest.fixture
def session(clock: Clock, window: ew.EchoWindow) -> Session:
    """Сессия диалога, чьё окно ответа остановки хост объявляет эхо-окну (в узле - через топик)."""
    made = Session("personality", clock=clock)
    stop_talk.watch(made, window.on_reply_window)
    return made


def _pitch(window: ew.EchoWindow, clock: Clock) -> None:
    """Слова робота на остановке звучат 0-3 с."""
    window.journal.on_request(M.SpeechRequest(speech_id=PITCH_ID, text=PITCH, commit=True, agent="personality"))
    for offset, kind in (
        (0.0, M.SpeechEvent.KIND_STARTED),
        (3.0, M.SpeechEvent.KIND_FINISHED),
    ):
        clock.at(offset)
        speaking = window.journal.on_event(M.SpeechEvent(kind=kind, speech_id=PITCH_ID, agent="personality"))
        if speaking is not None:
            window.on_speech(speaking)


def _open_stop_window(session: Session, clock: Clock, seconds: float) -> None:
    """Вереница ядра: слова отзвучали - кадр ``StopTalk`` (``turn.reply_at_stop``)."""
    clock.at(3.0)
    session.push_scene(
        kn.STOP_TALK_SCENE,
        "code",
        ttl_s=seconds + kn.STOP_REPLY_STT_LAG_S,
        payload=stop_talk.frame(session.now(), seconds),
    )


def _voice(window: ew.EchoWindow, clock: Clock, began: float, ended: float) -> ew.Admission:
    """Голос ``began``-``ended`` секунд от начала слов робота; фраза доехала после паузы."""
    clock.at(began)
    window.on_vad(True)
    clock.at(ended)
    window.on_vad(False)
    clock.at(ended + 0.8)
    return window.admit(duration_s=ended - began)


def test_short_answer_right_after_the_question_is_heard_while_the_stop_window_is_open(window, clock, session):
    _pitch(window, clock)
    _open_stop_window(session, clock, kn.STOP_REPLY_WINDOW_S)
    admission = _voice(window, clock, 3.8, 4.8)  # целиком в эхо-окне: 3,0-5,5 с
    assert admission.verdict == ew.REPLY_AFTER, admission.note
    assert admission.keeps(ANSWER, WAKE) and admission.echo(ANSWER, WAKE, 1.0) is None


def test_without_the_stop_window_an_answer_after_the_echo_tail_still_passes(window, clock):
    """До правки ответ в эхо-окне молчал. С #6111 ответ, начатый позже хвоста эха (0,8 с), — человек и без окна:
    обычная фраза (:data:`PASS`), слова сверяются с речью робота — «нет спасибо» не её эхо."""
    _pitch(window, clock)
    admission = _voice(window, clock, 3.8, 4.8)
    assert admission.verdict == ew.PASS
    assert admission.keeps(ANSWER, WAKE) and admission.echo(ANSWER, WAKE, 1.0) is None


def test_without_the_stop_window_an_answer_in_the_echo_tail_is_dropped_as_echo(window, clock):
    """Начатый в хвосте эха (0,2 с) — без окна ответа молчит, как до правки: только стоп с вейком."""
    _pitch(window, clock)
    admission = _voice(window, clock, 3.2, 4.2)
    assert admission.verdict == ew.STOP_ONLY
    assert not admission.keeps(ANSWER, WAKE) and admission.echo(ANSWER, WAKE, 1.0) is not None


def test_echo_of_the_question_in_the_stop_window_is_still_echo(window, clock, session):
    """Окно ответа эхо не узаконивает: хвост собственных слов робота сверяется словами и отсеивается."""
    _pitch(window, clock)
    _open_stop_window(session, clock, kn.STOP_REPLY_WINDOW_S)
    admission = _voice(window, clock, 3.1, 4.5)  # начат в хвосте эха
    assert admission.verdict == ew.REPLY
    assert admission.echo("печенье к чаю не желаете", WAKE, 1.4) is not None
    assert admission.echo(ANSWER, WAKE, 1.4) is None


def test_stop_window_is_open_for_the_window_and_the_recognition_lag_then_closes(window, clock, session):
    _pitch(window, clock)
    _open_stop_window(session, clock, kn.STOP_REPLY_WINDOW_AFTER_WORDS_S)
    lasts = kn.STOP_REPLY_WINDOW_AFTER_WORDS_S + kn.STOP_REPLY_STT_LAG_S
    assert window.reply_open()
    clock.at(3.0 + lasts - 0.1)
    assert window.reply_open()
    clock.at(3.0 + lasts + 0.1)
    assert not window.reply_open(), "событие закрытия потерялось - окно истекает по своему сроку"


def test_reply_turn_or_stop_takes_the_frame_and_the_reply_window_closes(window, clock, session):
    """Окно закрыто — решают общие правила эхо-окна: голос через 1,2 с после речи робота — обычная фраза со сверкой
    слов (#6111), а не :data:`REPLY_AFTER` окна ответа."""
    _pitch(window, clock)
    _open_stop_window(session, clock, kn.STOP_REPLY_WINDOW_S)
    clock.at(4.0)
    session.pop_scene(kn.STOP_TALK_SCENE)  # ход-ответ начался (``turn.heard_by_chains``) или вереницу погасили
    assert not window.reply_open()
    admission = _voice(window, clock, 4.2, 5.2)
    assert admission.verdict == ew.PASS, "окно ответа закрыто - вердикт общий, не окна ответа"
    assert admission.echo("печенье к чаю не желаете", WAKE, 1.0) is not None

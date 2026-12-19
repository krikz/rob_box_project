"""#6418: первые слова собственной реплики — не фраза человека.

Живой робот 19.12.2026 (docker logs voice-assistant, UTC):

    12:44:27.504 SpeechEvent started speech_id=bbb71d75  ← «Сочиняю песню — будет через пару минут, а пока послушай вот это.»
    12:44:28.088 VAD «речь», 12:44:28.197 VAD «тишина»
    12:44:31.130 🎤 [hardware AEC] Фраза 4.57с во время TTS — обрабатываем (возможно прерывание)
    12:44:32.444 ✅ ПРИНЯТО (respeaker): сочиняю песню
    12:44:32.451 [backlog] accumulated reason=no_wake entries=1

В комнате никто не говорил. Сверка слов #4145 берёт фразы от трёх слов; в начале реплики аппаратное подавление эха
ещё не сошлось, и ReSpeaker отдаёт именно её первые слова короткой фразой. За 15–19.12 таких принятых фраз из двух
слов — пять, все — начало реплики; единственная короткая фраза не из начала («да» на «…Скажи «да» — поеду.») — ответ
человека.
"""

from __future__ import annotations

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_voice.core import echo_window as ew
from voice_robot_wake import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

M = install_dialog_msgs_stub()
WAKE = list(ROBOT_WAKE)
GRACE_S = 2.5
SONG_ID = "bbb71d75"
SONG = "Сочиняю песню — будет через пару минут, а пока послушай вот это."
WAIT_ID = "2eef8967"
WAIT = "Секунду, музыка запускается."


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
    """``(t, "request", (sid, text))``; ``(t, "started"|"finished", sid)``; ``(t, "vad", bool)``."""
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


def _heard_over(window: ew.EchoWindow, clock: Clock, line: str, sid: str = SONG_ID) -> ew.Admission:
    """Реплика ``line`` звучит с нуля, голос в микрофоне 0,58–0,69 с, фраза 4,57 с доехала на 3,63 с (робот говорит)."""
    _robot(
        window,
        clock,
        [
            (-4.9, "request", (WAIT_ID, WAIT)),
            (-3.64, "started", WAIT_ID),
            (-0.1, "request", (sid, line)),
            (0.0, "started", sid),
            (0.1, "finished", WAIT_ID),
            (0.58, "vad", True),
            (0.69, "vad", False),
        ],
    )
    clock.at(3.63)
    return window.admit(duration_s=4.57)


def test_the_first_two_words_of_the_sounding_line_are_echo_as_in_the_log(window, clock):
    admission = _heard_over(window, clock, SONG)
    assert admission.verdict == ew.PASS and "во время TTS" in admission.note
    echo = admission.echo("сочиняю песню", WAKE, 4.57)
    assert echo is not None and echo.speech_id == SONG_ID
    assert echo.note.startswith(f"🔁 [echo] фраза — первые слова речи робота speech_id={SONG_ID} — не беру")


@pytest.mark.parametrize(
    "line, heard",
    [
        ("Пётр Сергеевич, в санузле мужчина в красном, с усами.", "петр сергеевич"),
        ("Еду: столовая, аудитория 101, холл. Делаю: поездка.", "еду столовая"),
        ("Еду, секунду.", "еду секунду"),
        ("Чёрная рамка это метка, по ней навигация держится, а лица ищу отдельно.", "черная рамка"),
    ],
    ids=["обращение", "маршрут", "вся-реплика", "ё-и-е"],
)
def test_other_openings_from_the_same_week_are_echo_too(window, clock, line, heard):
    assert _heard_over(window, clock, line).echo(heard, WAKE, 4.57) is not None


def test_two_words_from_the_middle_of_the_line_pass_as_before(window, clock):
    """«друзья, слышали?» из #4145: слова есть в речи робота, но не с начала — пара слов человека, как раньше."""
    admission = _heard_over(window, clock, "Дорогие друзья! Слушайте и не говорите, что не слышали!")
    assert admission.echo("друзья слышали", WAKE, 4.57) is None


def test_one_word_is_left_alone_even_when_it_opens_the_line(window, clock):
    """«Добрый день, Денчик!» → «добрый» (15.12 09:24): одно слово не трогаем — так отвечает и человек."""
    admission = _heard_over(window, clock, "Добрый день, Денчик! Сколько лет, сколько зим.")
    assert admission.echo("добрый", WAKE, 4.57) is None


def test_answer_from_inside_the_line_is_a_human(window, clock):
    """18.12 07:28: «Поехать: Пётр Сергеевич? Скажи «да» — поеду.» → «да» — ответ человека."""
    admission = _heard_over(window, clock, "Поехать: Пётр Сергеевич? Скажи «да» — поеду.")
    assert admission.echo("да", WAKE, 4.57) is None
    assert admission.echo("да поехали", WAKE, 4.57) is None


def test_voice_known_by_name_is_a_human_even_with_the_robots_opening_words(window, clock):
    admission = _heard_over(window, clock, SONG)
    assert admission.echo("сочиняю песню", WAKE, 4.57, human_voice=True) is None


def test_three_words_still_go_through_the_old_comparison(window, clock):
    echo = _heard_over(window, clock, SONG).echo("сочиняю песню будет", WAKE, 4.57)
    assert echo is not None and "слов 3/3" in echo.note


def test_stop_with_wake_over_the_line_passes(window, clock):
    admission = _heard_over(window, clock, "Робот, стоп — так меня останавливают.")
    assert admission.echo("Робот, стоп", WAKE, 4.57) is None


def test_the_same_words_said_after_the_robot_fell_silent_are_a_human(window, clock):
    """Человек переспросил «сочиняю песню?» через две секунды после конца речи: голос поверх речи не звучал."""
    _robot(
        window,
        clock,
        [
            (-0.1, "request", (SONG_ID, SONG)),
            (0.0, "started", SONG_ID),
            (7.1, "finished", SONG_ID),
            (9.1, "vad", True),
            (10.0, "vad", False),
        ],
    )
    clock.at(13.1)
    admission = window.admit(duration_s=2.4)
    assert admission.over == ()
    assert admission.echo("сочиняю песню", WAKE, 2.4) is None


def test_opening_of_compares_words_as_the_rest_of_the_window_does():
    line = ew.Spoken(SONG_ID, SONG)
    assert ew.opening_of("Сочиняю, песню!", (line,)).speech_id == SONG_ID
    assert ew.opening_of("песню сочиняю", (line,)) is None
    assert ew.opening_of("сочиняю", (line,)) is None
    assert ew.opening_of("сочиняю песню", ()) is None
    assert ew.opening_of("", (line,)) is None
    assert ew.ECHO_OPENING_WORDS == 2 < ew.ECHO_MIN_WORDS

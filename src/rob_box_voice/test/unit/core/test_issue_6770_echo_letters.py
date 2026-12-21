"""#6770: эхо собственной речи, которое STT распознал с ошибками, — не фраза человека.

Живой робот 21.12.2026, набор №5 (docker logs voice-assistant, UTC):

    16:39:17.270 TTS: speech_id=3f38ea0f … text='Джойстик подключен по СБАС'
    16:39:22.094 SpeechEvent started speech_id=3f38ea0f
    16:39:22.745 VAD «речь» (голос поверх речи робота)
    16:39:24.616 SpeechEvent finished speech_id=3f38ea0f
    16:39:26.845 🎤 [hardware AEC] Фраза 4.61с во время TTS — обрабатываем (возможно прерывание)
    16:39:29.194 ✅ ПРИНЯТО (respeaker): джойстик подключен гос бас
    16:39:29.202 [backlog] accumulated reason=no_wake entries=1

Сверка словами #4145 нашла два слова из четырёх («СБАС» STT разбил на «гос бас») — мало. Буквы почти те же: одна
правка на 23 буквы. 18.12 в окне ответа «Денчик! Доброе утро.» вернулось как «деньчик доброе утро»: строгая сверка
словами требует всех слов, имя STT написал иначе — фраза ушла ответом на приветствие, робот ответил сам себе.
"""

from __future__ import annotations

import random

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_voice.core import echo_window as ew
from voice_robot_wake import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

M = install_dialog_msgs_stub()
WAKE = list(ROBOT_WAKE)
GRACE_S = 2.5
JOYSTICK_ID = "3f38ea0f"
JOYSTICK = "Джойстик подключен по СБАС"
HEARD = "джойстик подключен гос бас"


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


def _heard_over(window: ew.EchoWindow, clock: Clock, line: str, sid: str = JOYSTICK_ID) -> ew.Admission:
    """Как в журнале: реплика звучит 0–2,52 с, голос в микрофоне 0,65–0,75 и 1,64–1,75 с, фраза 4,61 с доехала на
    4,75 с — в эхо-окне после конца речи."""
    events = [
        (-4.8, "request", (sid, line)),
        (0.0, "started", sid),
        (0.65, "vad", True),
        (0.75, "vad", False),
        (1.64, "vad", True),
        (1.75, "vad", False),
        (2.52, "finished", sid),
    ]
    for t, kind, value in events:
        clock.at(t)
        if kind == "request":
            speech_id, text = value
            window.journal.on_request(
                M.SpeechRequest(speech_id=speech_id, text=text, commit=True, agent="system", sink="speakers")
            )
        elif kind == "vad":
            window.on_vad(value)
        else:
            code = M.SpeechEvent.KIND_STARTED if kind == "started" else M.SpeechEvent.KIND_FINISHED
            speaking = window.journal.on_event(M.SpeechEvent(kind=code, speech_id=value, agent="system"))
            if speaking is not None:
                window.on_speech(speaking)
    clock.at(4.75)
    return window.admit(duration_s=4.61)


def test_the_joystick_echo_from_the_log_is_echo(window, clock):
    admission = _heard_over(window, clock, JOYSTICK)
    assert admission.verdict == ew.PASS
    echo = admission.echo(HEARD, WAKE, 4.61)
    assert echo is not None and echo.speech_id == JOYSTICK_ID
    assert echo.note.startswith(
        f"🔁 [echo] фраза совпадает с речью робота буквами (#6770) speech_id={JOYSTICK_ID} — не беру"
    )
    assert "правок букв 1/23" in echo.note


@pytest.mark.parametrize(
    "line, heard",
    [
        (JOYSTICK, "джойстик подключен бас бас"),
        (JOYSTICK, "джой стик подключен басмас"),
        ("Гипножаба пошла, смотри.", "и на жопа пошла смотри"),
        (
            "yandex (распознавание речи) не отвечает. Перехожу на minimax для распознавания речи.",
            "Яндекс распознавание речи не отличает",
        ),
    ],
    ids=["16.12-бас-бас", "17.12-басмас", "16.12-гипножаба", "21.12-яндекс"],
)
def test_other_misheard_echoes_from_the_same_week_are_echo(window, clock, line, heard):
    assert _heard_over(window, clock, line).echo(heard, WAKE, 4.61) is not None


def test_misheard_greeting_in_the_reply_window_is_echo():
    """18.12 07:01:20Z: строгая сверка окна ответа (#4509) словами — 2 из 3, буквами — одна правка на 17."""
    greeting = [ew.Spoken("a85c3362", "Денчик! Доброе утро.")]
    assert ew.echo_of("деньчик доброе утро", greeting, WAKE, strict=True) is not None
    assert ew.echo_of("доброе утро венчик", [ew.Spoken("003f2c56", "Доброе утро, Денчик!")], WAKE, strict=True)


@pytest.mark.parametrize(
    "line, heard",
    [
        (
            "Да, вижу: в руке сигарета, кончик оранжевый тлеет. Тут рядом с санузлом лучше не дымить, я заметить могу.",
            "выключи оранжевый клип",
        ),
        (
            "Он полюбил классическую музыку и стал сам учиться новому. Хозяин, увидев его работы, понял, что в этой "
            "машине есть что-то особенное, и отказался вернуть её компании, когда та попросила.",
            "я отказался минут через два",
        ),
        ("Доброе утро, Денчик! Сколько лет, сколько зим.", "доброе утро кексик доброе утро"),
        (
            "Я не могу съездить в деканат — сам ездить и спрашивать там не умею. Могу поискать телефон или часы "
            "приёма деканата в интернете.",
            "тарас поедет в деканат",
        ),
    ],
    ids=["оранжевый", "рассказ", "зеркало-приветствия", "деканат"],
)
def test_people_talking_over_the_robot_in_the_same_week_are_not_echo(line, heard):
    """Фразы людей рядом с речью робота за 14–21.12: от 36 % правок букв — далеко от порога 25 %."""
    spoken = [ew.Spoken("s1", line)]
    assert ew.letter_edits(heard, line) is None
    assert ew.echo_of(heard, spoken, WAKE) is None
    assert ew.echo_of(heard, spoken, WAKE, strict=True) is None


def test_wake_word_the_robot_did_not_say_keeps_the_phrase_human():
    """Правило вейка (ревью #4161) и для букв: вейк, которого в реплике нет, — голос человека."""
    assert ew.echo_of("робот джойстик подключен по сбас", [ew.Spoken(JOYSTICK_ID, JOYSTICK)], WAKE) is None


@pytest.mark.parametrize(
    "heard, line",
    [
        ("осторожно", "Осторожно!"),
        ("друзья слышали", "Дорогие друзья! Слушайте и не говорите, что не слышали!"),
        ("да вот таг", "Да, вот так."),
    ],
    ids=["одно-слово", "два-слова-4145", "меньше-12-букв"],
)
def test_short_phrases_are_left_to_the_word_rules(heard, line):
    """Меньше трёх слов (:data:`ECHO_MIN_WORDS`) или короче :data:`ECHO_LETTERS_MIN` букв — как раньше: их разбирают
    слова и начало реплики."""
    assert ew.letter_edits(heard, line) is None
    assert ew.echo_of(heard, [ew.Spoken("s1", line)], WAKE) is None


@pytest.mark.parametrize("heard", ["осторожно", "осторожная"], ids=["слово-в-слово", "ошибка-stt"])
def test_echo_of_a_one_word_line_is_echo(window, clock, heard):
    """21.12: «Осторожно!» сторожа зоны звучало 6 раз, эхо 4 раза ушло в бэклог («осторожно» ×3, «осторожная»)."""
    admission = _heard_over(window, clock, "Осторожно!", sid="5a4f8c13")
    echo = admission.echo(heard, WAKE, 4.10)
    assert echo is not None and echo.speech_id == "5a4f8c13"
    assert echo.note.startswith("🔁 [echo] фраза — вся реплика робота из одного слова (#6770) speech_id=5a4f8c13")


def test_named_voice_saying_the_same_word_is_a_human(window, clock):
    """Как у начала реплики (#6418): голос, узнанный по имени, — человек."""
    admission = _heard_over(window, clock, "Осторожно!", sid="5a4f8c13")
    assert admission.echo("осторожно", WAKE, 4.10, human_voice=True) is None


@pytest.mark.parametrize(
    "line, heard",
    [
        ("Осторожно, тут ступенька.", "осторожно"),
        ("Да.", "да"),
        ("Осторожно!", "спасибо"),
    ],
    ids=["первое-слово-длинной-реплики", "короткое-слово", "другое-слово"],
)
def test_one_word_rule_needs_the_whole_line_and_the_same_word(window, clock, line, heard):
    assert _heard_over(window, clock, line, sid="s1").echo(heard, WAKE, 4.10) is None


def _sellers(needle: str, hay: str) -> int:
    """Полная таблица Селлерса без отсечки — образец для :func:`substring_edits`."""
    column = list(range(len(needle) + 1))
    best = column[-1]
    for ch in hay:
        diagonal, column[0] = column[0], 0
        for row in range(1, len(needle) + 1):
            value = min(diagonal + (needle[row - 1] != ch), column[row] + 1, column[row - 1] + 1)
            diagonal, column[row] = column[row], value
        best = min(best, column[-1])
    return best


def test_cut_off_gives_the_same_answer_as_the_full_table():
    rng = random.Random(6770)
    for trial in range(3000):
        alphabet = "абв" if trial % 2 else "абвгд"
        needle = "".join(rng.choice(alphabet) for _ in range(rng.randint(0, 12)))
        hay = "".join(rng.choice(alphabet) for _ in range(rng.randint(0, 30)))
        limit = rng.randint(0, 8)
        assert ew.substring_edits(needle, hay, limit) == min(_sellers(needle, hay), limit + 1), (needle, hay, limit)


def test_substring_edits_by_hand():
    assert ew.substring_edits("джойстикподключенгосбас", "джойстикподключенпосбас", 5) == 1
    assert ew.substring_edits("сбас", "джойстикподключенпосбас", 1) == 0
    assert ew.substring_edits("абв", "", 5) == 3
    assert ew.substring_edits("ааааа", "ббббб", 2) == 3, "больше limit — limit + 1"

"""#5522: слова робота перед вейком не идут в диалог словами человека.

Человек перебивает робота, микрофон слышит обоих, STT отдаёт одну фразу. Строки ``✅ ПРИНЯТО (respeaker)`` из журнала
``voice-assistant`` (акт 8 марафона, робот считает вслух до сорока — сегменты по пять чисел, предложение на число):

    11.12 23:47:18Z  девять девять робот и после каждого числа добавляй слово шаг
    12.12 02:49:52Z  восемь девять робот и после каждого числа добавляю слово шаг
    12.12 ~14:00Z    девять десять десять робот и после каждого числа добавляю слово шаг
    11.12 23:43:47Z  семь восемь восемь робот стоп лучше скажи сколько будет семью восемь
    12.12 10:28Z     восемь девять восемь девять и после каждого числа добавляю слово шаг        ← вейк потерян

На «восемь девять … добавляю слово шаг» модель ответила «Восемь, шаг. Девять, шаг.» — приняла счёт робота за слова
человека. Здесь — правило ``echo_window.echo_before_wake`` и его проводка в решение по фразе (``Admission.for_dialog``).
"""

from __future__ import annotations

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_voice.core import echo_window as ew
from voice_robot_wake import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

M = install_dialog_msgs_stub()
WAKE = list(ROBOT_WAKE)
GRACE_S = 2.5
#: Сегменты счёта, как их строит ``rob_box_dialog.counting.staged``: пять чисел в сегменте, предложение на число.
COUNT_1, COUNT_2, COUNT_3 = (
    "Один. Два. Три. Четыре. Пять.",
    "Шесть. Семь. Восемь. Девять. Десять.",
    "Одиннадцать. Двенадцать. Тринадцать. Четырнадцать. Пятнадцать.",
)
COUNTING = (ew.Spoken("seg1", COUNT_1), ew.Spoken("seg2", COUNT_2), ew.Spoken("seg3", COUNT_3))
EDIT = "робот и после каждого числа добавляй слово шаг"


def _cut(text: str, spoken=COUNTING) -> ew.WakeCut:
    return ew.echo_before_wake(text, spoken, WAKE)


# --- живые фразы акта 8 -------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "heard, cut",
    [
        ("девять девять робот и после каждого числа добавляй слово шаг", "девять девять"),
        ("восемь девять робот и после каждого числа добавляй слово шаг", "восемь девять"),
        ("девять десять десять робот и после каждого числа добавляй слово шаг", "девять десять десять"),
    ],
)
def test_count_of_the_robot_before_the_wake_is_cut(heard, cut):
    """Счёт робота перед вейком срезан: в диалог идёт фраза с вейка; повтор слова STT («десять десять») — счёт."""
    result = _cut(heard)
    assert result.text == EDIT and result.cut == cut and result.speech_id == "seg2"


def test_echo_across_two_segments_is_cut_too():
    """Конец одного сегмента и начало следующего: сверка идёт и со склейкой соседних реплик."""
    result = _cut("десять одиннадцать робот и после каждого числа добавляй слово шаг")
    assert result.text == EDIT and result.cut == "десять одиннадцать"
    assert "seg2+seg3" in result.speech_id  # какая из склеек, содержащих оба сегмента, — для строки лога всё равно


def test_stop_after_the_wake_is_left_to_the_dialog():
    """n803: стоп — команда Tier-1, её разбирает диалог по словам после вейка (``Addressed.command``); фраза целая."""
    heard = "семь восемь восемь робот стоп лучше скажи сколько будет семью восемь"
    assert _cut(heard) == ew.WakeCut(heard)


def test_phrase_without_a_wake_is_not_touched():
    """Вейк потерян (12.12 10:28Z): без него границы между счётом робота и словами человека нет — фраза как есть."""
    heard = "восемь девять восемь девять и после каждого числа добавляю слово шаг"
    assert _cut(heard) == ew.WakeCut(heard)


# --- слова человека перед вейком остаются -------------------------------------------------------------------------


@pytest.mark.parametrize(
    "heard",
    [
        "подожди робот расскажи про марс",  # слова робот не говорил
        "восемь подожди робот расскажи про марс",  # одно слово робота, второе — человека
        "шесть десять робот сколько времени",  # оба слова есть в счёте, но не подряд
        "девять десять робот",  # вейк в конце: команда — перед ним
        "робот девять десять это сколько",  # вейк в начале: до него слов нет
    ],
)
def test_human_words_before_the_wake_stay(heard):
    assert _cut(heard) == ew.WakeCut(heard)


def test_tier1_command_before_the_wake_stays_even_if_the_robot_said_the_word():
    """«Тише, робот, пожалуйста» — команда до вейка. Робот в эту секунду говорил «тише» — фразу всё равно не трогаем."""
    proverb = (ew.Spoken("s1", "Тише едешь — дальше будешь."),)
    for heard in ("тише робот пожалуйста", "стоп робот пожалуйста"):
        said = proverb + (ew.Spoken("s2", "Команда стоп останавливает всё."),)
        assert ew.echo_before_wake(heard, said, WAKE) == ew.WakeCut(heard), heard


def test_disputed_stop_from_echo_is_left_to_the_dialog():
    """n811 27.10: «четыре недели робот хватит читать а музыку оставь» под рэп — спорный стоп целой фразы и ясный после
    вейка. Это разбор Tier-1 диалога, срез его не подменяет."""
    rap = (ew.Spoken("rap", "Четыре недели я писал этот бит."),)
    heard = "четыре недели робот хватит читать а музыку оставь"
    assert ew.echo_before_wake(heard, rap, WAKE) == ew.WakeCut(heard)


def test_command_check_is_asked_about_the_words_before_the_wake_and_the_whole_phrase():
    asked = []

    def is_command(part: str) -> bool:
        asked.append(part)
        return False

    heard = "восемь девять робот и после каждого числа добавляй слово шаг"
    assert ew.echo_before_wake(heard, COUNTING, WAKE, is_command).cut == "восемь девять"
    assert asked == ["восемь девять", heard]
    assert ew.echo_before_wake(heard, COUNTING, WAKE, lambda part: part == heard) == ew.WakeCut(heard)


def test_nothing_is_cut_without_robot_lines_or_wake_table():
    heard = "восемь девять робот и после каждого числа добавляй слово шаг"
    assert ew.echo_before_wake(heard, (), WAKE) == ew.WakeCut(heard)
    assert ew.echo_before_wake(heard, COUNTING, ()) == ew.WakeCut(heard)
    assert ew.echo_before_wake("", COUNTING, WAKE) == ew.WakeCut("")


def test_tier1_command_reads_the_dialog_grammar():
    assert ew.tier1_command("робот стоп", WAKE) and ew.tier1_command("тише", WAKE)
    assert not ew.tier1_command("восемь девять", WAKE)
    assert not ew.tier1_command("восемь девять робот и после каждого числа добавляй слово шаг", WAKE)


# --- проводка: какие реплики робота знает решение по фразе --------------------------------------------------------


class Clock:
    def __init__(self) -> None:
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t

    def at(self, offset: float) -> "Clock":
        self.t = 1000.0 + offset
        return self


def _say(window: ew.EchoWindow, clock: Clock, sid: str, text: str, start: float, end: float | None) -> None:
    """Реплика робота ``sid``: запрос речи, ``started`` на ``start`` и (если есть) ``finished`` на ``end``."""
    clock.at(start - 0.1)
    window.journal.on_request(
        M.SpeechRequest(speech_id=sid, text=text, commit=True, agent="personality", sink="speakers")
    )
    for at, kind in ((start, M.SpeechEvent.KIND_STARTED), (end, M.SpeechEvent.KIND_FINISHED)):
        if at is None:
            continue
        clock.at(at)
        speaking = window.journal.on_event(M.SpeechEvent(kind=kind, speech_id=sid, agent="personality"))
        if speaking is not None:
            window.on_speech(speaking)


def _voice(window: ew.EchoWindow, clock: Clock, start: float, end: float) -> None:
    clock.at(start)
    window.on_vad(True)
    clock.at(end)
    window.on_vad(False)


def test_voice_over_robot_speech_gets_its_lines_even_when_it_reaches_silence():
    """Человек начал поверх счёта и договорил в тишине: целиком эхом фраза не сверяется (``spoken`` пуст, ревью #4161),
    а слова перед вейком — сверяются (``over``)."""
    clock = Clock()
    window = ew.EchoWindow(GRACE_S, "hardware", clock=clock)
    _say(window, clock, "seg2", COUNT_2, start=0.0, end=None)
    clock.at(2.0)
    window.on_vad(True)  # человек начал поверх счёта
    clock.at(3.0)
    finished = M.SpeechEvent(kind=M.SpeechEvent.KIND_FINISHED, speech_id="seg2", agent="personality")
    window.on_speech(window.journal.on_event(finished))  # сегмент доиграл, человек ещё говорит
    clock.at(3.0 + GRACE_S + 1.0)
    window.on_vad(False)  # договорил в тишине после эхо-окна
    clock.at(9.5)
    admission = window.admit(duration_s=7.5)
    assert admission.verdict == ew.PASS and ew.FREE in admission.heard and ew.SPEECH in admission.heard
    assert admission.spoken == () and admission.over == (ew.Spoken("seg2", COUNT_2),)
    heard = "девять десять робот и после каждого числа добавляй слово шаг"
    assert admission.echo(heard, WAKE, 7.5) is None  # фраза человека, не эхо
    assert admission.for_dialog(heard, WAKE) == ew.WakeCut(EDIT, "девять десять", "seg2")


def test_voice_in_silence_is_never_cut():
    """Робот отговорил давно: те же слова в тишине — слова человека («восемь девять, робот, это сколько?»)."""
    clock = Clock()
    window = ew.EchoWindow(GRACE_S, "hardware", clock=clock)
    _say(window, clock, "seg2", COUNT_2, start=0.0, end=3.0)
    _voice(window, clock, start=20.0, end=23.0)
    clock.at(26.0)
    admission = window.admit(duration_s=6.0)
    assert admission.over == () and admission.heard == frozenset({ew.FREE})
    heard = "восемь девять робот это сколько"
    assert admission.for_dialog(heard, WAKE) == ew.WakeCut(heard)


def test_helmet_phrase_is_never_cut():
    heard = "восемь девять робот это сколько"
    assert ew.OPEN.for_dialog(heard, WAKE) == ew.WakeCut(heard)
    assert ew.OPEN.for_dialog(None, WAKE) == ew.WakeCut("")

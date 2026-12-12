"""#4342: счёт вслух идёт сегментами, и правка его формы ложится на план сегментов - речь не рвётся, числа не
повторяются.

Акт 8 марафона, n806 → n807: «посчитай вслух от одного до сорока», посреди счёта - «и после каждого числа добавляй
слово шаг». Модель отвечает на правку как придётся:

* речью «Один шаг, два шага, три шага, четыре шага, пять шагов.» (марафон 25.11) - правка звучала поверх счёта;
* выступлением с единицы до сорока по пять чисел (живой робот 11.12, 18:44Z) - на границе прозвучали обе версии;
* выступлением только до двадцати (живой робот 11.12, 20:20Z) - всё присланное уже звучало, правка отклонена, «шаг»
  не прозвучал;
* выступлением порядковыми «Первый шаг, второй шаг, … сороковой шаг» (живой робот 11.12, 22:13Z, ядро 0.7.43) - код
  не увидел в правке чисел, сегменты модели легли как есть, и счёт пошёл с начала;
* речью «Восемь, шаг. Девять, шаг.» (акт 8 на слух 12.12, запуск 48921012113, ядро 0.7.46) - слово после запятой код
  формой не счёл: робот досчитал до сорока голыми числами и сказал «шаг.» отдельной репликой в конце.

По ADR-0150 §5.6.4 (решение О7) речь во время речи правится на границе сегмента: звучащий дочитывается, не отданные
на звучание заменяются, рвёт речь только стоп-слово. Поэтому решает код (ADR-0148): счёт вслух он строит выступлением
по ``COUNT_PER_SEGMENT`` чисел в сегменте (``counting.staged``), а на любой из этих ответов сам строит сегменты идущего
счёта в форме правки (``counting.reformed``) и отдаёт их владельцу выступления правкой (``edit_pending``); сказанное
снимает владелец. Числа - идущего ряда, от модели - только форма.

Здесь - чистые функции, ход целиком на двойнике портов и тот же ход с настоящим автоматом выступления
(``PerformBlock``) и фейковым владельцем речи (``perform_sim``); правку автомату отдаёт двойник хоста, как
``rob_box_voice.core.perform_host.PerformHost.edit``.
"""

import asyncio
from dataclasses import dataclass, replace
from typing import Any

from perform_sim import Sim

from rob_box_dialog import counting, phrases
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Performance
from rob_box_dialog.plan.perform import Say, repeats_said
from rob_box_dialog.plan.plan_events import PlanEvent
from rob_box_dialog.plan.repeats import cardinal, drop_said
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine

N806 = "посчитай вслух от одного до сорока спокойно"
N807 = "и после каждого числа добавляй слово шаг"
PER = kn.COUNT_PER_SEGMENT
FIRSTS = tuple(range(1, 41, PER))
#: Счёт до сорока, как его строит код: сегменты по ``COUNT_PER_SEGMENT`` чисел, предложение на число.
SEGMENTS = tuple(counting.count_text(range(first, first + PER)) for first in FIRSTS)
#: Ответ модели на просьбу о счёте (живой робот 11.12, 20:20Z): выступление по десять чисел через запятую.
COUNT = Command(perform=Performance("poem", tuple(
    ", ".join(counting.say(n) for n in range(first, first + 10)).capitalize() + "." for first in (1, 11, 21, 31)),
    backing="none"))


def _form(number):
    if 11 <= number % 100 <= 14:
        return "шагов"
    return {1: "шаг", 2: "шага", 3: "шага", 4: "шага"}.get(number % 10, "шагов")


def _steps(numbers, sep=". "):
    """Числа со словом «шаг» в нужной форме: предложение на число (как пишет код) или через запятую (как модель)."""
    if sep == ". ":
        return " ".join(f"{counting.say(n).capitalize()} {_form(n)}." for n in numbers)
    return ", ".join(f"{counting.say(n)} {_form(n)}" for n in numbers).capitalize() + "."


#: Сегменты того же счёта в форме правки - то, что код отдаёт владельцу выступления.
STEPS = tuple(_steps(range(first, first + PER)) for first in FIRSTS)
#: Ответ модели речью (марафон 25.11): счёт с единицы до пяти.
EDIT_SPEECH = Command(speech="Один шаг, два шага, три шага, четыре шага, пять шагов.")
#: Ответ модели выступлением целиком (живой робот 11.12, 18:44Z): до сорока, по пять чисел, свой флаг правки.
EDIT_WHOLE = Command(edit_pending=True, perform=Performance(
    "poem", tuple(_steps(range(first, first + 5), ", ") for first in range(1, 41, 5)), backing="none"))
#: Ответ модели выступлением до двадцати (живой робот 11.12, 20:20Z): правка урезана, флага правки нет.
EDIT_SHORT = Command(perform=Performance(
    "poem", (_steps(range(1, 11), ", "), _steps(range(11, 21), ", ")), backing="none"))
#: Ответ модели порядковыми, дословно из лога (живой робот 11.12, 22:13Z): выступление без флага правки.
EDIT_ORDINAL = Command(perform=Performance("poem", (
    "Первый шаг, второй шаг, третий шаг, четвёртый шаг, пятый шаг, шестой шаг, седьмой шаг, восьмой шаг, девятый шаг, "
    "десятый шаг.",
    "Одиннадцатый шаг, двенадцатый шаг, тринадцатый шаг, четырнадцатый шаг, пятнадцатый шаг, шестнадцатый шаг, "
    "семнадцатый шаг, восемнадцатый шаг, девятнадцатый шаг, двадцатый шаг.",
    "Двадцать первый шаг, двадцать второй шаг, двадцать третий шаг, двадцать четвёртый шаг, двадцать пятый шаг, "
    "двадцать шестой шаг, двадцать седьмой шаг, двадцать восьмой шаг, двадцать девятый шаг, тридцатый шаг.",
    "Тридцать первый шаг, тридцать второй шаг, тридцать третий шаг, тридцать четвёртый шаг, тридцать пятый шаг, "
    "тридцать шестой шаг, тридцать седьмой шаг, тридцать восьмой шаг, тридцать девятый шаг, сороковой шаг.",
), backing="none"))
#: Тот же счёт, как его строит код по порядковой правке: число и слово «шаг», как сказала модель.
PLAIN_STEPS = tuple(" ".join(f"{counting.say(n).capitalize()} шаг." for n in range(first, first + PER))
                    for first in FIRSTS)
#: Ответ модели речью, дословно из лога (акт 8 на слух 12.12, запуск 48921012113): слово формы после запятой.
EDIT_COMMA = Command(speech="Восемь, шаг. Девять, шаг.")


class Ports:
    """Двойник транспорта с владельцем выступлений: выступления и правки записываются, событий сегментов нет."""

    def __init__(self, answers):
        self.answers, self.said, self.cancels, self.stops, self.performs = list(answers), [], [], [], []

    async def ask(self, messages, tools, timeout_s):
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        return [ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, a.tool, kn.TOOL_CLASSES[a.tool],
                             "done", None, dict(a.args)) for n, a in enumerate(actions)]

    def say(self, turn_id, epoch, text, voice=None, emotion=None, boundary="none"):
        self.said.append((text, boundary))
        return f"sp{len(self.said)}"

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested", speech_id=""):
        self.cancels.append((speech_id, boundary))

    def stop_perform(self, how, keep_backing=False):
        self.stops.append(how)
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        self.performs.append((turn_id, perf, edit))
        return {"status": "done"} if edit else {"status": "pending", "block_id": f"perform-{turn_id}"}


class NoOwnerPorts(Ports):
    """Агент без владельца выступлений (оператор): сегменты звучат репликами хода."""

    def perform(self, turn_id, epoch, perf, edit):
        return None


def _engine(*answers, ports=Ports):
    made = ports([Answer(cmd, "deepseek") for cmd in answers])
    ids = iter(f"t{n}" for n in range(1, 100))
    return TurnEngine(Session("personality"), made, system_prompt="Ты робот.", new_id=lambda: next(ids)), made


def _edits(ports):
    """Правки, что ушли владельцу выступления: ``(сегменты, подложка)``."""
    return [(perf.segments, perf.backing) for _, perf, edit in ports.performs if edit]


def _starts(ports):
    """Выступления, что ушли владельцу стартом: ``(ход, сегменты)``."""
    return [(turn, perf.segments) for turn, perf, edit in ports.performs if not edit]


# -- чистые функции ----------------------------------------------------------------------------------------------------


def test_count_performance_is_recognised_with_a_single_number_or_a_closing_segment():
    assert counting.counts_aloud(SEGMENTS) == " ".join(SEGMENTS)
    assert counting.counts_aloud(("Один, два, три.", "Четыре.")) == "Один, два, три. Четыре."
    closing = ("Один, два, три, четыре, пять, шесть, семь, восемь, девять.", "И десять. Вот и всё, Саша.")
    assert counting.counts_aloud(closing) == " ".join(closing)  # концовка модели (марафон-4, 28.10) счёт не отменяет
    assert counting.counts_aloud(("Жил-был ёж.", "Он считал звёзды: одну, две, три.")) == ""
    assert counting.counts_aloud(("Сорок.",)) == ""  # одно число - не ряд


def test_told_count_reads_the_count_from_speech_or_from_a_performance():
    assert counting.told_count(EDIT_SPEECH) == EDIT_SPEECH.speech
    assert counting.told_count(EDIT_SHORT) == " ".join(EDIT_SHORT.perform.segments)
    assert counting.told_count(Command(speech="Готово.")) == ""
    assert counting.told_count(Command(perform=Performance("tale", ("Жил-был ёж.", "И всё."), backing="none"))) == ""


def test_reformed_keeps_the_numbers_and_the_segments_and_takes_only_the_form():
    """Правка до пяти, счёт до сорока: «пятнадцать» берёт форму от «пять», «двадцать один» - от «один»."""
    assert counting.reformed(SEGMENTS, EDIT_SPEECH.speech) == STEPS
    assert counting.reformed(SEGMENTS, " ".join(EDIT_SHORT.perform.segments)) == STEPS
    assert counting.reformed(SEGMENTS, " ".join(EDIT_WHOLE.perform.segments)) == STEPS


def test_reformed_mirrors_the_segments_of_a_count_the_model_cut_itself():
    """Счёт без границы в просьбе («считай вслух») идёт сегментами модели - правка режется так же."""
    own = (", ".join(counting.say(n) for n in range(1, 21)).capitalize() + ".",
           ", ".join(counting.say(n) for n in range(21, 31)).capitalize() + ".",
           "Тридцать один, тридцать два, тридцать три, тридцать четыре, тридцать пять, тридцать шесть, тридцать семь, "
           "тридцать восемь, тридцать девять.", "И сорок. Вот и всё, Саша.")
    assert counting.reformed(own, EDIT_SPEECH.speech) == (
        _steps(range(1, 21)), _steps(range(21, 31)), _steps(range(31, 40)), "Сорок шагов.")


def test_reformed_puts_the_closing_words_of_the_edit_last_and_skips_old_closing_segments():
    assert counting.reformed(("Один. Два.", "Три. Четыре.", "Вот и всё."), "Один шаг, два шага. Пришли!") == (
        "Один шаг. Два шага.", "Три шага. Четыре шага.", "Пришли!")


def test_edit_in_the_form_that_already_sounds_changes_nothing():
    assert counting.reformed(SEGMENTS, "Шесть, семь, восемь.") == ()
    assert counting.reformed(STEPS, EDIT_SPEECH.speech) == ()
    assert counting.reformed(STEPS, "Один, два, три.") == SEGMENTS  # «убери слово шаг» - форма другая


def test_tail_of_the_model_phrase_is_not_a_form():
    """Модель оборвала счёт словами: у формы в одно слово хвост «и так далее» отрезается."""
    edit = "Один шаг, два шага, три шага, четыре шага, пять шагов и так далее."
    assert counting.reformed(SEGMENTS, edit) == STEPS
    assert counting.formed(edit) and counting.formed("Один шаг, два шага.")
    assert not counting.formed("Шесть, семь, восемь лет.") and not counting.formed("Один, два, три.")


def test_form_after_a_comma_is_a_form_when_it_repeats():
    """«Восемь, шаг. Девять, шаг.»: слово после запятой - форма числа, а не концовка счёта."""
    told = counting.series(EDIT_COMMA.speech)
    assert [(item.number, item.form) for item in told.items] == [(8, ("шаг",)), (9, ("шаг",))]
    assert told.trailer == "" and counting.formed(EDIT_COMMA.speech)
    assert counting.told_count(EDIT_COMMA) == EDIT_COMMA.speech
    assert counting.reformed(SEGMENTS, EDIT_COMMA.speech) == PLAIN_STEPS
    assert counting.reformed(SEGMENTS, "Один, шаг, два, шаг, три, шаг.") == PLAIN_STEPS


def test_words_after_a_comma_said_once_stay_the_closing_words():
    """«Один, два, три, вот и всё.»: слова после запятой встретились один раз - это концовка, как раньше."""
    told = counting.series("Один, два, три, вот и всё.")
    assert [(item.number, item.form) for item in told.items] == [(1, ()), (2, ()), (3, ())]
    assert told.trailer == "вот и всё." and not counting.formed("Один, два, три, вот и всё.")
    assert counting.reformed(("Один шаг. Два шага.", "Три шага."), "Один, два, три, вот и всё.") == (
        "Один. Два.", "Три.", "вот и всё.")
    # слово после точки - не форма, сколько бы раз ни повторилось
    assert [item.form for item in counting.series("Один. Шаг. Два. Шаг.").items] == [(), ()]


def test_ordinals_are_read_as_the_same_numbers():
    """«Двадцать первый» - это двадцать один: порядковая правка - тот же счёт, числа ряда строит код."""
    assert cardinal("Двадцать первый шаг, тридцатый шаг, сороковой шаг.") == (
        "Двадцать один шаг, тридцать шаг, сорок шаг.")
    assert cardinal("Четвёртый шаг. Третья ступенька, второе окно.") == "Четыре шаг. Три ступенька, два окно."
    assert cardinal("Один шаг, два шага.") == "Один шаг, два шага."
    told = counting.told_count(EDIT_ORDINAL)
    assert list(counting.said_numbers(told)) == list(range(1, 41))
    assert counting.reformed(SEGMENTS, told) == PLAIN_STEPS
    assert counting.told_count(Command(speech="Первый шаг, второй шаг, третий шаг.")) == "Один шаг, два шаг, три шаг."


def test_count_written_one_number_per_sentence_drops_what_was_said_whatever_the_form_length():
    """Форма в два слова: чисел меньше половины слов, но это ряд счёта по числу в предложении - сказанное снимается."""
    edit = "Один большой шаг, два больших шага, три больших шага, четыре больших шага, пять больших шагов."
    rows = [(text, "", "") for text in counting.reformed(SEGMENTS, edit)]
    assert rows[0][0].startswith("Один большой шаг. Два больших шага. Три больших шага.")
    left = drop_said(rows, SEGMENTS[:2])
    assert [text for text, _, _ in left] == [text for text, _, _ in rows[2:]]
    assert drop_said(rows, [SEGMENTS[0], "Шесть. Семь."])[0][0].startswith("Восемь больших шагов.")
    story = [("Жили-были три медведя. Они пошли гулять.", "", "")]
    assert drop_said(story, ["Один. Два. Три."]) == story  # рассказ с числом - не счёт


# -- ход целиком: что уходит владельцу выступления ---------------------------------------------------------------------


def _counting(engine):
    asyncio.run(engine.run(Addressed(N806, VOICE)))


def test_count_aloud_goes_to_the_performance_owner_in_segments_of_the_code():
    """Модель отдала счёт по десять чисел через запятую - владельцу он уходит сегментами кода, предложение на число."""
    engine, ports = _engine(COUNT)
    _counting(engine)
    assert _starts(ports) == [("t1", SEGMENTS)] and len(SEGMENTS) == 40 // PER
    assert ports.said == [] and engine.log.performing()


def test_any_answer_of_the_model_becomes_one_edit_of_the_segments_in_the_new_form():
    """n806 → n807: речь до пяти, выступление целиком, выступление до двадцати - владельцу уходит одна и та же правка:
    весь ряд в форме правки, без подложки. Ничего не останавливается и не отменяется, слова модели не звучат."""
    for answer in (EDIT_SPEECH, EDIT_WHOLE, EDIT_SHORT):
        engine, ports = _engine(COUNT, answer)
        _counting(engine)
        asyncio.run(engine.run(Addressed(N807, VOICE)))
        assert _edits(ports) == [(STEPS, "none")], answer
        assert ports.said == [] and ports.stops == [] and ports.cancels == [], answer


def test_edit_in_ordinals_is_the_same_edit_of_the_segments():
    engine, ports = _engine(COUNT, EDIT_ORDINAL)
    _counting(engine)
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert _edits(ports) == [(PLAIN_STEPS, "none")] and ports.said == []


def test_edit_with_the_form_after_a_comma_is_the_same_edit_of_the_segments():
    """Акт 8 на слух 12.12: на «…добавляю слово шаг» модель ответила «Восемь, шаг. Девять, шаг.» - владельцу уходит
    весь ряд со словом при каждом числе, отдельного сегмента «шаг.» в правке нет."""
    engine, ports = _engine(COUNT, EDIT_COMMA)
    _counting(engine)
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert _edits(ports) == [(PLAIN_STEPS, "none")] and ports.said == []


def test_count_without_a_bound_keeps_the_segments_of_the_model_and_is_edited_too():
    """«Считай вслух» без «до N»: сколько чисел, решила модель - её сегменты остаются, правка режется по ним."""
    own = Command(perform=Performance("poem", ("Один, два, три, четыре, пять.", "Шесть, семь, восемь, девять.",
                                               "Десять."), backing="none"))
    engine, ports = _engine(own, EDIT_SPEECH)
    asyncio.run(engine.run(Addressed("считай вслух, сколько захочешь", VOICE)))
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert _starts(ports) == [("t1", own.perform.segments)]
    assert _edits(ports) == [((_steps(range(1, 6)), _steps(range(6, 10)), "Десять шагов."), "none")]


def test_second_edit_is_compared_with_the_form_the_count_has_now():
    """После «добавляй шаг» - «убери слово шаг»: модель шлёт голый счёт, и это снова правка формы."""
    engine, ports = _engine(COUNT, EDIT_SPEECH, Command(speech="Один, два, три, четыре, пять."))
    _counting(engine)
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    asyncio.run(engine.run(Addressed("и убери слово шаг", VOICE)))
    assert _edits(ports) == [(STEPS, "none"), (SEGMENTS, "none")] and ports.said == []


def test_same_edit_again_is_not_spoken_over_the_count():
    """Человек повторил просьбу, модель снова ответила речью «Один шаг…»: счёт уже такой, поверх него она не звучит."""
    engine, ports = _engine(COUNT, EDIT_SPEECH, EDIT_SPEECH)
    _counting(engine)
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert _edits(ports) == [(STEPS, "none")] and ports.said == []


def test_bare_numbers_in_an_answer_to_another_question_are_spoken_as_they_are():
    engine, ports = _engine(COUNT, Command(speech="Шесть, семь, восемь."))
    _counting(engine)
    asyncio.run(engine.run(Addressed("какие числа идут после пяти", VOICE)))
    assert _edits(ports) == [] and [text for text, _ in ports.said] == ["Шесть, семь, восемь."]


def test_story_performance_is_not_a_count_and_is_not_edited():
    story = Command(perform=Performance("tale", ("Жил-был ёж.", "Он считал звёзды: одну, две, три."), backing="none"))
    engine, ports = _engine(story, EDIT_SPEECH)
    asyncio.run(engine.run(Addressed("расскажи сказку про ежа", VOICE)))
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert _edits(ports) == [] and ports.said == [(EDIT_SPEECH.speech, "sentence")]


def test_new_count_request_over_a_count_performance_is_not_an_edit():
    """«Посчитай до трёх» посреди счёта - новая просьба: её счёт уходит владельцу новым выступлением, а что с идущим,
    решает он (ADR-0150 §5.6.2, ``perform × perform``)."""
    engine, ports = _engine(COUNT, Command(speech="Один. Два. Три."))
    _counting(engine)
    asyncio.run(engine.run(Addressed("посчитай до трёх", VOICE)))
    assert _edits(ports) == [] and ports.said == []
    assert _starts(ports) == [("t1", SEGMENTS), ("t2", ("Один. Два. Три.",))]


def test_new_performance_forgets_the_count_of_the_previous_one():
    """Счёт кончился, за ним сказка: правка счёта к сказке не относится."""
    story = Command(perform=Performance("tale", ("Жил-был ёж.", "И всё."), backing="none"))
    engine, ports = _engine(COUNT, story, EDIT_SPEECH)
    _counting(engine)
    engine.log.performance_ended("t1", "done", len(SEGMENTS))
    asyncio.run(engine.run(Addressed("расскажи сказку про ежа", VOICE)))
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert _edits(ports) == [] and ports.said == [(EDIT_SPEECH.speech, "sentence")]


def test_count_that_ended_is_not_edited_and_is_not_restarted_by_the_code():
    engine, ports = _engine(COUNT, EDIT_SPEECH)
    _counting(engine)
    engine.log.performance_ended("t1", "done", len(SEGMENTS))
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert _edits(ports) == [] and ports.said == [(EDIT_SPEECH.speech, "sentence")]


def test_count_of_an_agent_without_a_performance_owner_sounds_by_segments_and_is_never_cut():
    """У агента без владельца выступлений сегменты счёта звучат репликами. Править их на границе некому: ответ модели
    встаёт за ними в очередь владельца речи (ADR-0150 §5.6.2, ``speech × speech``), звучащую реплику никто не режет -
    правило «резать счёт на границе числа» (#4207, 04.11) снято решением Шифу 11.12."""
    engine, ports = _engine(COUNT, EDIT_SPEECH, ports=NoOwnerPorts)
    _counting(engine)
    assert ports.said == [(segment, "sentence") for segment in SEGMENTS]
    engine.speech_started("sp1")
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert ports.cancels == [] and ports.stops == []
    assert ports.said[len(SEGMENTS):] == [(EDIT_SPEECH.speech, "sentence")]


# -- настоящий автомат выступления: правка на границе сегмента, речь не рвётся ----------------------------------------


@dataclass
class HostSim(Sim):
    """``Sim`` и то, что делает хост ноды с концом блока: ``block_end`` - журналу хода
    (``plan_host.note_perform_end``)."""

    engine: Any = None
    turn_id: str = ""

    def apply(self, effects) -> None:
        effects = list(effects)
        super().apply(effects)
        for effect in effects:
            if isinstance(effect, PlanEvent) and effect.kind == "block_end":
                self.engine.log.performance_ended(self.turn_id, effect.reason, effect.segment_no)


class BlockPorts(Ports):
    """Порты с настоящим ``PerformBlock``: старт поднимает автомат, правка идёт в него, как у хоста выступления
    (``PerformHost.edit`` → ``_edit_locked``): с первого не отданного на звучание сегмента; отказ с фразой - одна
    фраза."""

    engine: Any = None
    sim: Any = None
    synth_s: Any = staticmethod(lambda text: 0.1)

    def perform(self, turn_id, epoch, perf, edit):
        self.performs.append((turn_id, perf, edit))
        if not edit:
            self.sim = HostSim(perf, synth_s=self.synth_s, engine=self.engine, turn_id=turn_id)
            self.sim.start()
            return {"status": "pending", "block_id": self.sim.block.block_id}
        block = self.sim.block
        assert not (not block.unsaid and repeats_said(block, perf)), "опоздавшая правка формы - не новый счёт с единицы"
        effects = block.edit(replace(perf, from_segment=(block.active_segment or 0) + 1), self.sim.t)
        self.sim.apply(effects)
        rejected = [e for e in effects if isinstance(e, PlanEvent) and e.kind == "rejected"]
        if not rejected:
            return {"status": "done"}
        phrased = any(isinstance(e, Say) and e.key == "perform.edit_rejected" for e in effects)
        return {"status": "rejected", "reason": rejected[0].reason, "phrased": phrased}


def _block_engine(*answers, synth_s=None):
    engine, ports = _engine(*answers, ports=BlockPorts)
    ports.engine = engine
    if synth_s is not None:
        ports.synth_s = synth_s
    return engine, ports


def _numbers_heard(sim):
    return [n for heard in sim.segments_heard() for n in counting.said_numbers(heard.text[:heard.spoken_chars])]


def _heard_whole(sim):
    """Ни одна звучавшая реплика не оборвана: приёмка n807 запрещает ``SpeechEvent cancelled`` звучащей речи."""
    return all(heard.outcome == "finished" and heard.spoken_chars == len(heard.text) for heard in sim.heard)


def _edit_while_segment_sounds(answer, number, into_s, synth_s=None):
    """Счёт до сорока, правка ``answer`` через ``into_s`` секунд после начала сегмента ``number``; дальше - до конца."""
    engine, ports = _block_engine(COUNT, answer, synth_s=synth_s)
    _counting(engine)
    sim = ports.sim
    sim.run(300, stop=lambda: sim.active_no() == number)
    sim.run(into_s)
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    sim.run(300)
    return engine, ports, sim


def test_real_block_reads_the_sounding_segment_to_the_end_and_goes_on_in_the_new_form():
    """Три ответа модели, правка под конец третьего сегмента (четвёртый уже отдан на звучание): оба дочитаны целиком,
    с пятого счёт идёт в новой форме. Каждое число от одного до сорока - один раз, подряд; ни одна звучавшая реплика
    не оборвана."""
    for answer in (EDIT_SPEECH, EDIT_WHOLE, EDIT_SHORT):
        _, ports, sim = _edit_while_segment_sounds(answer, 3, 4.0)
        assert [heard.text for heard in sim.segments_heard()] == [*SEGMENTS[:4], *STEPS[4:]], answer
        assert _numbers_heard(sim) == list(range(1, 41)) and _heard_whole(sim), answer
        assert ports.stops == [] and ports.cancels == [] and ports.said == [], answer
        assert sim.block.ended and sim.block.end_reason == "done", answer
        assert [event.segment_no for event in sim.events("segment_replaced")] == [5, 6, 7, 8], answer


def test_real_block_does_not_count_from_one_again_when_the_model_answers_in_ordinals():
    """Живой робот 11.12, 22:13Z: после «… двадцать» прозвучало «Первый шаг, … сороковой шаг» - счёт с начала."""
    _, ports, sim = _edit_while_segment_sounds(EDIT_ORDINAL, 3, 4.0)
    assert [heard.text for heard in sim.segments_heard()] == [*SEGMENTS[:4], *PLAIN_STEPS[4:]]
    assert _numbers_heard(sim) == list(range(1, 41)) and _heard_whole(sim)
    assert ports.stops == [] and ports.cancels == [] and ports.said == []


def test_real_block_says_the_word_with_every_number_when_the_model_puts_it_after_a_comma():
    """Акт 8 на слух 12.12 (запуск 48921012113): после правки звучало «Двадцать шесть. … Сорок.» и в конце «шаг.»."""
    _, ports, sim = _edit_while_segment_sounds(EDIT_COMMA, 3, 4.0)
    heard = [segment.text for segment in sim.segments_heard()]
    assert heard == [*SEGMENTS[:4], *PLAIN_STEPS[4:]] and "шаг." not in heard
    assert _numbers_heard(sim) == list(range(1, 41)) and _heard_whole(sim)
    assert ports.stops == [] and ports.cancels == [] and ports.said == []


def test_real_block_takes_the_edit_from_the_next_segment_when_it_is_not_yet_given_to_the_voice():
    """Правка в начале третьего сегмента: четвёртый ещё не отдан на звучание - «шаг» идёт уже с шестнадцати."""
    _, _, sim = _edit_while_segment_sounds(EDIT_SPEECH, 3, 1.0)
    assert [heard.text for heard in sim.segments_heard()] == [*SEGMENTS[:3], *STEPS[3:]]
    assert _numbers_heard(sim) == list(range(1, 41)) and _heard_whole(sim)


def test_real_block_plays_the_old_version_when_the_edit_is_not_synthesised_by_the_boundary():
    """О7: правка пятого сегмента не успела к границе - звучит прежняя версия, шестой - уже в новой форме. Числа те же
    в тех же сегментах, поэтому счёт идёт подряд, какая бы версия ни прозвучала."""
    slow_fifth = lambda text: 60.0 if text == STEPS[4] else 0.1  # noqa: E731
    _, _, sim = _edit_while_segment_sounds(EDIT_SHORT, 3, 4.0, synth_s=slow_fifth)
    assert [heard.text for heard in sim.segments_heard()] == [*SEGMENTS[:5], *STEPS[5:]]
    assert _numbers_heard(sim) == list(range(1, 41)) and _heard_whole(sim)


def test_real_block_refuses_an_edit_that_came_when_everything_is_given_to_the_voice():
    """Правка на последнем сегменте: править нечего. Выступление говорит об этом одну фразу и дочитывает; счёт с
    единицы в новой форме не начинается (решение Шифу 04.11: «с единицы заново не считаем»)."""
    _, ports, sim = _edit_while_segment_sounds(EDIT_SPEECH, len(SEGMENTS), 1.0)
    assert [heard.text for heard in sim.segments_heard()] == list(SEGMENTS)
    assert [heard.text for heard in sim.heard if heard.key] == [phrases.text("perform.edit_rejected")]
    assert _numbers_heard(sim) == list(range(1, 41)) and _heard_whole(sim)
    assert ports.said == [] and len(ports.performs) == 2  # своё «Не вышло.» ход не добавляет, нового счёта нет


def test_real_block_edits_a_count_with_a_form_of_two_words():
    answer = Command(speech="Один большой шаг, два больших шага, три больших шага, четыре больших шага, "
                            "пять больших шагов.")
    _, _, sim = _edit_while_segment_sounds(answer, 3, 4.0)
    heard = [heard.text for heard in sim.segments_heard()]
    assert heard[:4] == list(SEGMENTS[:4]) and heard[4].startswith("Двадцать один большой шаг. Двадцать два")
    assert _numbers_heard(sim) == list(range(1, 41)) and _heard_whole(sim)


def test_real_block_that_counted_to_the_end_leaves_nothing_to_edit():
    engine, ports = _block_engine(COUNT, Command(speech="Готово."))
    _counting(engine)
    ports.sim.run(300)
    assert _numbers_heard(ports.sim) == list(range(1, 41)) and not engine.log.performing()
    asyncio.run(engine.run(Addressed("ну как", VOICE)))
    assert [text for text, _ in ports.said] == ["Готово."] and len(ports.performs) == 1

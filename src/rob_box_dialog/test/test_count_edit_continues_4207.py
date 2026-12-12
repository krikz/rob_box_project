"""#4207: счёт вслух идёт выступлением по сегментам; правка его формы - дело планировщика (ADR-0150 §5.6.4).

История. Живой лог 04.11 04:07Z: «посчитай до двадцати» - модель ответила речью «Один, два, … двадцать» (192 знака).
Через ~15 с «и после каждого числа добавляй слово шаг» - модель прислала «Один шаг, два шага, …» с единицы, и он
прозвучал после старого. Решение Шифу 04.11: «1, 2, 3» → правка → «4 шаг, 5 шаг, …», текущее число договаривается,
с единицы заново не считаем. Тогда счёт остался репликой, а код резал её на границе числа и продолжал новой.

Решение Шифу 11.12 (сверка с ADR-0150 §5.6, #4342): счёт ведёт планировщик. У реплики сегментов нет, править её на
границе нечем, а резать звучащую без стоп-слова ADR запрещает. Поэтому счёт вслух по просьбе человека - всегда
выступление по ``COUNT_PER_SEGMENT`` чисел (``counting.staged``), короткий тоже; правку формы планировщик кладёт на
не отданные на звучание сегменты (тесты - ``test_count_edit_over_performance_4342.py``). Правило «резать реплику на
границе числа» снято: ``counting.continued``, ``counting.sentenced``, ``turn.continue_count`` удалены.

Здесь - разбор счёта (``counting.series``) и то, как счёт уходит владельцу речи: сегментами, с чьими словами и у кого.
"""

import asyncio
from types import SimpleNamespace

from rob_box_dialog import counting
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Performance, ToolCall
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, counted_in_full

N806 = "посчитай вслух от одного до двадцати спокойно"
N807 = "и после каждого числа добавляй слово шаг"
_FORMS = {1: "шаг", 2: "шага", 3: "шага", 4: "шага"}
#: Ответы модели из живого лога 04.11: счёт через запятую и правка с единицы.
COUNT = ", ".join(counting.say(n) for n in range(1, 21)).capitalize() + "."
EDIT = ", ".join(f"{counting.say(n)} {_FORMS.get(n, 'шагов')}" for n in range(1, 21)).capitalize() + "."
PER = kn.COUNT_PER_SEGMENT
#: Тот же счёт сегментами кода: предложение на число.
SEGMENTS = tuple(counting.count_text(range(first, first + PER)) for first in range(1, 21, PER))


# -- counting: ряд и его форма ----------------------------------------------------------------------------------------


def test_series_splits_a_count_into_numbers_and_their_form():
    lead, items, trailer = counting.series("Считаю, Саша: один шаг, два шага. Все дошли.")
    assert lead == "Считаю, Саша:" and trailer == "Все дошли."
    assert [(i.number, i.form) for i in items] == [(1, ("шаг",)), (2, ("шага",))]
    assert counting.is_count(COUNT) and counting.is_count(EDIT) and counting.is_count(" ".join(SEGMENTS))
    assert not counting.is_count("Считаю до двадцати.") and not counting.is_count("Мне пять лет, брату семь.")


def test_count_aloud_is_staged_by_segments_one_sentence_per_number():
    staged = counting.staged(Command(speech=COUNT), N806)
    assert staged.speech is None and staged.perform.kind == "poem" and staged.perform.backing == "none"
    assert staged.perform.segments == SEGMENTS and len(SEGMENTS) == 20 // PER


def test_short_count_is_staged_too():
    """Счёт до трёх - тоже выступление, из одного сегмента: путь у счёта один."""
    staged = counting.staged(Command(speech="Один, два, три."), "посчитай до трёх")
    assert staged.perform.segments == ("Один. Два. Три.",)


def test_words_of_the_model_before_and_after_its_count_are_kept():
    staged = counting.staged(Command(speech="Хорошо, Саша. Один, два, три. Вот и всё."), "посчитай до трёх")
    assert staged.perform.segments == ("Хорошо, Саша. Один. Два. Три.", "Вот и всё.")


def test_form_of_the_model_count_is_kept():
    staged = counting.staged(Command(speech="Один шаг, два шага, три шага."), "посчитай шаги до трёх")
    assert staged.perform.segments == ("Один шаг. Два шага. Три шага.",)


def test_count_the_model_gave_as_a_performance_is_cut_by_the_code():
    own = Command(perform=Performance("poem", (COUNT,), backing="none"))
    assert counting.staged(own, N806).perform.segments == SEGMENTS


def test_not_a_count_from_the_start_of_the_request_is_left_to_the_model():
    assert counting.staged(Command(speech="Раз, два, три!"), "посчитай до трёх") is None  # «раз» не число таблиц
    assert counting.staged(Command(speech=COUNT), "как дела") is None  # счёт не просили
    assert counting.staged(Command(speech="До двадцати? Точно считать?"), N806) is None  # переспрос
    edit = Command(edit_pending=True, perform=Performance("poem", ("Один, два.",), backing="none"))
    assert counting.staged(edit, N806) is None  # правка идущего - не новый счёт


def test_text_channel_keeps_the_count_as_text():
    """У чата счёт - текст в чат, а не выступление робота: путь прежний (``counting.full_count``)."""
    turn = SimpleNamespace(text=N806, turn_id="t1")
    log = SimpleNamespace(warning=lambda text: None)
    cmd = Command(speech=COUNT)
    assert counted_in_full(log, turn, cmd, kn.TEXT_CHANNEL_AGENT) is cmd
    assert counted_in_full(log, turn, cmd, kn.AGENTS[0]).perform.segments == SEGMENTS
    short = counted_in_full(log, turn, Command(speech="Один, два, три."), kn.TEXT_CHANNEL_AGENT)
    assert short.perform is None and counting.said_numbers(short.speech) == tuple(range(1, 21))


# -- ход целиком: что уходит владельцам --------------------------------------------------------------------------------


class Ports:
    """Двойник транспорта: реплики, отмены и выступления записываются."""

    def __init__(self, answers):
        self.answers, self.said, self.cancels, self.performs = list(answers), [], [], []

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

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        self.performs.append((perf.segments, edit))
        return {"status": "done"} if edit else {"status": "pending", "block_id": f"perform-{turn_id}"}


def _engine(*answers):
    ports = Ports([Answer(cmd, "deepseek") for cmd in answers])
    ids = iter(f"t{n}" for n in range(1, 100))
    return TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids)), ports


def test_count_goes_to_the_performance_owner_and_is_not_spoken_as_one_line():
    engine, ports = _engine(Command(speech=COUNT))
    asyncio.run(engine.run(Addressed(N806, VOICE)))
    assert ports.performs == [(SEGMENTS, False)] and ports.said == []


def test_edit_of_the_count_is_an_edit_of_its_segments_and_nothing_is_cut():
    """n806 → n807: правка формы - сегменты того же счёта в новой форме владельцу; реплик и отмен нет."""
    engine, ports = _engine(Command(speech=COUNT), Command(speech=EDIT))
    asyncio.run(engine.run(Addressed(N806, VOICE)))
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    steps = tuple(" ".join(f"{counting.say(n).capitalize()} {_FORMS.get(n, 'шагов')}."
                           for n in range(first, first + PER)) for first in range(1, 21, PER))
    assert ports.performs == [(SEGMENTS, False), (steps, True)]
    assert ports.said == [] and ports.cancels == []


def test_new_count_request_while_counting_is_not_an_edit():
    engine, ports = _engine(Command(speech=COUNT), Command(speech="Один. Два. Три."))
    asyncio.run(engine.run(Addressed(N806, VOICE)))
    asyncio.run(engine.run(Addressed("посчитай до трех", VOICE)))
    assert ports.cancels == [] and ports.performs == [(SEGMENTS, False), (("Один. Два. Три.",), False)]


def test_count_beside_loud_action_is_not_an_edit():
    """Речь рядом с громким действием не звучит (§4.1) - и идущий счёт не правит."""
    sing = ToolCall("stop_music", {})
    engine, ports = _engine(Command(speech=COUNT), Command(speech=EDIT, actions=(sing,)))
    asyncio.run(engine.run(Addressed(N806, VOICE)))
    asyncio.run(engine.run(Addressed(N807, VOICE)))
    assert ports.cancels == [] and ports.performs == [(SEGMENTS, False)]

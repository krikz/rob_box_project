"""#4342: правка счёта-выступления во время seg2 продолжает с первого непрозвучавшего числа.

Вторая половина - живой робот 11.12.2026, 18:44Z (ядро 0.7.40, акт 8: n806 → n807). Счёт до сорока модель отдала
выступлением по десять чисел, а на «и после каждого числа добавляй слово шаг» прислала правку по пять. Правка легла
на лету (``[perform] правка — сегменты [2, 3, 4, 5, 6, 7] заменены``), но новый второй сегмент не успел к границе:
``правка сегмента 2 не синтезирована к границе — звучит прежняя версия (О7)``. Прозвучало «Одиннадцать, … двадцать.»,
за ним новый третий сегмент «Шестнадцать шаг. … Двадцать шаг.» - числа 16–20 дважды. Правка счёта теперь режется по
числам заменяемых сегментов (``repeats.cut_like``): какая версия сегмента ни прозвучит на границе, счёт идёт подряд.
"""

import pytest
from perform_sim import Sim

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Performance
from rob_box_dialog.plan.perform import Cancel
from rob_box_dialog.plan.repeats import _unsaid_count_prefix, count_numbers, count_units, cut_like, drop_said, numerals

COUNT = (
    "Один, два, три, четыре, пять, шесть, семь, восемь, девять, десять.",
    "Одиннадцать, двенадцать, тринадцать, четырнадцать, пятнадцать.",
    "Шестнадцать, семнадцать, восемнадцать, девятнадцать, двадцать.",
)
WITH_STEPS = (
    "Один шаг, два шага.",
    "Три шага, четыре шага, пять шагов.",
    "Шесть шагов, семь шагов, восемь шагов, девять шагов, десять шагов, одиннадцать шагов, двенадцать шагов, "
    "тринадцать шагов, четырнадцать шагов, пятнадцать шагов, шестнадцать шагов, семнадцать шагов, "
    "восемнадцать шагов, девятнадцать шагов, двадцать шагов.",
    "Вот и всё.",
)


def test_count_edit_during_seg2_drops_numbers_not_segments_and_cancels_old_seg3():
    sim = Sim(Performance("poem", COUNT, backing="none"), synth_s=lambda text: 0.1)
    sim.start()
    sim.run(300, stop=lambda: sim.active_no() == 2)
    old_seg3 = sim.block.lines.segments()[2]

    sim.apply(sim.block.edit(Performance("poem", WITH_STEPS, backing="none", from_segment=3), sim.t))
    sim.run(300)

    heard = sim.segments_heard()
    numbers = [number for line in heard for number in numerals(line.text)]
    assert numbers == list(range(1, 21))
    assert any(isinstance(effect, Cancel) and effect.speech_id == old_seg3.speech_id for _, effect in sim.effects)
    assert old_seg3.speech_id not in {line.speech_id for line in heard}
    assert all("шаг" in line.text for line in heard[2:-1])
    assert heard[-1].text == WITH_STEPS[-1]


def test_unsaid_count_prefix_starts_at_first_new_number():
    assert _unsaid_count_prefix("Один шаг, два шага, три шага.", frozenset({1, 2})) == "три шага."
    assert _unsaid_count_prefix("Один шаг, два шага.", frozenset({1, 2})) == ""


# -- живой робот 11.12: правка по пять поверх счёта по десять --------------------------------------------------------

_ONES = ("", "один", "два", "три", "четыре", "пять", "шесть", "семь", "восемь", "девять")
_TEENS = ("десять", "одиннадцать", "двенадцать", "тринадцать", "четырнадцать", "пятнадцать", "шестнадцать",
          "семнадцать", "восемнадцать", "девятнадцать")
_TENS = {20: "двадцать", 30: "тридцать", 40: "сорок"}


def _say(number):
    if number < 20:
        return _ONES[number] if number < 10 else _TEENS[number - 10]
    return f"{_TENS[number // 10 * 10]} {_ONES[number % 10]}".strip()


def _commas(first, last):
    return (", ".join(_say(n) for n in range(first, last + 1)) + ".").capitalize()


def _steps(first, last):
    return " ".join(f"{_say(n).capitalize()} шаг." for n in range(first, last + 1))


#: Счёт n806 из лога (длины реплик ``text_len`` 66, 125, 149, 139 и 6 сходятся с этими текстами).
LIVE_COUNT = (_commas(1, 10), _commas(11, 20), _commas(21, 30), _commas(31, 39), "Сорок.")
#: Правка n807 из лога: восемь сегментов по пять чисел, «Один шаг. Два шаг. Три шаг. Четыре шаг. Пять шаг.» и дальше.
LIVE_EDIT = tuple(_steps(first, first + 4) for first in range(1, 41, 5))
#: Правка, как она ложится в автомат: сказанное (сегмент 1) снято, остальное - в нарезке модели.
LIVE_ROWS = [(text, "", "") for text in LIVE_EDIT[2:]]


def _live(edit_synth_s):
    """n806 → n807 на автомате: правка приходит на 3,4 секунде первого сегмента; её синтез длится ``edit_synth_s``."""
    sim = Sim(Performance("poem", LIVE_COUNT, backing="none"),
              synth_s=lambda text: edit_synth_s if "шаг" in text else 0.1)
    sim.start()
    sim.run(300, stop=lambda: sim.active_no() == 1)
    sim.run(3.4)
    sim.apply(sim.block.edit(Performance("poem", LIVE_EDIT, backing="none", from_segment=2), sim.t))
    sim.run(600)
    return sim, [line.text for line in sim.segments_heard()]


def test_the_edit_that_misses_the_boundary_leaves_the_old_segment_and_no_number_sounds_twice():
    """Синтез правки дольше, чем осталось до границы: второй сегмент звучит прежним (О7), как на роботе. Дальше -
    с двадцати одного в новой форме: каждое число от одного до сорока - один раз, подряд."""
    sim, heard = _live(edit_synth_s=4.0)
    assert heard[:2] == list(LIVE_COUNT[:2])  # прежний «одиннадцать … двадцать» прозвучал
    assert heard[2:] == [_steps(21, 30), _steps(31, 39), _steps(40, 40)]
    assert [n for text in heard for n in count_numbers(text)] == list(range(1, 41))
    assert any("нарезка по числам прежних сегментов" in line for line in sim.logs)
    assert not [h for h in sim.heard if h.outcome == "cancelled"]  # звучащая речь не рвалась (приёмка n807)


def test_the_edit_that_is_ready_by_the_boundary_sounds_from_the_second_segment():
    sim, heard = _live(edit_synth_s=0.1)
    assert heard == [LIVE_COUNT[0], _steps(11, 20), _steps(21, 30), _steps(31, 39), _steps(40, 40)]
    assert [n for text in heard for n in count_numbers(text)] == list(range(1, 41))


def test_without_the_cut_the_same_turn_repeats_sixteen_to_twenty(monkeypatch):
    """Откат правки: то же, что слышали на роботе 11.12, - числа 16–20 дважды."""
    from rob_box_dialog.plan import perform

    monkeypatch.setattr(perform, "cut_like", lambda rows, old, limit=0: list(rows))
    _, heard = _live(edit_synth_s=4.0)
    numbers = [n for text in heard for n in count_numbers(text)]
    assert sorted(n for n in set(numbers) if numbers.count(n) > 1) == [16, 17, 18, 19, 20]


def test_count_units_keep_each_number_with_its_form_and_marks():
    assert count_units("Шесть шагов, семь шагов.") == [(6, "Шесть шагов,"), (7, "семь шагов.")]
    assert count_units("Двадцать один шаг. Двадцать два шаг.") == [
        (21, "Двадцать один шаг."), (22, "Двадцать два шаг.")]
    assert count_units("И раз, и два!") == [(2, "И раз, и два!")]  # слова до первого числа - у первой единицы
    assert count_units("Вот и всё.") == []


def test_the_live_edit_is_cut_by_the_numbers_of_the_segments_it_replaces():
    assert drop_said([(text, "", "") for text in LIVE_EDIT], [LIVE_COUNT[0]]) == LIVE_ROWS
    cut = cut_like(LIVE_ROWS, LIVE_COUNT[1:], kn.SEGMENT_MAX_CHARS)
    assert [text for text, _, _ in cut] == [_steps(11, 20), _steps(21, 30), _steps(31, 39), _steps(40, 40)]
    assert [count_numbers(text) for text, _, _ in cut] == [count_numbers(text) for text in LIVE_COUNT[1:]]


@pytest.mark.parametrize("rows, old", [
    ([("Жил-был ёж.", "", ""), ("Он считал звёзды: одну, две, три.", "", "")], LIVE_COUNT[1:]),   # правка - не счёт
    (LIVE_ROWS, ("Жил-был ёж.", "И всё.")),                                                      # прежнее - не счёт
    ([(_steps(21, 25), "", ""), (_steps(31, 35), "", "")], LIVE_COUNT[1:]),  # чисел первого прежнего сегмента нет
    ([("Двадцать шаг. Девятнадцать шаг. Восемнадцать шаг.", "", "")], LIVE_COUNT[1:]),            # счёт вниз
])
def test_what_is_not_a_rising_count_over_a_rising_count_is_left_as_the_model_cut_it(rows, old):
    assert cut_like(rows, old, kn.SEGMENT_MAX_CHARS) == rows


def test_the_ending_without_numbers_and_the_numbers_beyond_the_old_count_stay_after_it():
    rows = [(_steps(11, 15), "v1", "happy"), (_steps(16, 20), "v2", ""),
            ("Двадцать один шаг. Двадцать два шаг.", "v3", ""), ("Вот и всё.", "v4", "")]
    assert cut_like(rows, (_commas(11, 20),), kn.SEGMENT_MAX_CHARS) == [
        (_steps(11, 20), "v1", "happy"), ("Двадцать один шаг. Двадцать два шаг.", "v3", ""), ("Вот и всё.", "v4", "")]


def test_a_shorter_edit_drops_the_tail_of_the_old_count_and_a_too_long_segment_is_not_glued():
    shorter = [(_steps(11, 15), "", ""), (_steps(16, 20), "", "")]
    assert cut_like(shorter, LIVE_COUNT[1:], kn.SEGMENT_MAX_CHARS) == [(_steps(11, 20), "", "")]
    assert cut_like(LIVE_ROWS, LIVE_COUNT[1:], limit=100) == LIVE_ROWS

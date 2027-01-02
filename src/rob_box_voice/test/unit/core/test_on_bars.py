"""A19: строки куплета MiniMax встают ровно на такты бита (``core/on_bars.py``)."""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_voice.core import on_bars as ob

RATE = 16000
BAR_S = 240.0 / 121


def _syllable(seconds: float, hiss: float = 0.0) -> np.ndarray:
    """Слог: ``hiss`` секунд шипящей согласной, затем гласная."""
    rng = np.random.default_rng(7)
    noise = np.diff(rng.normal(0.0, 0.006, int(hiss * RATE) + 1))  # шорох: вверху спектра, тише гласной
    at = np.arange(int(seconds * RATE)) / RATE
    vowel = sum(np.sin(2 * np.pi * 150 * k * at) / k for k in (2, 3, 4)) * 0.2 * np.minimum(1.0, (seconds - at) / 0.03)
    return np.concatenate([noise, vowel]).astype(np.float32)


def _spoken(count: int, hiss: float = 0.0) -> np.ndarray:
    """``count`` слогов подряд, без пауз."""
    return np.concatenate([_syllable(0.2, hiss if not number else 0.02) for number in range(count)])


def _silence(seconds: float) -> np.ndarray:
    return np.zeros(int(seconds * RATE), dtype=np.float32)


def _verse(gaps, hisses=(0.12, 0.0, 0.05, 0.09)) -> np.ndarray:
    """Куплет из четырёх строк по десять слогов; ``gaps`` — тишина между ними, впереди — тишина MiniMax."""
    parts = [_silence(0.38), _spoken(10, hisses[0])]
    for gap, hiss in zip(gaps, hisses[1:]):
        parts += [_silence(gap), _spoken(10, hiss)]
    return np.concatenate([*parts, _silence(1.5)])


def _vowel_begins(sound: np.ndarray, apart: float = 0.3):
    """Где в записи после тишины длиннее ``apart`` начинаются гласные — судья не из проверяемого кода: порог по сырой
    громкости."""
    loud = np.flatnonzero(np.abs(sound) > 0.06) / RATE
    return [float(piece[0]) for piece in np.split(loud, np.flatnonzero(np.diff(loud) > apart) + 1)]


@pytest.mark.parametrize("gaps", [(1.9, 2.3, 2.9), (1.2, 1.2, 1.2), (0.45, 1.0, 2.2)])
def test_every_line_strikes_on_a_bar_whatever_the_pauses_were(gaps):
    sound = _verse(gaps)
    before = _vowel_begins(sound)
    laid = ob.on_bars(sound, RATE, [10, 10, 10, 10], BAR_S)
    after = _vowel_begins(laid.sound)
    assert len(before) == len(after) == 4 and laid.bars == (2.0, 2.0, 2.0, 2.0)
    assert [begin - after[0] for begin in after] == pytest.approx([0.0, 2 * BAR_S, 4 * BAR_S, 6 * BAR_S], abs=0.02)
    assert after[0] == pytest.approx(laid.downbeat_s - ob.P_CENTER_S, abs=0.02)


def test_the_record_begins_with_the_consonants_and_ends_after_the_last_word():
    """Тишина MiniMax впереди и пауза после последней строки не нужны: следующий куплет встаёт на ближайший такт."""
    laid = ob.on_bars(_verse((1.9, 2.3, 2.9)), RATE, [10] * 4, BAR_S)
    assert laid.downbeat_s == pytest.approx(ob.BEFORE_S + 0.12 + ob.P_CENTER_S, abs=0.02)
    last = _vowel_begins(laid.sound)[-1]
    spoken = len(_spoken(10, 0.0)) / RATE
    assert len(laid.sound) / RATE == pytest.approx(last + spoken + ob.TAIL_S, abs=0.05)


def test_the_voice_itself_is_not_touched():
    """О11: паузы, а не растяжение речи — отсчёты каждой строки те же, что у сервиса."""
    sound = _verse((1.9, 2.3, 2.9))
    laid = ob.on_bars(sound, RATE, [10] * 4, BAR_S).sound
    size = int(1.5 * RATE)
    for old, new in zip(_vowel_begins(sound), _vowel_begins(laid)):
        a, b = round(old * RATE), round(new * RATE)
        assert np.array_equal(sound[a: a + size], laid[b: b + size])


def test_a_pause_inside_a_line_is_not_a_new_line_and_its_phrase_goes_to_an_eighth():
    """«Ладошкой хлоп, | а он уже за ухом»: пауза 0,7 с внутри строки, вторая половина — на восьмой доле."""
    line = np.concatenate([_spoken(5), _silence(0.7), _spoken(5)])
    sound = np.concatenate([_silence(0.4), _spoken(10), _silence(1.4), line, _silence(1.5), _spoken(10), _silence(1.0)])
    laid = ob.on_bars(sound, RATE, [10, 10, 10], BAR_S)
    begins = [begin - laid.downbeat_s + ob.P_CENTER_S for begin in _vowel_begins(laid.sound)]
    assert laid.bars[:2] == (2.0, 2.0) and len(begins) == 4
    assert [begins[1], begins[3]] == pytest.approx([2 * BAR_S, 4 * BAR_S], abs=0.02)
    eighths = (begins[2] - begins[1]) / (BAR_S / 8)
    assert eighths == pytest.approx(round(eighths), abs=0.1)


#: Фразы настоящих куплетов ``speech-2.8-hd`` (29.12.2026) и слоги их строк: какая фраза начинает строку.
HEARD = [
    ([13, 12, 11, 12],
     [(0.38, 0.39, 2.84), (4.22, 4.36, 5.37), (5.53, 5.55, 6.72), (8.13, 8.15, 9.17), (9.86, 9.88, 10.98),
      (12.68, 12.73, 13.13), (13.35, 13.46, 14.03), (14.29, 14.32, 15.71)], [0, 1, 3, 5]),
    ([11, 10, 10, 11],
     [(0.35, 0.36, 2.28), (4.32, 4.51, 6.75), (8.98, 9.07, 9.52), (9.79, 9.89, 11.35), (13.57, 13.69, 14.06),
      (14.39, 14.39, 15.06), (15.49, 15.53, 16.52), (16.71, 16.71, 17.02)], [0, 1, 2, 4]),
    ([10, 11, 11, 10],
     [(0.36, 0.43, 1.2), (1.53, 1.58, 2.7), (3.49, 3.56, 5.62), (6.45, 6.52, 7.42), (7.78, 7.81, 8.79),
      (9.52, 9.6, 11.04), (11.22, 11.29, 11.75)], [0, 2, 3, 5]),
    ([10, 11, 10, 11],
     [(0.39, 0.48, 0.81), (0.95, 0.97, 2.49), (4.87, 4.88, 6.93), (9.13, 9.14, 10.36), (10.51, 10.56, 11.44),
      (13.77, 13.9, 15.64)], [0, 2, 3, 5]),
]


@pytest.mark.parametrize("syllables, heard, begins", HEARD)
def test_lines_of_real_verses_are_told_from_the_pauses_inside_them(syllables, heard, begins):
    found = [ob.Phrase(*row) for row in heard]
    lines = ob.split(found, syllables)
    assert [found.index(line[0]) for line in lines] == begins


def test_lines_read_without_a_pause_are_left_as_they_are():
    sound = np.concatenate([_silence(0.4), _spoken(20), _silence(1.0)])
    assert ob.on_bars(sound, RATE, [10, 10], BAR_S) is None
    assert ob.on_bars(_silence(2.0), RATE, [10], BAR_S) is None
    assert ob.on_bars(sound, RATE, [20], 0.0) is None


def test_a_long_rest_is_cut_by_half_a_bar():
    """Медленный бит: строка чуть длиннее такта. Ждать следующего такта — две с лишним секунды пустоты."""
    bar_s = 240.0 / 96
    sound = np.concatenate([_silence(0.4), _spoken(13), _silence(0.6), _spoken(10), _silence(1.0)])
    assert ob.on_bars(sound, RATE, [13, 10], bar_s).bars[0] == 1.5


def test_a_tight_line_gives_up_its_inner_pause_to_stay_in_the_bar():
    bar_s = 2.5
    line = np.concatenate([_spoken(4), _silence(0.6), _spoken(5)])  # 2,6 с: в такт — только с короткой паузой
    sound = np.concatenate([_silence(0.4), line, _silence(0.6), _spoken(10), _silence(1.0)])
    laid = ob.on_bars(sound, RATE, [9, 10], bar_s)
    begins = _vowel_begins(laid.sound, apart=0.1)
    assert laid.bars[0] == 1.0 and begins[2] - begins[0] == pytest.approx(bar_s, abs=0.02)


def test_downbeat_is_the_first_vowel_not_the_silence_and_not_the_hiss():
    sound = np.concatenate([_silence(0.38), _spoken(3, hiss=0.15)])
    assert ob.downbeat_s(sound, RATE) == pytest.approx(0.53 + ob.P_CENTER_S, abs=0.02)
    assert ob.downbeat_s(np.column_stack([sound, sound]), RATE) == pytest.approx(ob.downbeat_s(sound, RATE))
    assert ob.downbeat_s(np.zeros((160, 2)), RATE) == 0.0

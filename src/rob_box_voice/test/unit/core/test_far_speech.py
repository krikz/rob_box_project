"""Фразы в очищенном звуке: где началась, где кончилась и чья она - что заметила плата, отдаст плата."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_voice.core.far_speech import NEAR_S, PAUSE_S, RATE, SILENT_S, WINDOW, Speeches, SpeechWatch

START = 1000.0


class Silero:
    """Вместо сторожа: громко - речь; тихо - ждёт два раза по :data:`SILENT_S` и отдаёт фразу с первым из них."""

    def __init__(self):
        self.heard, self.began, self.loud, self.ready = 0, None, 0, []

    def reset(self):
        self.__init__()

    def accept_waveform(self, window):
        assert len(window) == WINDOW
        self.heard += WINDOW
        if np.abs(window).max() > 0.1:
            self.began = self.heard - WINDOW if self.began is None else self.began
            self.loud = self.heard
        elif self.began is not None and self.heard - self.loud >= 2 * SILENT_S * RATE:
            self.ready.append(SimpleNamespace(start=self.began, samples=[0.0] * (self.loud + int(SILENT_S * RATE) - self.began)))
            self.began = None

    def is_speech_detected(self):
        return self.began is not None

    def empty(self):
        return not self.ready

    @property
    def front(self):
        return self.ready[0]

    def pop(self):
        self.ready.pop(0)


def watch():
    return SpeechWatch(open_model=lambda path: Silero())


def sound(*spoken, seconds=10.0):
    """Тишина, а в ней ``spoken`` - от и до, с."""
    clip = np.zeros(int(seconds * RATE), np.float32)
    for began, ended in spoken:
        clip[int(began * RATE) : int(ended * RATE)] = 0.5
    return clip


def heard(ears, clip, piece):
    """Отдать звук кусками по ``piece`` отсчётов; что и когда договорили."""
    return [phrase for begin in range(0, len(clip), piece) for phrase in ears.hear(clip[begin : begin + piece])]


@pytest.mark.parametrize("piece", [700, 8000, 16000])
def test_a_phrase_is_where_it_was_however_the_sound_is_cut(piece):
    ears = watch()
    ears.forget(START)
    phrases = heard(ears, sound((1.0, 2.5), (5.0, 5.5)), piece)
    assert np.array(phrases) == pytest.approx(np.array([[START + 1.0, START + 2.5], [START + 5.0, START + 5.5]]), abs=0.05)
    assert ears.until == pytest.approx(START + 10.0) and not ears.speaking


def test_after_a_gap_the_time_is_counted_anew():
    ears = watch()
    ears.forget(START)
    heard(ears, sound((9.0, 10.0)), 8000)
    assert ears.speaking, "ещё не договорил"
    ears.forget(START + 60.0)
    assert not ears.speaking
    assert heard(ears, sound((1.0, 2.0)), 8000) == [pytest.approx((START + 61.0, START + 62.0), abs=0.05)]


def test_what_the_board_noticed_is_not_ours():
    """Решает первая фраза: речь с паузами короче трёх секунд не делим."""
    speeches = Speeches()
    speeches.on_board(True, START + 1.0)
    speeches.on_board(False, START + 1.1)
    assert not speeches.ours(START, START + 2.0) and not speeches.ours(START + 3.0, START + 4.0)
    assert not speeches.over(START + 30.0, False), "не наша - о конце молчим"
    assert speeches.ours(START + 40.0, START + 41.0)
    speeches.on_board(True, START + 43.0)
    assert speeches.ours(START + 43.0, START + 44.0), "начали нести - несём до конца"


@pytest.mark.parametrize("late, ours", [(NEAR_S / 2, False), (NEAR_S * 2, True)])
def test_the_board_is_a_little_late(late, ours):
    speeches = Speeches()
    speeches.on_board(True, START + 1.0 + late)
    assert speeches.ours(START, START + 1.0) is ours


def test_the_end_of_our_speech_is_told_once():
    speeches = Speeches()
    assert not speeches.over(START, False), "никто и не говорил"
    speeches.ours(START, START + 1.0)
    assert not speeches.over(START + 1.0 + PAUSE_S / 2, False)
    assert not speeches.over(START + 1.0 + PAUSE_S, True), "пауза кончилась: говорят дальше"
    assert speeches.over(START + 1.0 + PAUSE_S, False)
    assert not speeches.over(START + 100.0, False)

"""Фразы в очищенном звуке: где началась, где кончилась и кончилась ли вся речь."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_voice.core.far_speech import ASIDE_S, PAUSE_S, RATE, ROOM_S, SILENT_S, SPOKEN_S, WINDOW, Speech, SpeechWatch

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
        return self.began is not None and self.heard - self.began >= SPOKEN_S * RATE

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
    """Тишина, а в ней ``spoken`` - от и до, с, и насколько громко."""
    clip = np.zeros(int(seconds * RATE), np.float32)
    for began, ended, *loud in spoken:
        clip[int(began * RATE) : int(ended * RATE)] = loud[0] if loud else 0.5
    return clip


def heard(ears, clip, piece):
    """Отдать звук кусками по ``piece`` отсчётов; что и когда договорили."""
    return [phrase for begin in range(0, len(clip), piece) for phrase in ears.hear(clip[begin : begin + piece])]


def spans(phrases):
    return np.array([(phrase.began - START, phrase.ended - START) for phrase in phrases])


@pytest.mark.parametrize("piece", [700, 8000, 16000])
def test_a_phrase_is_where_it_was_however_the_sound_is_cut(piece):
    ears = watch()
    ears.forget(START)
    phrases = heard(ears, sound((1.0, 2.5), (5.0, 5.5)), piece)
    assert spans(phrases) == pytest.approx(np.array([[1.0, 2.5], [5.0, 5.5]]), abs=0.05)
    assert all((phrase.began - phrase.first, phrase.last - phrase.ended) == pytest.approx(ROOM_S) for phrase in phrases)
    assert ears.until == pytest.approx(START + 10.0) and not ears.speaking


def test_after_a_gap_the_time_is_counted_anew():
    ears = watch()
    ears.forget(START)
    heard(ears, sound((9.0, 10.0)), 8000)
    assert ears.speaking, "ещё не договорил"
    ears.forget(START + 60.0)
    assert not ears.speaking
    assert spans(heard(ears, sound((1.0, 2.0)), 8000)) == pytest.approx(np.array([[61.0, 62.0]]), abs=0.05)


def test_a_phrase_ends_when_only_the_television_is_heard():
    """Телевизор в углу не умолкает. Фраза, сказанная рядом, - без его слов, и ждёт она не его паузы."""
    ears, said, pieces = watch(), [], 0
    ears.forget(START)
    clip = sound((0.0, 20.0, 0.15), (4.0, 6.0, 0.8), seconds=20.0)
    while not said:
        said = ears.hear(clip[pieces * 8000 : (pieces + 1) * 8000])
        pieces += 1
    assert spans(said) == pytest.approx(np.array([[0.0, 3.65], [3.65, 6.35]]), abs=0.05)
    assert said[1].first == said[1].began and said[1].others_go_on, "по краям - чужие слова"
    assert pieces * 0.5 <= 6.0 + ASIDE_S + 0.5
    assert ears.until == said[1].last and not ears.speaking, "дальше слушаем с этого мига, как впервые"


def test_a_knock_is_not_a_louder_voice():
    """Просьба, а сразу за ней чашкой о стол: фраза - одна, и вся."""
    ears = watch()
    ears.forget(START)
    assert spans(heard(ears, sound((1.0, 3.0, 0.15), (3.1, 3.3, 0.9)), 8000)) == pytest.approx(np.array([[1.0, 3.3]]), abs=0.05)


def test_far_away_voices_are_not_told_by_loudness():
    """Вровень с шумом робота громкость гуляет сама: тихое начало - не чужой голос."""
    ears = watch()
    ears.forget(START)
    quiet = 0.011 / 0.6
    clip = sound((1.0, 3.0, 0.2), (3.0, 5.0, 0.6)) * quiet
    ears._model.accept_waveform = lambda window, hear=ears._model.accept_waveform: hear(window / quiet)
    assert len(heard(ears, clip, 8000)) == 1


def test_a_quiet_beginning_is_not_someone_else():
    """Имя в начале фразы говорят вполголоса: в тишине - сколько угодно тише, рядом с телевизором - громче него."""
    for clip, began in (
        (sound((2.0, 2.6, 0.12), (2.6, 4.0, 0.8)), 2.0),
        (sound((0.0, 9.0, 0.12), (3.0, 3.6, 0.25), (3.6, 5.0, 0.9)), 2.65),
    ):
        ears = watch()
        ears.forget(START)
        loud = heard(ears, clip, 4000)[-1 if began < 2.5 else 1]
        assert loud.began - START == pytest.approx(began, abs=0.05)


def test_the_end_of_speech_is_told_once():
    speech = Speech()
    assert not speech.over(START, False), "никто и не говорил"
    speech.said(START + 1.0)
    assert not speech.over(START + 1.0 + PAUSE_S / 2, False)
    assert not speech.over(START + 1.0 + PAUSE_S, True), "пауза кончилась: говорят дальше"
    assert speech.over(START + 1.0 + PAUSE_S, False)
    assert not speech.over(START + 100.0, False)

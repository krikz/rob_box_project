"""Рот лица под рацию: голос из ``/avatar/voice_in`` без текста → окна огибающей и гласные на слух."""

import numpy as np
import pytest

from rob_box_voice.core.envelope import FRAME_MS
from rob_box_voice.core.lips import QUIET, VOWEL_CODES
from rob_box_voice.core.radio_mouth import AGAIN, SPEECH_ID, RadioMouth

RATE, CHUNK = 16000, 320  # кусок рации — 20 мс
#: Форманты гласных: частота, ширина, высота холма.
FORMANTS = {
    "A": ((750, 90, 1.0), (1200, 110, 0.7), (2500, 150, 0.25)),
    "O": ((480, 70, 1.0), (850, 90, 0.6), (2400, 150, 0.05)),
    "U": ((310, 60, 1.0), (650, 80, 0.45), (2300, 150, 0.02)),
    "I": ((290, 60, 1.0), (2250, 130, 0.5), (3000, 180, 0.35)),
}


def _vowel(kind, seconds=0.6, loud=0.3, pitch=130.0):
    """Гармоники голоса под формантами гласной, int16."""
    at = np.arange(int(seconds * RATE)) / RATE
    sound = np.zeros(at.size)
    for harmonic in range(1, int(5000 / pitch)):
        hz = harmonic * pitch
        height = sum(gain / (1.0 + ((hz - centre) / width) ** 2) for centre, width, gain in FORMANTS[kind])
        sound += height / harmonic ** 0.6 * np.sin(2 * np.pi * hz * at + harmonic)
    return (sound / np.abs(sound).max() * loud * 32767).astype(np.int16)


def _radio(mouth, sound, begins=100.0):
    """Куски подряд, каждый звучит встык за прошлым; ответ — сообщения."""
    told = [mouth.feed(sound[at: at + CHUNK], begins + at / RATE) for at in range(0, len(sound), CHUNK)]
    return [shape for shape in told if shape is not None]


def test_a_message_for_every_window_repeats_the_last_ones_and_knows_when_they_sound():
    told = _radio(RadioMouth(), _vowel("A", seconds=0.4))
    assert len(told) == 10  # 0,4 с по 40 мс
    assert [len(shape.levels) for shape in told] == [1, 2, 3, 4, 4, 4, 4, 4, 4, 4]
    assert all(len(shape.levels) == len(shape.vowels) for shape in told)
    ends = [shape.t0 + len(shape.levels) * FRAME_MS / 1000 for shape in told]
    assert ends == pytest.approx([100.0 + 0.04 * (at + 1) for at in range(10)])
    assert len(told[-1].levels) == AGAIN + 1


@pytest.mark.parametrize("kind, wide", [("A", (1,)), ("O", (2, 4)), ("U", (2, 4)), ("I", (3, 5))])
def test_the_vowel_is_heard_without_a_text(kind, wide):
    """Губам важна ширина: «и» и «э» растягивают рот, «о» и «у» собирают."""
    told = _radio(RadioMouth(), _vowel(kind))
    assert {code for shape in told[3:] for code in shape.vowels} <= set(wide)


def test_the_codes_are_those_of_the_face():
    assert VOWEL_CODES == {"A": 1, "O": 2, "E": 3, "U": 4, "I": 5, "Y": 5}


def test_the_noise_of_the_microphone_leaves_the_mouth_shut():
    noise = (np.random.default_rng(5).normal(0.0, 0.002, RATE // 2) * 32767).astype(np.int16)
    for shape in _radio(RadioMouth(), noise):
        assert set(shape.levels) == {0.0} and set(shape.vowels) == {QUIET}


def test_a_queue_that_grew_moves_the_windows_with_it():
    """Кусок опоздал, вывод начал заново: окна уходят за звуком, а не остаются на старом месте."""
    mouth, sound = RadioMouth(), _vowel("A", seconds=1.0)
    half = len(sound) // 2
    _radio(mouth, sound[:half])
    late = _radio(mouth, sound[half:], begins=100.0 + half / RATE + 0.2)
    assert late[-1].t0 + len(late[-1].levels) * FRAME_MS / 1000 == pytest.approx(100.0 + 1.0 + 0.2)


def test_every_session_is_a_reply_of_its_own():
    """Лицо меряет громкость от самого громкого окна реплики: шёпот после крика не должен шевелить губами еле-еле."""
    mouth = RadioMouth()
    (first, *_), _ = _radio(mouth, _vowel("A", seconds=0.2)), mouth.begin()
    second = _radio(mouth, _vowel("O", seconds=0.2, loud=0.1), begins=200.0)
    assert first.speech_id != second[0].speech_id
    assert {first.speech_id.split("-")[0], second[0].speech_id.split("-")[0]} == {SPEECH_ID}
    assert second[0].t0 == pytest.approx(200.0) and len(second[0].levels) == 1


def test_an_odd_chunk_waits_for_its_window():
    mouth = RadioMouth()
    assert mouth.feed(np.zeros(100, dtype=np.int16), 1.0) is None
    assert mouth.feed(np.zeros(539, dtype=np.int16), 1.00625) is None
    shape = mouth.feed(np.zeros(1, dtype=np.int16), 1.0399375)
    assert len(shape.levels) == 1 and shape.t0 == pytest.approx(1.0)

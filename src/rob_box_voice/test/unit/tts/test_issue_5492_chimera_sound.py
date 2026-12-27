"""Звук Химеры (#5492): громкость, тишина по краям и куски - на звуке, который приходит частями."""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_mcp_tools.chimera_host.invoke import TIMBRES
from rob_box_voice.tts_providers.chimera_sound import (GAIN, PIECES_S, QUIET_S, SOFT_FROM, SPEECH_RATE, in_pieces,
                                                       louder, pcm)

WINDOW = SPEECH_RATE // 100


def _tone(seconds: float, level: float = 0.5) -> np.ndarray:
    at = np.arange(int(seconds * SPEECH_RATE)) / SPEECH_RATE
    return (level * np.sin(2 * np.pi * 200 * at)).astype(np.float32)


def _silence(seconds: float) -> np.ndarray:
    return np.zeros(int(seconds * SPEECH_RATE), dtype=np.float32)


def _cut(sound: np.ndarray, step: int) -> list:
    return [sound[at:at + step] for at in range(0, len(sound), step)]


def test_samples_of_the_engine_are_sixteen_bit():
    assert np.allclose(pcm(np.array([0, 16384, -32768], dtype="<i2").tobytes()), [0.0, 0.5, -1.0])


def test_every_body_has_its_gain():
    assert set(GAIN) == set(TIMBRES)


def test_a_burst_meets_a_soft_ceiling_and_ordinary_speech_is_not_touched():
    speech = np.linspace(-SOFT_FROM, SOFT_FROM, 1001, dtype=np.float32) / GAIN["male"]
    assert np.allclose(louder(speech, "male"), speech * GAIN["male"], atol=1e-6)
    burst = louder(np.linspace(0.0, 1.0, 1001, dtype=np.float32), "child")
    assert np.all(np.diff(burst) >= 0) and SOFT_FROM < burst[-1] <= 1.0
    assert np.allclose(louder(-np.ones(1, dtype=np.float32), "child"), -burst[-1])


@pytest.mark.parametrize("step", [64, 800, 100_000])
def test_silence_of_the_engine_is_cut_at_the_edges_and_pauses_inside_stay(step):
    """Нули по краям рендера - не речь; пауза между предложениями и тихий вдох перед словом - речь."""
    breath = _tone(0.05, level=0.01)
    reply = np.concatenate([breath, _tone(0.4), _silence(0.3), _tone(0.2)])
    rendered = np.concatenate([_silence(0.05), reply, _silence(0.45)])
    heard = np.concatenate(list(in_pieces(_cut(rendered, step))))
    assert abs(len(heard) - len(reply)) <= 2 * WINDOW
    assert np.array_equal(heard, rendered[int(0.05 * SPEECH_RATE):][:len(heard)])


def test_silence_alone_is_no_sound():
    assert list(in_pieces([_silence(0.3), _silence(0.3)])) == [] and list(in_pieces([])) == []


def test_pieces_grow_and_nothing_is_lost():
    sound = _tone(6.1)
    pieces = list(in_pieces(_cut(sound, 800)))
    assert np.array_equal(np.concatenate(pieces), sound)
    lengths = [len(piece) / SPEECH_RATE for piece in pieces]
    wanted = [*PIECES_S, *[PIECES_S[-1]] * (len(lengths) - len(PIECES_S) - 1)]
    assert lengths[:-1] == [pytest.approx(length) for length in wanted] and 0 < lengths[-1] <= PIECES_S[-1]


def test_the_end_of_a_short_reply_does_not_wait_for_the_silence_after_it():
    """«Привет!»: 0,55 с звука и полсекунды нулей. Последний кусок отдан через 0,1 с тишины, а не когда движок досчитал
    все нули: динамик к тому времени доиграл бы то, что получил, и посреди слова встала бы пауза."""
    taken = []

    def engine():
        for number, block in enumerate(_cut(np.concatenate([_tone(0.55), _silence(0.5)]), 800)):
            taken.append(number)
            yield block

    pieces = in_pieces(engine())
    heard = 0
    while heard < int(0.54 * SPEECH_RATE):
        heard += len(next(pieces))
    assert (len(taken) * 800) / SPEECH_RATE <= 0.55 + QUIET_S + 0.05

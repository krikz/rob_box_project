"""Губы под речь (#5542): код гласной каждого окна огибающей по тексту реплики и её звуку.

Слово Шифу 26.12.2026: «понравилось, как он анимирует под речь ртом … надо, чтоб у нас было также вживую». Настоящих
записей в репозитории нет: голос здесь — шум, у которого спектр каждого звука тот же, что у модели.
"""

from __future__ import annotations

from itertools import groupby

import numpy as np
import pytest

from rob_box_voice.core import lips as lp

RATE, WINDOW_MS = 24000, 40
#: Сколько звучит гласная, согласная и пауза, секунд.
LASTS = {**dict.fromkeys(lp.VOWEL_CODES, 0.16), lp.SILENCE: 0.3}


def voice(text, provider="", rate=RATE):
    """Звук текста: каждому классу — шум с его спектром и громкостью из модели."""
    model, chance = lp.lip_model(provider), np.random.default_rng(1)
    bands = lp._bands(int(rate * lp.SPAN_S), rate, model.shapes.shape[1])  # noqa: SLF001 — те же полосы, что слышит модель
    parts = []
    for sound in lp.sounds_of(text):
        if sound.more:
            continue
        number = lp.CLASSES.index(sound.kind)
        size = int(rate * LASTS.get(sound.kind, 0.08))
        noise = np.fft.rfft(chance.standard_normal(size))
        frequency = np.fft.rfftfreq(size, 1 / rate)
        gain = np.exp(0.5 * model.shapes[number]) / np.sqrt(bands.sum(axis=0))
        centres = np.fft.rfftfreq(int(rate * lp.SPAN_S), 1 / rate)[bands.argmax(axis=0)]
        shaped = np.fft.irfft(noise * np.interp(frequency, centres, gain, left=0.0, right=0.0), size)
        level = -90.0 if sound.kind == lp.SILENCE else -12.0 + model.levels[number]
        parts.append(shaped / np.sqrt(np.mean(shaped ** 2)) * 10 ** (level / 20))
    return np.concatenate(parts).astype(np.float32)


def shapes(codes):
    """Коды подряд без повторов: «мама» → 6 1 6 1."""
    return "".join(str(code) for code, _same in groupby(codes))


@pytest.mark.parametrize("provider", ["", "chimera"])
@pytest.mark.parametrize("text, wanted", [
    ("мама", "061610"),
    ("папу", "061640"),
    ("дуди, дуди", "0450450"),
])
def test_the_mouth_says_the_letters_of_the_text(text, wanted, provider):
    codes = lp.Lips(text, lp.lip_model(provider)).codes(voice(text, provider), RATE, WINDOW_MS)
    assert shapes(codes) == wanted


def test_a_window_for_every_level_of_the_envelope():
    from rob_box_voice.core.speech_owner import FRAME_MS, envelope_levels

    for rate in (16000, 22050, 44100, 48000):
        sound = voice("мы едем домой", rate=rate)[: rate + 123]
        stereo = np.repeat(sound[:, None], 2, axis=1)
        assert len(lp.Lips("мы едем домой").codes(stereo, rate, FRAME_MS)) == len(envelope_levels(stereo, rate))


@pytest.mark.parametrize("piece_s", [0.36, 0.4, 1.0])
def test_the_next_piece_of_a_stream_goes_on_and_hears_the_last_one_again(piece_s):
    """Какой буквой кончился кусок, видно по следующему: вместе они дают те же губы, что реплика целиком."""
    text = "мама, папу"
    sound, size = voice(text), int(RATE * piece_s)
    whole = lp.Lips(text).codes(sound, RATE, WINDOW_MS)
    lips, codes = lp.Lips(text), []
    for at in range(0, len(sound), size):
        fresh = lips.codes(sound[at: at + size], RATE, WINDOW_MS)
        assert lips.again * WINDOW_MS / 1000 == pytest.approx(min(at / RATE, lp.LOOK_BACK_S), abs=0.05)
        codes = codes[: len(codes) - lips.again] + fresh
    assert shapes(whole) == "06161061640" and len(codes) == len(whole)
    assert np.mean(np.array(codes) == np.array(whole)) > 0.95


def test_a_long_reply_is_heard_again_only_for_the_last_two_seconds():
    lips = lp.Lips("мама папа дуди мама папа дуди мама папа дуди")
    sound = voice("мама папа дуди мама папа дуди мама папа дуди")
    assert len(sound) > RATE * 4
    lips.codes(sound[: RATE * 3], RATE, WINDOW_MS)
    tail = lips.codes(sound[RATE * 3: RATE * 4], RATE, WINDOW_MS)
    assert lips.again == 50 and len(tail) == 75


def test_shut_lips_are_seen_and_vowels_hold_over_consonants():
    assert lp.windows([1, 1, 6, 1, 1, 1, 1, 1], 2, 4) == [1, 6, 6, 1]  # одно окно в 40 мс глаз не видит
    assert lp.windows([0, 1, 0, 0], 2, 2) == [1, 0]
    assert lp.windows([4, 4], 2, 3) == [4, 0, 0]  # звук длиннее разбора — тишина


def test_an_unstressed_o_is_said_with_an_open_mouth():
    """«О» без ударения звучит как «а»: губы показывают то, что слышно."""
    codes = lp.Lips("вода").codes(voice("вада"), RATE, WINDOW_MS)
    assert shapes(codes).strip("0") == "1"
    assert shapes(lp.Lips("дом").codes(voice("дом"), RATE, WINDOW_MS)).startswith("02")


@pytest.mark.parametrize("text", ["", "…", "123", "!?"])
def test_without_letters_there_is_no_hint(text):
    assert lp.Lips(text).codes(np.zeros(RATE), RATE, WINDOW_MS) == []


def test_silence_opens_no_mouth_and_an_empty_piece_is_no_window():
    assert not set(lp.Lips("привет").codes(np.zeros(RATE), RATE, WINDOW_MS)) & set(lp.VOWEL_CODES.values())
    assert lp.Lips("привет").codes(np.zeros(0), RATE, WINDOW_MS) == []

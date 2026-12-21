"""``utils/resample.py::resample_audio`` — линейный ресемплинг речи TTS к частоте ReSpeaker.

Заменяет ``test/test_resampling.py``: тот проверял собственную копию функции (и не собирался CI), настоящая могла
разойтись с копией незаметно. Модуль грузится по пути файла, минуя ``utils/__init__.py`` (он тянет ``pyaudio``), —
как в ``test_speaker_embeddings.py``; в ``sys.modules`` ничего не кладётся.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

_RESAMPLE = Path(__file__).resolve().parents[3] / "rob_box_voice" / "utils" / "resample.py"
_spec = importlib.util.spec_from_file_location("_resample_under_test", _RESAMPLE)
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)
resample_audio = _module.resample_audio


def _sine(rate: float, seconds: float = 1.0, hz: float = 440.0) -> np.ndarray:
    t = np.arange(int(rate * seconds)) / rate
    return np.sin(2 * np.pi * hz * t).astype(np.float32)


@pytest.mark.parametrize("source_rate", [22050, 24000, 48000, 8000])
def test_duration_is_kept_within_one_sample(source_rate):
    """22050 — Yandex, 24000 — Silero: секунда речи остаётся секундой на 16 кГц."""
    out = resample_audio(_sine(source_rate), source_rate, 16000)
    assert abs(len(out) - 16000) <= 1


def test_same_rate_returns_the_very_same_array():
    audio = _sine(16000)
    assert resample_audio(audio, 16000, 16000) is audio
    assert resample_audio(audio, 16000.004, 16000) is audio, "разница меньше 0,01 Гц — та же частота"


def test_tone_keeps_its_pitch_and_level():
    """Тон 440 Гц после 22050 → 16000 остаётся тоном 440 Гц той же амплитуды."""
    out = resample_audio(_sine(22050), 22050, 16000)
    spectrum = np.abs(np.fft.rfft(out))
    peak_hz = np.argmax(spectrum) * 16000 / len(out)
    assert peak_hz == pytest.approx(440.0, abs=2.0)
    assert float(np.max(np.abs(out))) == pytest.approx(1.0, abs=0.02)


def test_fractional_source_rate_changes_the_length_by_the_ratio():
    """Дробная частота — так ``tts_node`` меняет высоту голоса: длина меняется в отношении частот."""
    audio = _sine(16000)
    out = resample_audio(audio, 10022.7, 16000)
    assert len(out) == int(len(audio) / 10022.7 * 16000)


def test_ends_of_the_signal_are_kept():
    audio = np.linspace(-1.0, 1.0, 2205, dtype=np.float32)
    out = resample_audio(audio, 22050, 16000)
    assert out[0] == pytest.approx(-1.0) and out[-1] == pytest.approx(1.0)
    assert np.all(np.diff(out) > 0), "линейная интерполяция не ломает монотонность"

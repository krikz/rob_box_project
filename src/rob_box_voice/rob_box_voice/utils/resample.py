"""
Lightweight audio resampling helper — numpy-only, no ``pyaudio``.

ADR-0145 §4 TTSNode step 1 — moved verbatim from ``tts_node.py`` (no
behaviour change); ``tts_node`` re-exports :func:`resample_audio` for
backward compatibility.

Deliberately a separate module from ``utils/audio_utils.py``: that module
does ``import pyaudio`` at top level (used by its ReSpeaker/PyAudio device
helpers), and ``tts_node.py`` never imported ``audio_utils`` before this
refactor. Putting ``resample_audio`` there would make importing
``rob_box_voice.tts_node`` transitively pull in ``pyaudio`` — a new
import-time dependency the original module never had, i.e. a behaviour
change this "clean transfer" step must not introduce.

Вниз — через фильтр (#5492): до 27.12.2026 48 кГц в 16 переводились выбором отсчётов, и всё, что выше 8 кГц — «с»,
«ш», «щ», «ц», — складывалось обратно в слышимое шумом. 162 реплики Химеры, офлайн-распознаватель робота (vosk):
453 слова из 1554 без фильтра, 505 с ним.
"""

from functools import lru_cache

import numpy as np

#: Фильтр перед понижением частоты: его плечо в отсчётах новой частоты, докуда пропускать (доля новой частоты, предел —
#: половина) и крутизна окна Кайзера. 48 → 16 кГц: 145 отсчётов, до 6,9 кГц ровно, с 8,2 кГц — тише на 67 дБ.
FILTER_REACH = 24
FILTER_PASS = 0.47
FILTER_BETA = 6.0


@lru_cache(maxsize=16)
def low_pass(ratio: float) -> np.ndarray:
    """Фильтр для понижения частоты в ``ratio`` раз (новая / старая, меньше единицы): оконный синк, усиление 1."""
    reach = int(np.ceil(FILTER_REACH / ratio))
    at = np.arange(-reach, reach + 1)
    kernel = np.sinc(2.0 * FILTER_PASS * ratio * at) * np.kaiser(len(at), FILTER_BETA)
    return kernel / kernel.sum()


def resample_audio(audio: np.ndarray, orig_sr: float, target_sr: float) -> np.ndarray:
    """
    Resample audio from original sample rate to target sample rate using linear interpolation.

    Going down, the sound first passes :func:`low_pass`: what the new rate cannot carry is removed
    instead of folding back into the audible band.

    This is a lightweight resampling implementation suitable for TTS audio where:
    - Low latency is important (no heavy dependencies like scipy/librosa)
    - Audio quality is acceptable for voice synthesis
    - Minimal artifacts for pitch shifting within reasonable range (1.0-3.0x)

    Args:
        audio: Audio data as numpy array (mono, float32, range -1.0 to 1.0)
        orig_sr: Original sample rate (e.g., 22050 or 10022.7 for fractional rates)
        target_sr: Target sample rate (e.g., 16000)

    Returns:
        Resampled audio at target sample rate
    """
    if abs(orig_sr - target_sr) < 0.01:  # Use epsilon comparison for floats
        return audio
    if target_sr < orig_sr and len(audio):  # пустой звук - отказ синтеза: об этом скажет ошибка ниже
        kernel = low_pass(target_sr / orig_sr)
        audio = np.convolve(np.pad(audio, len(kernel) // 2, mode="edge"), kernel, "valid")

    # Calculate the resampling ratio
    duration = len(audio) / orig_sr
    target_length = int(duration * target_sr)

    # Create new time indices for interpolation
    orig_indices = np.linspace(0, len(audio) - 1, len(audio))
    target_indices = np.linspace(0, len(audio) - 1, target_length)

    # Linear interpolation
    resampled = np.interp(target_indices, orig_indices, audio)

    return resampled


class Thinner:
    """Понижение частоты в целое число раз для звука, который приходит кусками: тот же фильтр (:func:`low_pass`), а
    хвост прошлого куска помнится — стыков не слышно, и кусками выходит то же, что целиком."""

    def __init__(self, times: int) -> None:
        self._times = int(times)
        self._kernel = low_pass(1.0 / self._times)
        self._tail = np.zeros(len(self._kernel) - 1, dtype=np.float32)
        self._skip = 0

    def __call__(self, piece: np.ndarray) -> np.ndarray:
        if not len(piece):
            return np.zeros(0, dtype=np.float32)
        joined = np.concatenate([self._tail, piece])
        self._tail = joined[len(joined) - len(self._tail):]
        smooth = np.convolve(joined, self._kernel, "valid")  # по отсчёту на отсчёт куска
        kept = smooth[self._skip::self._times]
        self._skip = (self._skip - len(smooth)) % self._times
        return kept.astype(np.float32)

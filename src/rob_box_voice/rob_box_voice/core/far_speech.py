"""Речь, которой плата не заметила: обычный голос в двух-трёх шагах (#7419).

Кто рядом говорит, решает сам ReSpeaker - и слышит только громкое: лидар и вентиляторы шумят у микрофонов, как разговор в метре. Голос
на 4 дБ громче этого шума плата пропустила весь, 48 фраз из 48. Без своего шума (``core/sound_clean.py``) его слышно: сторож речи
(``silero``, MIT) замечает все 48 и на 6 дБ тише.

Здесь - где в очищенном звуке фраза началась и кончилась (:class:`SpeechWatch`) и чья она (:class:`Speeches`): что заметила плата, отдаст
плата. Режет и чистит фразы ``core/ear.py``, носит ``ear_node``, а роботу ли они сказаны, решает ``stt_node`` (``core/far_calls.py``).
Сколько слышно с какой громкости - ``docs/dialog/far_speech.md``.
"""

from __future__ import annotations

from collections import deque
from pathlib import Path
from typing import Any, Callable, Deque, List, Optional, Tuple

import numpy as np

#: Фразы (``audio_common_msgs/AudioDataStamped``, PCM16 моно, 16 кГц), ``header.stamp`` - когда пришёлся первый отсчёт. Пустой звук - речь
#: кончилась. Издаёт ``ear_node``, читает ``stt_node``.
TOPIC = "/audio/far_speech"
#: Кладёт на плату ресурсный пак: ``speech-watch-silero``.
MODEL = Path("/models/silero-vad/silero_vad.onnx")
RATE = 16000
#: Сторож судит кусками по 32 мс и ждёт голос примерно такой громкости: во столько поднимаем шум самого робота.
WINDOW, OWN_LOUD = 512, 0.01
#: С какой уверенности это речь; короче :data:`SPOKEN_S` - не слово, длиннее :data:`LONGEST_S` - отдаём по частям.
SURE, SPOKEN_S, LONGEST_S = 0.5, 0.25, 12.0
#: Сколько тишины кончает фразу. ``sherpa_onnx`` ждёт её дважды - в самом стороже и поверх него: пауза выходит вдвое длиннее, 0,7 с.
SILENT_S = 0.35
#: Пауза длиннее - кончилась и речь: столько же ждёт и плата (``speech_continuation`` у ``audio_node``).
PAUSE_S = 3.0
#: Плата отмечает голос с опозданием до стольких секунд.
NEAR_S = 0.3


def _open(path: Path) -> Any:
    """Сторож в память. Нет файла или пакета - исключение: робот слышит, как раньше, одной платой."""
    if not path.is_file():
        raise FileNotFoundError(f"нет файла {path}")
    import sherpa_onnx  # noqa: PLC0415 - есть только в образе голоса

    config = sherpa_onnx.VadModelConfig()
    silero = config.silero_vad
    silero.model, silero.window_size, silero.threshold = str(path), WINDOW, SURE
    silero.min_speech_duration, silero.min_silence_duration, silero.max_speech_duration = SPOKEN_S, SILENT_S, LONGEST_S
    config.sample_rate, config.num_threads = RATE, 1
    return sherpa_onnx.VoiceActivityDetector(config, buffer_size_in_seconds=2.0 * LONGEST_S)


class SpeechWatch:
    """Где в звуке фразы. Куски приходят подряд; пропало что-то между ними - :meth:`forget` и слушаем заново."""

    def __init__(self, path: Path = MODEL, open_model: Callable[[Path], Any] = _open) -> None:
        self._model = open_model(path)
        self._rest = np.zeros(0, np.float32)
        #: Когда пришёлся отсчёт, с которого сторож считает, и докуда уже слушали.
        self._zero = self.until = 0.0

    def forget(self, began: float) -> None:
        """Слушать с мига ``began``, как впервые."""
        self._model.reset()
        self._rest = np.zeros(0, np.float32)
        self._zero = self.until = began

    def hear(self, sound: np.ndarray) -> List[Tuple[float, float]]:
        """Следующий кусок, моно, от -1 до 1. Фразы, которые в нём договорили: когда началась и когда кончилась."""
        self.until += len(sound) / RATE
        sound = np.concatenate([self._rest, sound])
        whole = len(sound) // WINDOW * WINDOW
        for begin in range(0, whole, WINDOW):
            self._model.accept_waveform(sound[begin : begin + WINDOW])
        self._rest = sound[whole:]
        phrases = []
        while not self._model.empty():
            phrase = self._model.front
            began = self._zero + phrase.start / RATE
            phrases.append((began, began + len(phrase.samples) / RATE - SILENT_S))  # слова сторож отдаёт с тишиной после них
            self._model.pop()
        return phrases

    @property
    def speaking(self) -> bool:
        """Говорят ли прямо сейчас."""
        return bool(self._model.is_speech_detected())


class Speeches:
    """Чья речь: заметила её плата - фразы отдаст она, нет - несём мы. Решает первая фраза; паузы короче :data:`PAUSE_S` речь не рвут."""

    def __init__(self) -> None:
        #: Когда голос отмечала плата; отмечает сейчас - конца ещё нет.
        self._noticed: Deque[List[float]] = deque(maxlen=50)
        self._until: Optional[float] = None
        self._ours = False

    def on_board(self, speaking: bool, now: float) -> None:
        """Плата услышала голос или тишину (``/audio/vad``)."""
        if speaking:
            self._noticed.append([now, float("inf")])
        elif self._noticed:
            self._noticed[-1][1] = min(self._noticed[-1][1], now)

    def ours(self, began: float, ended: float) -> bool:
        """Сказана фраза. Нести её нам?"""
        if self._until is None:
            self._ours = not any(start < ended + NEAR_S and end > began - NEAR_S for start, end in self._noticed)
        self._until = ended
        return self._ours

    def over(self, now: float, speaking: bool) -> bool:
        """Кончилась ли речь, которую несли мы; говорит об этом один раз."""
        if self._until is None or speaking or now - self._until < PAUSE_S:
            return False
        self._until = None
        return self._ours


__all__ = ["LONGEST_S", "MODEL", "OWN_LOUD", "PAUSE_S", "RATE", "TOPIC", "SpeechWatch", "Speeches"]

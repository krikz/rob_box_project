"""Рот лица под рацию: голос из ``/avatar/voice_in`` → окна ``SpeechEnvelope`` (ADR-0150 §5.5.4). Без ROS.

Динамиком робота говорит человек, из шлема или голосовым из Telegram, а рот стоял: огибающую слал только ``tts_node``.
Текста этой речи никто не знает, поэтому гласная берётся на слух — моделью голоса, по которой губы ведут озвучку
(:mod:`.lips`). Одно окно она узнаёт через раз, но путает соседние по ширине губ, и глазу этого хватает. Шестнадцать
фраз голоса, которого модель не слышала, с размеченными губами (30.12.2026): рот ошибается в раскрытии на 0,09, с
текстом — на 0,08, без гласной — на 0,18.

Кусок рации звучит через 135 мс (замер на роботе), а кадр идёт до светодиодов 60. Поэтому сообщение уходит на каждое
окно и повторяет прошлые: их гласную уточнил звук, который пришёл следом, а лицо верит последнему. При запасе меньше
120 мс ширина рта перестаёт следовать за голосом.
"""

from __future__ import annotations

from collections import deque
from typing import Any, Deque, List, NamedTuple, Optional

import numpy as np

from .envelope import FRAME_MS, envelope_levels
from .lips import CLASSES, HOP_S, QUIET, VOWEL_CODES, features, lip_model

#: Начало ``SpeechEnvelope.speech_id`` рации. По нему лицо знает, что говорит человек, а не робот.
SPEECH_ID = "radio"
#: Столько прошлых окон повторяет сообщение.
AGAIN = 3
#: RMS окна тише этого — шум микрофона, рот закрыт (порог голоса у шлема — 200 из 32768).
SILENCE_RMS = 0.006
#: Громкость сеанса, от которой считается «громко», — по последним трём секундам.
_HEARD_FRAMES = 150
#: Кадров модели в окне огибающей.
_FRAMES = round(FRAME_MS / 1000 / HOP_S)
_VOWELS = np.array([CLASSES.index(kind) for kind in VOWEL_CODES])
_CODES = np.array(list(VOWEL_CODES.values()))


class RadioEnvelope(NamedTuple):
    """Окна по ``FRAME_MS``; первое звучит с ``t0``, секунды epoch."""

    speech_id: str
    t0: float
    levels: List[float]
    vowels: List[int]


class RadioMouth:
    """Один сеанс рации: от нажатия до тишины. Новый сеанс — :meth:`begin`."""

    def __init__(self, rate: int = 16000) -> None:
        self._rate, self._window = rate, rate * FRAME_MS // 1000
        self._model = lip_model()
        self._session = 0
        self.begin()

    def begin(self) -> None:
        """Новый сеанс: лицо меряет громкость от самого громкого окна реплики, прошлый говорил иначе."""
        self._session += 1
        self.speech_id = f"{SPEECH_ID}-{self._session}"
        self._sound = np.zeros(0, dtype=np.float32)  # звук с окна ``_first``
        self._first = self._told = self._heard = 0  # окно начала хвоста; окон отдано; отсчётов пришло
        self._zeros: Deque[float] = deque(maxlen=15)  # когда зазвучало начало сеанса, по последним кускам
        self._loud: Deque[float] = deque(maxlen=_HEARD_FRAMES)

    def feed(self, samples: Any, sounds_at: float) -> Optional[RadioEnvelope]:
        """Кусок int16, который зазвучит в ``sounds_at``; ``None`` — новое окно ещё не набралось."""
        chunk = np.asarray(samples, dtype=np.float32) / 32768.0
        self._sound = np.concatenate([self._sound, chunk])
        self._zeros.append(sounds_at - self._heard / self._rate)
        self._heard += chunk.size
        ready = self._heard // self._window
        if ready == self._told:
            return None
        since = max(self._first, self._told - AGAIN)
        sound = self._sound[(since - self._first) * self._window: (ready - self._first) * self._window]
        levels = [level if level >= SILENCE_RMS else 0.0 for level in envelope_levels(sound, self._rate)]
        vowels = self._vowels(sound, fresh=ready - self._told)
        self._told = ready
        self._sound, self._first = self._sound[(since - self._first) * self._window:], since
        return RadioEnvelope(self.speech_id, float(np.median(self._zeros)) + since * FRAME_MS / 1000, levels,
                             [vowel if level else QUIET for vowel, level in zip(vowels, levels)])

    def _vowels(self, sound: np.ndarray, fresh: int) -> List[int]:
        """Гласная каждого окна; на согласной — ``QUIET``: губы держат прошлую."""
        shape, level = features(sound, self._rate, self._model.shapes.shape[1])
        self._loud.extend(level[-fresh * _FRAMES:])
        scores = self._model.scores(shape, level - np.percentile(self._loud, 95))
        near = np.pad(scores, ((1, 1), (0, 0)), mode="edge")
        soft = (near[:-2] + near[1:-1] + near[2:]).reshape(-1, _FRAMES, len(CLASSES)).sum(axis=1)
        best = soft.argmax(axis=1)
        return np.where(np.isin(best, _VOWELS), _CODES[soft[:, _VOWELS].argmax(axis=1)], QUIET).tolist()


__all__ = ["AGAIN", "RadioEnvelope", "RadioMouth", "SILENCE_RMS", "SPEECH_ID"]

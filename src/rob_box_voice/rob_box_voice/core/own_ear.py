"""Своё ухо робота (#7419): слышно ли в фразе «робот» или «роббокс» - без облака, в этом же процессе.

Облако получает каждую фразу рядом с роботом, а к нему из них обращаются в шести из ста: 23-27.12.2026 ушло 3029 фраз,
из них 170 с именем, остальное - разговоры мастерской, видео и музыка. Ухо слышит имя само. Пока оно **в тени**
(:func:`watch`): слушает ту же фразу, что и облако, и пишет в журнал, насколько слышно имя. Поведение робота не
меняется: сначала неделя журнала покажет, сколько настоящих обращений ухо пропускает (``scripts/dialog/ear_report.py``).

Сеть, обучение и формат весов - с колонки «Игорёк» (``krikz/rob_box_station``, ``training/kws``): маленькая DS-CNN на
полосах mel, окно - секунда, ответ - раз в 0,1 с. Там её считает программа на C, здесь - numpy: фраза в пять секунд
занимает сотые доли секунды, а сборки под плату не нужно. Как обучали на имя робота - ``docs/dialog/own_ear.md``.
"""

from __future__ import annotations

import struct
import time
from concurrent.futures import ThreadPoolExecutor
from importlib import resources
from typing import Any, Dict, List, NamedTuple, Optional

import numpy as np

from rob_box_voice.core.utterance_id import compute_utterance_id

#: Веса, с которыми ухо приехало; метки с «_» - тишина и чужое, наружу не отдаются.
WEIGHTS = "robot_ear.bin"
#: Как модель зовёт имя робота.
NAME = "robot"
#: Ответ - раз в столько кадров по 10 мс.
STEP_FRAMES = 10
#: Фраз в очереди больше - ухо отстало от разговора, эту пропускаем: оно в тени, а процессор нужен распознаванию.
WAITING_MAX = 2


class Heard(NamedTuple):
    """Насколько слышно слово (0..1) и на какой секунде звука - концом окна."""

    score: float
    at_s: float


class _Block(NamedTuple):
    """Блок сети: свёртка 3x3 по каждому каналу (``spread`` раздвигает ядро по времени), потом точечная."""

    stride: int
    spread: int
    deep: np.ndarray  # [каналы, 9]
    deep_bias: np.ndarray
    point: np.ndarray  # [выходы, каналы]
    point_bias: np.ndarray


class Ear:
    """Сеть из файла весов (``KWS2``: заголовок, числа float32 подряд, метки) и счёт по целой фразе разом."""

    def __init__(self, raw: bytes) -> None:
        if raw[:4] != b"KWS2":
            raise ValueError("это не веса уха: нет пометки KWS2")
        classes, self.mels, self.fft, self.hop, self.frames, self.rate, stem, blocks = struct.unpack_from("<8i", raw, 4)
        shapes = [struct.unpack_from("<3i", raw, 36 + 12 * number) for number in range(blocks)]
        place = 36 + 12 * blocks

        def take(*shape: int) -> np.ndarray:
            nonlocal place
            count = int(np.prod(shape))
            part = np.frombuffer(raw, "<f4", count, place).reshape(shape)
            place += 4 * count
            return part

        self._hann, self._bank = take(self.fft), take(self.fft // 2 + 1, self.mels)
        self._stem, self._stem_bias = take(stem, 25), take(stem)
        self._blocks: List[_Block] = []
        width = stem
        for out, stride, spread in shapes:
            self._blocks.append(_Block(stride, spread, take(width, 9), take(width), take(out, width), take(out)))
            width = out
        self._head, self._head_bias = take(classes, width), take(classes)
        size, = struct.unpack_from("<i", raw, place)
        self.labels = raw[place + 4: place + 4 + size].decode("utf-8").split("\n")

    def hear(self, pcm: bytes) -> Dict[str, Heard]:
        """Самое громкое место каждого слова во фразе PCM16 моно. Фраза короче секунды дополняется тишиной."""
        wave = np.frombuffer(pcm[:len(pcm) - len(pcm) % 2], "<i2").astype(np.float32) / 32768.0
        wave = np.pad(wave, (0, max(0, self.rate - len(wave))))
        scores = self._smooth(self._scores(self._windows(self._logmel(wave))))
        best = scores.argmax(axis=0)
        ends = (best * STEP_FRAMES + self.frames - 1) * self.hop + self.fft
        return {label: Heard(float(scores[row, column]), round(float(end) / self.rate, 2))
                for column, (label, row, end) in enumerate(zip(self.labels, best, ends)) if not label.startswith("_")}

    # -- счёт --

    def _logmel(self, wave: np.ndarray) -> np.ndarray:
        """[кадры, полосы]."""
        count = 1 + (len(wave) - self.fft) // self.hop
        frames = np.lib.stride_tricks.sliding_window_view(wave, self.fft)[::self.hop][:count]
        power = np.abs(np.fft.rfft(frames * self._hann, axis=1)) ** 2
        return np.log(power.astype(np.float32) @ self._bank + 1e-6)

    def _windows(self, mel: np.ndarray) -> np.ndarray:
        """[окна, полосы, кадры окна] без среднего по времени."""
        windows = np.lib.stride_tricks.sliding_window_view(mel, self.frames, axis=0)[::STEP_FRAMES]
        return windows - windows.mean(axis=2, keepdims=True)

    def _scores(self, x: np.ndarray) -> np.ndarray:
        """Вероятности классов каждого окна."""
        high, wide = (self.mels + 1) // 2, (self.frames + 1) // 2
        framed = np.pad(x, ((0, 0), (2, 2), (2, 2)))
        shifts = np.stack([framed[:, up:, side:][:, ::2, ::2][:, :high, :wide]  # ядро 5x5 с шагом 2
                           for up in range(5) for side in range(5)], axis=1)
        x = _mix(self._stem, self._stem_bias, shifts)
        for block in self._blocks:
            x = _mix(block.point, block.point_bias, _depthwise(block, x))
        logits = x.mean(axis=(2, 3)) @ self._head.T + self._head_bias
        odds = np.exp(logits - logits.max(axis=1, keepdims=True))
        return odds / odds.sum(axis=1, keepdims=True)

    @staticmethod
    def _smooth(scores: np.ndarray) -> np.ndarray:
        """Среднее двух соседних окон: слово держится в них дольше, чем случайное созвучие."""
        before = np.concatenate([scores[:1], scores[:-1]])
        return (scores + before) / 2


def _mix(weights: np.ndarray, bias: np.ndarray, x: np.ndarray) -> np.ndarray:
    """Точечная свёртка и ReLU: [окна, входы, высота, ширина] -> [окна, выходы, высота, ширина]."""
    count, channels, high, wide = x.shape
    flat = weights @ x.reshape(count, channels, high * wide)
    return np.maximum(flat + bias[:, None], 0.0).reshape(count, len(weights), high, wide)


def _depthwise(block: _Block, x: np.ndarray) -> np.ndarray:
    """Свёртка 3x3 отдельно по каждому каналу и ReLU."""
    step, spread = block.stride, block.spread
    high, wide = ((size - 1) // step + 1 for size in x.shape[2:])
    framed = np.pad(x, ((0, 0), (0, 0), (1, 1), (spread, spread)))
    out = np.broadcast_to(block.deep_bias[:, None, None], (*x.shape[:2], high, wide)).copy()
    for number in range(9):
        up, side = number // 3, number % 3 * spread
        out += framed[:, :, up:, side:][:, :, ::step, ::step][:, :, :high, :wide] * block.deep[:, number, None, None]
    return np.maximum(out, 0.0)


def load(name: str = WEIGHTS) -> Ear:
    """Ухо с весами из пакета."""
    return Ear(resources.files("rob_box_voice.core").joinpath("data", name).read_bytes())


# -- в тени -----------------------------------------------------------------------------------------------------------


def line(heard: Dict[str, Heard], utterance_id: str, seconds: float, spent_s: float) -> str:
    """Строка журнала: слова по порядку модели. Её читает ``scripts/dialog/ear_report.py``."""
    words = " ".join(f"{word}={found.score:.2f}@{found.at_s:.1f}" for word, found in heard.items())
    return f"👂 [ear] {utterance_id} {words} | {seconds:.2f} с звука за {spent_s * 1000:.0f} мс"


class Shadow:
    """Ухо рядом с распознаванием: слушает каждую фразу ReSpeaker в своём потоке и пишет, что слышно. Его не ждут."""

    def __init__(self, ear: Ear, log: Any) -> None:
        self._ear, self._log = ear, log
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="own-ear")
        self._waiting = 0

    def on_speech(self, msg: Any) -> None:
        """``/audio/speech_audio``: та же фраза, что уходит в облако."""
        if self._waiting >= WAITING_MAX:
            return
        self._waiting += 1
        self._pool.submit(self._listen, bytes(msg.data))

    def _listen(self, pcm: bytes) -> None:
        try:
            began = time.monotonic()
            heard = self._ear.hear(pcm)
            seconds = len(pcm) / 2 / self._ear.rate
            self._log.info(line(heard, compute_utterance_id(pcm), seconds, time.monotonic() - began))
        except Exception as exc:  # noqa: BLE001 - ухо в тени: его беда распознаванию не помеха
            self._log.warning(f"👂 [ear] не разобрал фразу: {type(exc).__name__}: {exc}")
        finally:
            self._waiting -= 1


def watch(node: Any, audio_type: Any, qos: Any) -> Optional[Shadow]:
    """``stt_node``: завести ухо в тени (параметр ``own_ear``). Не завелось - строка в журнал, слышит только облако."""
    node.declare_parameter("own_ear", False)
    if node.get_parameter("own_ear").value is not True:
        return None
    try:
        shadow = Shadow(load(), node.get_logger())
    except (OSError, ValueError) as exc:
        node.get_logger().warning(f"👂 [ear] ухо не завелось: {type(exc).__name__}: {exc}")
        return None
    node.create_subscription(audio_type, "/audio/speech_audio", shadow.on_speech, qos)
    node.get_logger().info("👂 [ear] своё ухо слушает имя в тени: на ответы не влияет")
    return shadow


__all__ = ["Ear", "Heard", "NAME", "Shadow", "line", "load", "watch"]

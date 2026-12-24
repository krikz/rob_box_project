#!/usr/bin/env python3
"""
voice_model.py — какой моделью голос превращается в вектор и как такие векторы сравнивать (#3999, #4156).

Моделей две:

* ``resemblyzer`` — с ней робот жил до 24.12.2026: 256 чисел, похожесть — косинус как есть;
* модель из профиля: веса ONNX считает ``sherpa_onnx``. Сейчас это CAM++ из 3D-Speaker, 192 числа.

Профиль — JSON в ``docker/sound/config/voice_assistant``. В нём то, без чего числа новой модели нельзя
сравнивать с порогами узла:

* средний вектор микрофона робота: он сидит в каждой записи этого микрофона и сближает чужие голоса, поэтому
  перед сравнением вычитается (долей ``mean_share``);
* шкала «косинус модели → шкала порогов»: 0,72 («узнан») и 0,80 («назвать по имени») значат для обеих моделей
  одно и то же, и остальному роботу всё равно, кто считал вектор.

В базе лежит вектор модели как он есть, без вычитания и шкалы: перемерили профиль — голоса заново не собираем.
Откуда числа — docs/dialog/voice_models_2026-12-24.md.

Модель включает ``speaker_id_node`` (параметр ``voice_model_profile``). Не включилась — робот остаётся на
resemblyzer, причина уходит в журнал.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional, Tuple

import numpy as np

RESEMBLYZER: str = "resemblyzer"
SAMPLE_RATE: int = 16000
# Меньше 0,3 с речи вектора не считаем: на совсем коротком куске модель отдаёт NaN, чуть длиннее — случайный голос.
MIN_SPEECH_SAMPLES: int = 4800
# Двух потоков из четырёх хватает: фраза в 5 с считается за доли секунды, а рядом работают распознавание и звук.
NUM_THREADS: int = 2


def _unit(vector: np.ndarray) -> np.ndarray:
    return vector / (np.linalg.norm(vector) + 1e-9)


@dataclass(frozen=True, eq=False)
class VoiceProfile:
    """Чем и как сравнивать векторы одной модели. ``sherpa_onnx`` не нужен: им пользуется и чистка базы голосов."""

    name: str
    weights: str
    shift: np.ndarray
    scale: Tuple[Tuple[float, float], ...]

    def similarity(self, left: np.ndarray, right: np.ndarray) -> float:
        """Похожесть двух голосов в шкале порогов узла: −1…1, один и тот же вектор — 1."""
        return self.to_node_scale(float(np.dot(self._without_channel(left), self._without_channel(right))))

    def _without_channel(self, vector: np.ndarray) -> np.ndarray:
        return _unit(_unit(np.asarray(vector, dtype=np.float64)) - self.shift)

    def to_node_scale(self, cosine: float) -> float:
        """Косинус модели → шкала порогов узла; ниже первой точки продолжает первый отрезок."""
        (first_x, first_y), (second_x, second_y) = self.scale[0], self.scale[1]
        if cosine < first_x:
            value = first_y + (cosine - first_x) * (second_y - first_y) / (second_x - first_x)
        else:
            value = float(np.interp(cosine, [x for x, _ in self.scale], [y for _, y in self.scale]))
        return max(-1.0, min(1.0, value))


def load_profile(path: str) -> VoiceProfile:
    """Профиль модели из JSON. Нельзя понять — ``ValueError`` со словами, что не так."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    missing = [key for key in ("name", "weights", "mean", "mean_share", "scale") if key not in data]
    if missing:
        raise ValueError(f"в профиле {path} нет полей: {', '.join(missing)}")
    name = str(data["name"]).strip()
    if name in ("", RESEMBLYZER):
        raise ValueError(f"имя модели {name!r} занято или пустое")
    mean = np.asarray(data["mean"], dtype=np.float64)
    if mean.ndim != 1 or mean.size < 2 or not np.isfinite(mean).all():
        raise ValueError("mean — не вектор из конечных чисел")
    share = float(data["mean_share"])
    if not 0.0 <= share <= 1.0:
        raise ValueError(f"mean_share={share} вне 0…1")
    scale = tuple((float(x), float(y)) for x, y in data["scale"])
    rising = all(left[0] < right[0] and left[1] < right[1] for left, right in zip(scale, scale[1:]))
    if len(scale) < 2 or not rising:
        raise ValueError("scale — нужны хотя бы две точки, обе координаты растут")
    return VoiceProfile(name=name, weights=str(data["weights"]), shift=share * mean, scale=scale)


class _Resemblyzer:
    """Модель по умолчанию: вектор считает уже загруженный ``VoiceEncoder``, похожесть — косинус."""

    name = RESEMBLYZER

    @staticmethod
    def embed(speech: np.ndarray, resemblyzer_embed: Callable[[np.ndarray], np.ndarray]) -> Optional[np.ndarray]:
        return resemblyzer_embed(speech)

    @staticmethod
    def similarity(left: np.ndarray, right: np.ndarray) -> float:
        return float(np.dot(_unit(left), _unit(right)))


class _OnnxModel:
    """Модель из профиля: вектор считает ``sherpa_onnx``."""

    def __init__(self, profile: VoiceProfile, extractor: Any) -> None:
        self.name = profile.name
        self.similarity = profile.similarity
        self._extractor = extractor

    def embed(self, speech: np.ndarray, _resemblyzer_embed: Callable[..., Any]) -> Optional[np.ndarray]:
        """Единичный вектор фразы (речь без пауз, 16 кГц); ``None`` — речи мало или модель вернула не числа."""
        if len(speech) < MIN_SPEECH_SAMPLES:
            return None
        stream = self._extractor.create_stream()
        stream.accept_waveform(sample_rate=SAMPLE_RATE, waveform=np.asarray(speech, dtype=np.float32))
        stream.input_finished()
        if not self._extractor.is_ready(stream):
            return None
        vector = np.asarray(self._extractor.compute(stream), dtype=np.float32)
        length = float(np.linalg.norm(vector))
        if not np.isfinite(length) or length <= 0.0:
            return None
        return vector / length


def _open_model(profile: VoiceProfile) -> _OnnxModel:
    import sherpa_onnx  # есть только в образе голоса

    config = sherpa_onnx.SpeakerEmbeddingExtractorConfig(model=profile.weights, num_threads=NUM_THREADS, provider="cpu")
    if not config.validate():
        raise ValueError(f"нет файла модели {profile.weights}")
    extractor = sherpa_onnx.SpeakerEmbeddingExtractor(config)
    if extractor.dim != profile.shift.size:
        raise ValueError(f"модель отдаёт {extractor.dim} чисел, а в профиле их {profile.shift.size}")
    return _OnnxModel(profile, extractor)


_RESEMBLYZER_MODEL = _Resemblyzer()
_active: Any = _RESEMBLYZER_MODEL


def active() -> Any:
    """Модель, которой процесс считает и сравнивает голоса сейчас (``name``, ``embed``, ``similarity``)."""
    return _active


def activate(profile_path: str) -> str:
    """Включить модель из профиля; пустой путь — resemblyzer. Возвращает причину отказа, ``""`` — всё включилось."""
    global _active
    _active = _RESEMBLYZER_MODEL
    if not profile_path:
        return ""
    try:
        _active = _open_model(load_profile(profile_path))
    except Exception as exc:  # любая причина — остаёмся на resemblyzer: узнавание важнее новой модели
        return f"{type(exc).__name__}: {exc}"
    return ""

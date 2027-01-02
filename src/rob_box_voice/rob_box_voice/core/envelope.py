"""Громкость речи окнами по 40 мс — ``SpeechEnvelope.levels`` (ADR-0150 §5.5.4). Считают её озвучка и рация."""

from __future__ import annotations

from typing import Any, List

import numpy as np

FRAME_MS = 40


def envelope_levels(audio: Any, sample_rate: int, frame_ms: int = FRAME_MS) -> List[float]:
    """RMS 0..1 по окнам ``frame_ms`` (стерео - по первому каналу)."""
    samples = np.asarray(audio, dtype=np.float32)
    if samples.ndim > 1:
        samples = samples[:, 0]
    win = max(1, int(sample_rate * frame_ms / 1000))
    count = -(-samples.size // win)
    padded = np.zeros(count * win, dtype=np.float32)
    padded[: samples.size] = samples
    rms = np.sqrt(np.mean(np.square(padded.reshape(count, win)), axis=1)) if count else []
    return [round(float(v), 4) for v in np.clip(rms, 0.0, 1.0)]


__all__ = ["FRAME_MS", "envelope_levels"]

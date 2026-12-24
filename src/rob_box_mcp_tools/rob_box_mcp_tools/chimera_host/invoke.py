"""Движок Химеры в образе voice-assistant: где лежит, годен ли и каким ключом рендерит (ADR-0175 §2.1, #5205, #5152).

Команды рендера собирают те, кто поёт и говорит (``engine.gen.choir_render``, ``tts_providers.chimera``). Нет бинаря,
не сошёлся SHA, нет словаря — честный отказ (:meth:`ChimeraHost.refusal`), не «спел».
"""

from __future__ import annotations

import os
from typing import Tuple

PINNED_SHA = "caf270abf893bdc63f6342059d4468f754edf5c6"  # jamesondh/chimera-vocal-synth, проба #5014
TIMBRES: Tuple[str, ...] = ("male", "female", "child")
BINARY_NAME = "chimera"
DATA_DIR = "data"  # public/data закреплённого SHA: cmudict и лексикон, без них CLI не стартует
HOST_DIR = "/opt/chimera"

#: Ключ быстрого рендера: голос на слух тот же, счёта вчетверо меньше. Движок знает его из заплаты, которую
#: накладывает стадия ``chimera`` образа (``ENGINE_PATCH_COMMIT`` в docker/sound/voice_assistant/Dockerfile).
#: Замер 24.12.2026 на Sound Pi: хор «Нирваны», 71 с звука — 86,9 → 21,6 с, разница с полным рендером на 35 дБ тише
#: песни; реплика 3,7 с — 2,4 → 0,6 с, разница на 34 дБ тише речи.
FAST = "--fast"


class ChimeraHost:
    """Проверяет пин и называет бинарь. Сам процесс не запускает: это делает владелец звука."""

    def __init__(self, directory: str = HOST_DIR) -> None:
        self.directory = directory

    def binary_path(self) -> str:
        return os.path.join(self.directory, BINARY_NAME)

    def refusal(self) -> str:
        """Почему рендерить нельзя. Пустая строка — можно."""
        if not os.path.isfile(self.binary_path()):
            return "missing_binary"
        if _read_pin(os.path.join(self.directory, "SOURCE_SHA")) != PINNED_SHA:
            return "sha_mismatch"
        if not os.path.isfile(os.path.join(self.directory, DATA_DIR, "cmudict.txt.gz")):
            return "missing_data"
        return ""


def _read_pin(path: str) -> str:
    try:
        with open(path, encoding="utf-8") as pin:
            return pin.read().strip()
    except OSError:
        return ""


__all__ = ["DATA_DIR", "FAST", "PINNED_SHA", "TIMBRES", "ChimeraHost"]

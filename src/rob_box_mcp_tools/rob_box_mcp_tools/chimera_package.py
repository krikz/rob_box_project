"""Крики зверей Химеры с диска (ADR-0175 §2.1).

Без ROS и без ``rob_box_music``: этот модуль берут тул, нода звука и генератор каталога, поэтому он лежит в корне
пакета, а не в ``tools`` - импорт ``tools`` тянет и то и другое.
"""

from __future__ import annotations

import hashlib
import json
import os
import random
import wave
from typing import Callable, List, Mapping, NamedTuple, Optional, Sequence, Tuple

PACKAGE_DIR = "/ws/sound_pack/chimera"  # копия в образе, деплой перекрывает тем же путём (compose :ro)
PROFILE_NAME = "profile.json"
RATE_HZ = 16000  # моно PCM16, как играет нода звука
CHANNELS = 1
SAMPLE_WIDTH = 2


class Cry(NamedTuple):
    """Один крик: чей, как называется, файл и начала слов, которыми просят именно его («шип» - «пошипи»)."""

    creature: str
    name: str
    file: str
    words: Tuple[str, ...] = ()


def package_dir() -> str:
    """Каталог криков. Переменная перекрывает дефолт, чтобы тест не писал в /ws."""
    return os.environ.get("CHIMERA_PACKAGE_DIR", PACKAGE_DIR)


def read_cries(directory: Optional[str] = None) -> Tuple[Cry, ...]:
    """Крики, у которых файл на месте, sha256 совпал и заголовок - моно 16 кГц PCM16. Чужой и битый файл не объявляется;
    каталога нет - пусто."""
    root = directory if directory is not None else package_dir()
    try:
        with open(os.path.join(root, PROFILE_NAME), encoding="utf-8") as handle:
            body = json.load(handle)
    except (OSError, ValueError):
        return ()
    rows = body.get("calls") if isinstance(body, dict) else None
    return tuple(cry for cry in (_one(root, row) for row in rows or ()) if cry is not None)


def creatures(directory: Optional[str] = None) -> Tuple[str, ...]:
    """Звери, которых есть чем изобразить, - в порядке поставки."""
    return tuple(dict.fromkeys(cry.creature for cry in read_cries(directory)))


def verified_clip(directory: str, filename: str) -> bool:
    """Файл объявлен поставкой и прошёл ту же сверку. Чужой WAV рядом в звук не попадает."""
    return any(cry.file == filename for cry in read_cries(directory))


def pick_cry(cries: Sequence[Cry], creature: str, text: str, last: str,
             choose: Callable[[List[Cry]], Cry] = random.choice) -> Optional[Cry]:
    """Крик зверя по словам человека: «пошипи крокодилом» - шипение. Слова крик не называют - любой, но не ``last``,
    который звучал в прошлый раз. Зверя нет - ``None``."""
    own = [cry for cry in cries if cry.creature == creature]
    said = text.lower().replace("ё", "е").split()
    asked = [cry for cry in own if any(stem in word for stem in cry.words for word in said)]
    fresh = [cry for cry in asked or own if cry.name != last]
    return choose(fresh or asked or own) if own else None


def _one(root: str, row: object) -> Optional[Cry]:
    if not isinstance(row, Mapping):
        return None
    creature, name, filename = str(row.get("creature") or ""), str(row.get("call") or ""), str(row.get("file") or "")
    if not creature or not name or not filename or os.path.basename(filename) != filename:
        return None
    path = os.path.join(root, filename)
    if not _hash_matches(path, str(row.get("sha256") or "")) or not _wav_ok(path):
        return None
    return Cry(creature, name, filename, tuple(row.get("words") or ()))


def _hash_matches(path: str, expect: str) -> bool:
    try:
        with open(path, "rb") as handle:
            return hashlib.sha256(handle.read()).hexdigest() == expect
    except OSError:
        return False


def _wav_ok(path: str) -> bool:
    try:
        with wave.open(path) as handle:
            return (
                handle.getnchannels() == CHANNELS
                and handle.getframerate() == RATE_HZ
                and handle.getsampwidth() == SAMPLE_WIDTH
                and handle.getnframes() > 0
            )
    except (OSError, wave.Error, EOFError):
        return False


__all__ = ["Cry", "PACKAGE_DIR", "PROFILE_NAME", "creatures", "package_dir", "pick_cry", "read_cries", "verified_clip"]

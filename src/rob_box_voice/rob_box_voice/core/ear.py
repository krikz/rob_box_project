"""Ухо робота без ROS: последние секунды сырых микрофонов - в угол и громкость (#7608).

Считает :mod:`rob_box_voice.core.sound_direction`, звук приносит тема ``/audio/raw`` (``core/raw_microphones.py``), узел -
``ear_node``. Наружу уходят только числа (``rob_box_nav_common.heard_status``).

Шум самого робота - лидар в ладони от микрофонов, вентиляторы - он узнаёт сам, без тишины по расписанию: среднее по самым
тихим отрезкам последних дней. Тихо бывает хотя бы ночью. Пока себя не узнал, ровные звуки не ищет; отрывистые слышит и так.
"""

from __future__ import annotations

import threading
from pathlib import Path
from typing import Callable, List, NamedTuple, Optional

import numpy as np

from rob_box_nav_common.heard_status import HeardStatus
from rob_box_voice.core import sound_direction
from rob_box_voice.core.sound_direction import RATE, OwnNoise

#: Сколько последних секунд слушаем за раз.
SECONDS = 4.0
MICROPHONES = 4
#: В сообщении темы после микрофонов идёт опорный канал - то, что играет сам робот.
CHANNELS = MICROPHONES + 1
#: Штамп ушёл от ожидаемого дальше этого, с, - кусок потерялся: отрезок начинаем заново.
GAP_S = 0.1
#: Опорный канал громче этого (среднее квадратичное, отсчёты int16) - робот говорит или играет: такой отрезок не считаем.
PLAYING = 32.0

#: Столько самых тихих отрезков помним, со стольких уже знаем себя, и столько держим каждый: за неделю вентилятор
#: стареет, а комната меняется.
KEEP_QUIET = 8
NEED_QUIET = 3
QUIET_LASTS_S = 7 * 86400.0
#: Книгу на диск - не чаще, с: первые часы она меняется всё время.
SAVE_EVERY_S = 600.0


class Quiet(NamedTuple):
    """Один тихий отрезок."""

    level_dba: float
    at: float
    noise: OwnNoise


class QuietBook:
    """Шум самого робота: самые тихие отрезки последних дней. ``path`` - где переждать перезапуск; ``None`` - нигде."""

    def __init__(self, path: Optional[Path] = None, log: Callable[[str], None] = print) -> None:
        self._path = path
        self._log = log
        self._saved_at = -float("inf")
        self._quiet: List[Quiet] = self._load()

    def own(self) -> Optional[OwnNoise]:
        """Шум робота; ещё не узнан - ``None``."""
        if len(self._quiet) < NEED_QUIET:
            return None
        return OwnNoise(
            power=np.mean([quiet.noise.power for quiet in self._quiet], axis=0),
            pairs=np.mean([quiet.noise.pairs for quiet in self._quiet], axis=0),
        )

    def add(self, clip: np.ndarray, level_dba: float, now: float) -> None:
        """Отрезок без речи робота: тише прочих - запомнить вместо самого громкого."""
        fresh = [quiet for quiet in self._quiet if now - quiet.at < QUIET_LASTS_S]
        if len(fresh) >= KEEP_QUIET and level_dba >= max(quiet.level_dba for quiet in fresh):
            return
        fresh.append(Quiet(level_dba, now, sound_direction.own_noise(clip)))
        known = len(self._quiet) >= NEED_QUIET
        self._quiet = sorted(fresh, key=lambda quiet: quiet.level_dba)[:KEEP_QUIET]
        learned = not known and len(self._quiet) >= NEED_QUIET
        if learned:
            self._log(f"👂 свой шум узнал: {self._quiet[0].level_dba:.0f} дБА от полной шкалы")
        if learned or now - self._saved_at >= SAVE_EVERY_S:
            self._saved_at = now
            self._save()

    def _save(self) -> None:
        if self._path is None:
            return
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            fresh = self._path.with_suffix(".new.npz")
            np.savez(
                fresh,
                level=[quiet.level_dba for quiet in self._quiet],
                at=[quiet.at for quiet in self._quiet],
                power=[quiet.noise.power for quiet in self._quiet],
                pairs=[quiet.noise.pairs for quiet in self._quiet],
            )
            fresh.replace(self._path)
        except OSError as error:
            self._log(f"👂 свой шум не записан: {error}")

    def _load(self) -> List[Quiet]:
        if self._path is None or not self._path.exists():
            return []
        try:
            with np.load(self._path) as book:
                rows = zip(book["level"], book["at"], book["power"], book["pairs"])
                return [Quiet(float(level), float(at), OwnNoise(power, pairs)) for level, at, power, pairs in rows]
        except (OSError, KeyError, ValueError) as error:
            self._log(f"👂 свой шум не прочитан, узнаю заново: {error}")
            return []


class Ear:
    """Последние секунды микрофонов и что в них слышно. Куски приносит одна нить, спрашивает другая."""

    def __init__(self, book: QuietBook) -> None:
        self._book = book
        self._lock = threading.Lock()
        self._ring = np.zeros((int(SECONDS * RATE), CHANNELS), np.int16)
        self._filled = 0
        self._ended: Optional[float] = None

    def take(self, began: float, data: bytes) -> None:
        """Кусок темы ``/audio/raw``, первый отсчёт которого пришёлся на ``began``."""
        frames = np.frombuffer(data, np.int16).reshape(-1, CHANNELS)[-len(self._ring) :]
        with self._lock:
            if self._ended is None or abs(began - self._ended) > GAP_S:
                self._filled = 0
            self._ring = np.concatenate([self._ring[len(frames) :], frames])
            self._filled = min(self._filled + len(frames), len(self._ring))
            self._ended = began + len(frames) / RATE

    def listen(self) -> Optional[HeardStatus]:
        """Что слышно в последнем отрезке; его ещё нет целиком или звучал сам робот - ``None``."""
        with self._lock:
            if self._filled < len(self._ring) or self._ended is None:
                return None
            clip, ended = self._ring, self._ended
            self._filled = 0  # следующий отрезок - из новых отсчётов
        if np.sqrt(np.square(clip[:, MICROPHONES].astype(np.float32)).mean()) > PLAYING:
            return None
        microphones = clip[:, :MICROPHONES]
        own = self._book.own()
        heard = sound_direction.heard(microphones, own)
        self._book.add(microphones, heard.level_dba, ended)
        return HeardStatus(ended, SECONDS, heard.level_dba, own is not None, tuple(heard.angles.tolist()))

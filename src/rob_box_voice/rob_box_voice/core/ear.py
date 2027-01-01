"""Ухо робота без ROS: последние секунды сырых микрофонов - в угол, громкость и имена звуков (#7608).

Угол считает :mod:`rob_box_voice.core.sound_direction`, имена даёт :mod:`rob_box_voice.core.sound_tags`, звук приносит
тема ``/audio/raw`` (``core/raw_microphones.py``), узел - ``ear_node``. Самого звука наружу не уходит: только числа и
имена (``rob_box_nav_common.heard_status``, ``sound_event``).

Датчик дыма с севшей батарейкой пищит раз в полминуты - его узнаёт :mod:`rob_box_voice.core.chirp`, по ровным промежуткам.

Шум самого робота - лидар в ладони от микрофонов, вентиляторы - он узнаёт сам, без тишины по расписанию: среднее по самым
тихим отрезкам последних дней. Тихо бывает хотя бы ночью. Пока себя не узнал, ровные звуки не ищет; отрывистые слышит и так.
"""

from __future__ import annotations

import math
import threading
from pathlib import Path
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Set, Tuple

import numpy as np

from rob_box_nav_common.heard_status import HeardStatus
from rob_box_nav_common.sound_event import SoundEvent
from rob_box_voice.core import chirp, sound_clean, sound_direction
from rob_box_voice.core.sound_direction import RATE, OwnNoise

#: Сколько секунд слушаем за раз: ради угла и ради имени. Отрезки ради угла идут встык: датчик с севшей батарейкой пищит раз в
#: сорок секунд, и попади писк в просвет между ними - попадал бы туда каждый раз. Спрашивают нас раз в секунду, поэтому помним
#: чуть больше отрезка.
SECONDS = 5.0
SPARE_S = 1.5
NAMED_S = 3.0
#: Короче этого - не фраза, а стук или кашель, с.
VOICE_S = 0.5
MICROPHONES = 4
#: В сообщении темы после микрофонов идёт опорный канал - то, что играет сам робот.
CHANNELS = MICROPHONES + 1
#: Штамп ушёл от ожидаемого дальше этого, с, - кусок потерялся: отрезок начинаем заново.
GAP_S = 0.1
#: Опорный канал громче этого (среднее квадратичное, отсчёты int16) - робот говорит или играет: такой отрезок не считаем.
PLAYING = 32.0
#: Эти звуки ждать не могут: о них - сразу. Звук тянется - ещё раз, но не чаще, с.
URGENT = ("glass", "cry", "siren", "alarm", "water", "knock")
REPEAT_S = 30.0

#: Столько самых тихих отрезков помним, со стольких уже знаем себя, и столько держим каждый: за неделю вентилятор
#: стареет, а комната меняется.
KEEP_QUIET = 8
NEED_QUIET = 3
QUIET_LASTS_S = 7 * 86400.0
#: Книгу на диск - не чаще, с: первые часы она меняется всё время.
SAVE_EVERY_S = 600.0
#: Что тише собственного шума больше, чем на столько, дБ, не различаем: свой шум и сам гуляет на децибел.
BELOW_OWN_DB = 6.0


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
            each=np.mean([quiet.noise.each for quiet in self._quiet], axis=0),
            pairs=np.mean([quiet.noise.pairs for quiet in self._quiet], axis=0),
        )

    def own_dba(self) -> Optional[float]:
        """Громкость самого робота; ещё не узнана - ``None``."""
        if len(self._quiet) < NEED_QUIET:
            return None
        return 10.0 * math.log10(np.mean([10.0 ** (quiet.level_dba / 10.0) for quiet in self._quiet]))

    def around(self, level_dba: float) -> float:
        """Громкость вокруг - без шума самого робота: лидар у микрофонов громче тихой комнаты. Себя не узнал - как есть."""
        own_dba = self.own_dba()
        if own_dba is None:
            return level_dba
        own = 10.0 ** (own_dba / 10.0)
        rest = max(10.0 ** (level_dba / 10.0) - own, own * 10.0 ** (-BELOW_OWN_DB / 10.0))
        return 10.0 * math.log10(rest)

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
                each=[quiet.noise.each for quiet in self._quiet],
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
                rows = zip(book["level"], book["at"], book["each"], book["pairs"])
                return [Quiet(float(level), float(at), OwnNoise(each, pairs)) for level, at, each, pairs in rows]
        except (OSError, KeyError, ValueError) as error:
            self._log(f"👂 свой шум не прочитан, узнаю заново: {error}")
            return []


class Ear:
    """Последние секунды микрофонов: откуда и насколько громко (:meth:`listen`), что именно (:meth:`name`) и кто говорил (:meth:`voice`).

    ``tags`` - имена звуков по отрезку одного микрофона (``SoundTags``); модели на плате нет - ``None``. Куски приносит
    одна нить, спрашивает другая.
    """

    def __init__(self, book: QuietBook, tags: Optional[Callable[[np.ndarray], List[Any]]] = None) -> None:
        self._book = book
        self._tags = tags
        self._lock = threading.Lock()
        self._ring = np.zeros((int((SECONDS + SPARE_S) * RATE), CHANNELS), np.int16)
        self._filled = 0
        self._ended = 0.0
        #: До какого мига отрезок уже отвечен.
        self._answered = 0.0
        #: Что звучало с прошлого ответа и о чём когда сказано сразу.
        self._named: Set[str] = set()
        self._told: Dict[str, float] = {}
        self._metronome = chirp.Metronome()

    def take(self, began: float, data: bytes) -> None:
        """Кусок темы ``/audio/raw``, первый отсчёт которого пришёлся на ``began``."""
        frames = np.frombuffer(data, np.int16).reshape(-1, CHANNELS)[-len(self._ring) :]
        with self._lock:
            if abs(began - self._ended) > GAP_S:
                self._filled = 0
            self._ring = np.concatenate([self._ring[len(frames) :], frames])
            self._filled = min(self._filled + len(frames), len(self._ring))
            self._ended = began + len(frames) / RATE

    def name(self) -> List[SoundEvent]:
        """Раз в секунду: что звучит. Имена копятся до следующего :meth:`listen`, а что ждать не может - в ответе."""
        clip, ended = self._clip(NAMED_S)
        if self._tags is None or clip is None:
            return []
        sounds = self._tags(sound_clean.clean(clip[:, :MICROPHONES], self._book.own()))
        self._named.update(sound.name for sound in sounds)
        news = [one for one in sounds if one.name in URGENT and ended - self._told.get(one.name, 0.0) >= REPEAT_S]
        self._told.update((one.name, ended) for one in news)
        return [SoundEvent(ended, one.name, one.sure) for one in news]

    def listen(self) -> Optional[HeardStatus]:
        """Что слышно в следующем отрезке: он начинается там, где кончился прошлый, а отстали - берём последний. Его ещё нет
        целиком или в нём звучал сам робот - ``None``."""
        clip, ended = self._clip(SECONDS, self._answered + SECONDS)
        if clip is None:
            return None
        self._answered = ended
        microphones = clip[:, :MICROPHONES]
        if self._metronome.hear(chirp.beeps(microphones, ended - SECONDS)):
            self._named.add(chirp.NAME)
        named, self._named = tuple(sorted(self._named)), set()
        own = self._book.own()
        heard = sound_direction.heard(microphones, own)
        around, own_dba = self._book.around(heard.level_dba), self._book.own_dba()
        self._book.add(microphones, heard.level_dba, ended)
        return HeardStatus(ended, SECONDS, around, own is not None, tuple(heard.angles.tolist()), named, own_dba)

    def voice(self, began: float, ended: float) -> Optional[HeardStatus]:
        """С какой стороны говорили от ``began`` до ``ended``; от длинной речи - конец. Слишком коротко или говорил сам робот - ``None``."""
        ended = min(ended, self._ended)
        seconds = min(ended - began, SECONDS)
        if seconds < VOICE_S:
            return None
        clip, ended = self._clip(seconds, ended)
        if clip is None:
            return None
        own = self._book.own()
        heard = sound_direction.heard(clip[:, :MICROPHONES], own)
        return HeardStatus(
            ended, seconds, self._book.around(heard.level_dba), own is not None, tuple(heard.angles.tolist())
        )

    def _clip(self, seconds: float, until: float = -math.inf) -> Tuple[Optional[np.ndarray], float]:
        """Отрезок, который кончается в ``until``, и его конец; такого уже не помним - последний. Отрезка ещё нет или в нём звучал сам
        робот - ``None``."""
        size = int(seconds * RATE)
        with self._lock:
            late = (self._ended - until) * RATE
            back = round(late) if late <= self._filled - size else 0
            end = len(self._ring) - back
            clip, ended = (
                self._ring[end - size : end] if back >= 0 and self._filled >= size else None
            ), self._ended - back / RATE
        if clip is None or np.sqrt(np.square(clip[:, MICROPHONES].astype(np.float32)).mean()) > PLAYING:
            return None, ended
        return clip, ended

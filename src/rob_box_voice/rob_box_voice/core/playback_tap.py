"""Запись того, что робот играет в динамик: опорный канал воспроизведения ReSpeaker - в WAV по флажку.

Зачем. Ролики со стенда HIL шли без звука (``docs/runbooks/hil-video.md``), а взять звук робота со стороны было
неоткуда: речь идёт в динамик мимо ``scsynth`` (``tts_node`` играет через ``sounddevice`` в ``dmix_respeaker``, а
``jackd`` - второй клиент того же dmix), кэша синтеза у узла нет. ReSpeaker с шестиканальной прошивкой отдаёт в захвате
шестым каналом «merged playback» - ровно то, что ушло в динамик: речь, звуки и музыку одной дорожкой 16 кГц.
``audio_node`` этот канал читает вместе с микрофонами и выбрасывает. Здесь он пишется в файл - только пока стоит флажок.

Как пользоваться (на роботе каталог ``/data`` - это ``docker/sound/data/voice`` на Sound Pi)::

    mkdir -p /data/playback_tap && echo route_eV1 > /data/playback_tap/arm    # запись началась
    rm /data/playback_tap/arm                                                 # запись закрыта

Файлы: ``<имя>_<время UTC>.wav`` (моно, 16 бит) и рядом ``.json`` - когда прозвучал первый отсчёт (``started_unix``,
часы робота), сколько записано и сколько кусков потеряно. По ``started_unix`` дорожка совмещается с видео.
Микрофоны сюда не попадают: пишется только опорный канал воспроизведения.

Колбэк PortAudio диск не трогает: :meth:`PlaybackTap.feed` кладёт байты канала в очередь, пишет поток-писатель.
Очередь полна (диск встал) - кусок теряется и считается, захват речи не ждёт. Запись длиннее ``max_seconds``
закрывается сама и снимает флажок.
"""

from __future__ import annotations

import json
import os
import queue
import re
import threading
import time
import wave
from datetime import datetime, timezone
from typing import Any, Callable, Optional

#: Каталог флажка и записей в контейнере (том ``/data`` голосового стека).
DEFAULT_DIR = "/data/playback_tap"
#: Имя файла-флажка в каталоге; содержимое - имя записи.
ARM_FILE = "arm"
#: Индекс опорного канала воспроизведения в захвате шестиканальной прошивки ReSpeaker (каналы прошивки 1-6: обработанный
#: голос, четыре сырых микрофона, «merged playback»).
REFERENCE_CHANNEL = 5
#: Предел одной записи, с: забытый флажок не заполнит диск (16 кГц × 16 бит = 1,9 МБ в минуту).
MAX_SECONDS = 1800.0
#: Как часто писатель смотрит на флажок, с.
POLL_S = 0.5
#: Сколько кусков захвата держит очередь (при 4096 кадрах на кусок - около минуты звука).
QUEUE_CHUNKS = 256
#: Имя записи без флажка-имени и допустимые знаки имени.
DEFAULT_NAME = "tap"
_NAME = re.compile(r"[A-Za-z0-9_-]{1,48}")

LOG_MARK = "🎙️ [playback-tap]"


class _NoTap:
    """Писателя нет (каталог не задан или захват без опорного канала): кадры и остановка - пустые действия."""

    def feed(self, frames: Any) -> None:
        return None

    def stop(self) -> None:
        return None


#: Один на всех: узел захвата зовёт его, когда запись выключена.
NO_TAP = _NoTap()


def tap_for(directory: Any, channels: Any, sample_rate: Any, log: Callable[[str], Any] = print) -> Any:
    """Писатель для узла захвата, уже запущенный: каталог задан строкой, а захват идёт с опорным каналом (шесть
    каналов прошивки ReSpeaker). Иначе - :data:`NO_TAP`: одноканальный захват, пустой каталог, параметры не числа."""
    try:
        count, rate = int(channels or 0), int(sample_rate or 0)
    except (TypeError, ValueError):
        return NO_TAP
    if not isinstance(directory, str) or not directory or count <= REFERENCE_CHANNEL or rate <= 0:
        return NO_TAP
    tap = PlaybackTap(directory, rate, log=log)
    tap.start()
    return tap


def record_name(raw: str) -> str:
    """Имя записи из содержимого флажка: первая строка, только латиница, цифры, ``_`` и ``-``; иначе ``tap``."""
    first = (raw or "").strip().splitlines()[0].strip() if (raw or "").strip() else ""
    return first if _NAME.fullmatch(first) else DEFAULT_NAME


class PlaybackTap:
    """Пишет опорный канал воспроизведения в WAV, пока в каталоге лежит флажок :data:`ARM_FILE`."""

    def __init__(self, directory: str, sample_rate: int = 16000, channel: int = REFERENCE_CHANNEL,
                 max_seconds: float = MAX_SECONDS, log: Callable[[str], Any] = print,
                 clock: Callable[[], float] = time.time, poll_s: float = POLL_S) -> None:
        self.directory = directory
        self.sample_rate = int(sample_rate)
        self.channel = int(channel)
        self.max_frames = int(max_seconds * self.sample_rate)
        self._log = log
        self._clock = clock
        self._poll_s = poll_s
        self._queue: "queue.Queue[tuple]" = queue.Queue(maxsize=QUEUE_CHUNKS)
        self._recording = False
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._wave: Optional[wave.Wave_write] = None
        self._path = ""
        self._frames = 0
        self._dropped = 0
        self._started_unix: Optional[float] = None

    # --- сторона захвата -----------------------------------------------------------------------------------------

    def feed(self, frames: Any) -> None:
        """Кадры захвата (отсчёты × каналы, int16) из колбэка PortAudio. Без записи на диск: байты опорного канала
        уходят в очередь писателю. Флажка нет - ничего не делает."""
        if not self._recording:
            return
        if getattr(frames, "ndim", 0) != 2 or frames.shape[1] <= self.channel:
            return
        try:
            self._queue.put_nowait((self._clock(), frames[:, self.channel].tobytes()))
        except queue.Full:
            self._dropped += 1

    # --- сторона писателя ----------------------------------------------------------------------------------------

    def start(self) -> None:
        """Запустить поток-писатель (демон): он смотрит на флажок и пишет очередь."""
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="playback_tap", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        """Остановить писателя и закрыть запись, если она шла (остановка узла)."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None
        self._close("узел остановлен")

    def poll(self) -> None:
        """Один шаг писателя: открыть запись по флажку, дописать очередь, закрыть по снятому флажку или пределу."""
        armed = self._armed_name()
        if armed is not None and self._wave is None:
            self._open(armed)
        self._drain()
        if self._wave is not None and armed is None:
            self._close("флажок снят")
        elif self._wave is not None and self._frames >= self.max_frames:
            self._disarm()
            self._close(f"предел {self.max_frames / self.sample_rate:.0f} с, флажок снят")

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.poll()
            except OSError as error:  # диск, права: запись не важнее захвата речи - закрываем и ждём новый флажок
                self._log(f"{LOG_MARK} ошибка записи: {error}")
                self._abort()
            self._stop.wait(self._poll_s)

    def _armed_name(self) -> Optional[str]:
        """Имя записи, если флажок стоит; иначе ``None``."""
        try:
            with open(os.path.join(self.directory, ARM_FILE), "r", encoding="utf-8", errors="replace") as flag:
                return record_name(flag.read(200))
        except OSError:
            return None

    def _open(self, name: str) -> None:
        stamp = datetime.fromtimestamp(self._clock(), timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self._path = os.path.join(self.directory, f"{name}_{stamp}.wav")
        self._wave = wave.open(self._path, "wb")
        self._wave.setnchannels(1)
        self._wave.setsampwidth(2)
        self._wave.setframerate(self.sample_rate)
        self._frames, self._dropped, self._started_unix = 0, 0, None
        while not self._queue.empty():  # куски прошлой записи, если писатель их не успел забрать
            self._queue.get_nowait()
        self._recording = True
        self._log(f"{LOG_MARK} запись начата: {self._path} (канал {self.channel}, {self.sample_rate} Гц)")

    def _drain(self) -> None:
        while self._wave is not None and self._frames < self.max_frames:
            try:
                fed_at, data = self._queue.get_nowait()
            except queue.Empty:
                return
            frames = len(data) // 2
            if self._started_unix is None:  # колбэк отдаёт кусок, когда он уже записан: первый отсчёт раньше на кусок
                self._started_unix = fed_at - frames / self.sample_rate
            self._wave.writeframes(data)  # заголовок правится на каждом куске: файл цел и при убитом контейнере
            self._frames += frames

    def _close(self, why: str) -> None:
        if self._wave is None:
            return
        self._recording = False
        self._drain()
        self._wave.close()
        self._wave = None
        seconds = self._frames / self.sample_rate
        report = {"file": os.path.basename(self._path), "started_unix": self._started_unix,
                  "sample_rate": self.sample_rate, "channel": self.channel, "frames": self._frames,
                  "seconds": round(seconds, 3), "dropped_chunks": self._dropped, "closed": why}
        with open(self._path[:-4] + ".json", "w", encoding="utf-8") as sidecar:
            json.dump(report, sidecar, ensure_ascii=False)
        self._log(f"{LOG_MARK} запись закрыта: {self._path}, {seconds:.1f} с, потеряно кусков {self._dropped} ({why})")

    def _abort(self) -> None:
        """Ошибка диска посреди записи: бросить файл как есть и снять флажок, чтобы не открывать его по кругу."""
        self._recording = False
        try:
            if self._wave is not None:
                self._wave.close()
        except OSError:
            pass
        self._wave = None
        self._disarm()

    def _disarm(self) -> None:
        try:
            os.remove(os.path.join(self.directory, ARM_FILE))
        except OSError:
            pass

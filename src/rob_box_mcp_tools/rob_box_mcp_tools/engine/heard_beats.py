"""Когда слышна доля играющей музыки — для того, кто под неё кивает (#3780).

Снимок плеера говорил, когда трек встал на клок (``started_at``), а звук выходит позже и не ровно на ``Clock.latency``:
лицо кивало мимо доли, у каждого темпа на свою величину. Здесь — момент, когда доля **слышна**:

* у трека движка сетка ровная: ``beat_at`` — первая доля, дальше по ``bpm``;
* у записи ``beat_at`` — начало файла, ``beats_ms`` — её доли от начала (:func:`gen.beats.beats_of`): темп записи никто
  не знает, и он плывёт; ``pass_s`` — через сколько секунд файл пойдёт сначала, если следующий трек не готов. Файл
  слушаем в фоне: из очереди — заранее, поставленный сразу — когда он уже зазвучал, чтобы не мешать старту.
"""

import logging
import threading
from typing import Any, Callable, Dict, Mapping, Optional, Tuple

from .gen.beats import beats_of
from .renardo_adapter import audio_files

_LOG = logging.getLogger(__name__)

#: На столько раньше расчётной доли (``plan.sync.beat_heard_at``) звук слышен в метре от робота: scsynth вычитает из
#: времени ноты задержку, которую объявил JACK (192 мс), а выходит звук раньше. Замер 29.12.2026: двадцать щелчков
#: scsynth в известные моменты, микрофон напротив робота — 22,7 ± 0,1 мс. Голос слышен раньше своего ``at`` на столько
#: же (24 мс), поэтому рэпу под бит поправка не нужна: она только для лица.
EARLY_S = 0.023
#: Столько последних записей помним: сет ходит между двумя деками, трек повторяют.
KEPT = 8


def _start_thread(fn: Callable[[], None]) -> None:
    threading.Thread(target=fn, name="rbx-heard-beats", daemon=True).start()


class HeardBeats:
    """Доли треков, которые встают на деку. ``ready`` — играющая запись дослушана: пора обновить снимок."""

    def __init__(self, ready: Callable[[], None], *, listen: Callable[[str], Tuple[int, ...]] = beats_of,
                 spawn: Callable[[Callable[[], None]], None] = _start_thread, logger: Any = None) -> None:
        self._ready, self._listen, self._spawn, self._log = ready, listen, spawn, logger or _LOG
        self._lock = threading.Lock()
        self._playing: Optional[str] = None              # чей снимок спрашивали последним
        self._files: Dict[str, str] = {}
        self._beats: Dict[str, Tuple[int, ...]] = {}

    def coming(self, program: Any) -> None:
        """Программа поставлена на деку или в очередь: у записи запоминаем файл, трек движка слушать незачем."""
        for path in audio_files(program)[:1]:
            with self._lock:
                self._files[program.track_id] = path
                while len(self._files) > KEPT:
                    self._files.pop(next(iter(self._files)))

    def hear(self, track_id: str) -> None:
        """Послушать запись трека, если её ещё не слушали."""
        with self._lock:
            path = self._files.get(track_id)
            if path is None or path in self._beats:
                return
            self._beats[path] = ()                       # второй раз тот же файл не слушаем
            while len(self._beats) > KEPT:
                self._beats.pop(next(iter(self._beats)))
        self._spawn(lambda: self._hear(track_id, path))

    def _hear(self, track_id: str, path: str) -> None:
        try:
            beats = self._listen(path)
        except Exception as exc:  # noqa: BLE001 — кивок лица не роняет музыку
            self._log.warning(f"⚠️ [beats] {track_id} доли записи не посчитались: {type(exc).__name__}: {exc}")
            beats = ()
        with self._lock:
            self._beats[path] = beats
            playing = self._playing
        self._log.info(f"🥁 [beats] {track_id} долей в записи: {len(beats)}")
        if playing == track_id:
            self._ready()

    def facts(self, current: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
        """Поля снимка ``dj`` играющего трека; тишина или расчётной доли нет — пусто."""
        current = current or {}
        with self._lock:
            self._playing = current.get("track_id")
            path = self._files.get(str(self._playing))
            beats = self._beats.get(path or "", ())
        at = current.get("beat_at")
        if at is None:
            return {}
        if path is None:
            return {"beat_at": round(at - EARLY_S, 3)}
        if not beats:
            return {}
        pass_s = float(current["form_beats"]) * 60.0 / float(current["bpm"])
        return {"beat_at": round(at - EARLY_S, 3), "beats_ms": list(beats), "pass_s": round(pass_s, 3)}


__all__ = ["EARLY_S", "KEPT", "HeardBeats"]

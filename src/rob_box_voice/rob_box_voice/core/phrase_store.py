"""phrase_store - реплика, которую робот уже говорил, звучит с диска: сразу, без сети и своим голосом.

Журнал робота, 18-27.12.2026: 543 реплики из 1268 (43 %) повторяют прежние слово в слово - «Включаю музыку.»,
«Поехали!», приветствия. Каждая ждала MiniMax около секунды. А когда висел туннель роутера площадки (#7011), её
говорил Yandex: на такие минуты пришёлся 41 отказ MiniMax из 45.

Хранится звук MiniMax, прозвучавший целиком: файл WAV в ``TTS_CACHE_DIR`` (на роботе ``/cache/tts``, папка на карте
Sound Pi). Имя файла - отпечаток текста и настроек голоса (:func:`fingerprint`): сменили голос, скорость или модель -
это другая реплика. Лежит не больше :data:`MAX_PHRASES`, дольше всех не звучавшие уходят первыми. Стирать можно в
любой момент: стёртая реплика синтезируется заново.

Не хранятся реплики длиннее :data:`MAX_CHARS` (они почти не повторяются), рэп с тактом и речь в шлем.

Функции модуля, а не методы узла: ``TTSNode`` не растёт (class_budget, ADR-0145).
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import os
import threading
import wave
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from . import cries
from .tts_stream import PcmStream
from .voice_owner import minimax_voice

#: Сколько реплик хранить. Реплика в две секунды - 64 КБ, тысяча - десятки мегабайт из 164 ГБ, свободных на карте.
MAX_PHRASES = 1000
#: Реплики длиннее не храним: из 543 повторов за те же девять суток длиннее 120 знаков было шесть.
MAX_CHARS = 120
#: Настройки синтеза, от которых звучание не зависит: частота записана в самом файле, упаковка - дело сети.
PACKING = ("sample_rate", "format")


def fingerprint(text: str, settings: Any) -> str:
    """Отпечаток реплики: текст и всё, что меняет её звучание (:data:`PACKING` не меняет).

    Поля - по одному: ``dataclasses.asdict`` копирует значения, а словари ``TTSSettings`` закрыты от записи
    (``MappingProxyType``), и копия с них не снимается."""
    said = {field.name: getattr(settings, field.name) for field in dataclasses.fields(settings)}
    said = {**{name: value for name, value in said.items() if name not in PACKING}, "text": text}
    return hashlib.sha256(json.dumps(said, sort_keys=True, default=dict).encode("utf-8")).hexdigest()[:32]


class PhraseStore:
    """Папка с готовыми репликами. Негодный файл (плату обесточили посреди записи) удаляется, как будто его не было."""

    def __init__(self, folder: Path, max_phrases: int = MAX_PHRASES) -> None:
        self._folder, self._max_phrases = folder, max_phrases

    def read(self, key: str) -> Optional[Tuple[np.ndarray, int]]:
        """Звук и частота реплики; нет такой - ``None``. Прочитанная считается свежей: уйдёт позже других."""
        path = self._folder / f"{key}.wav"
        try:
            with wave.open(str(path), "rb") as phrase:
                rate, frames = phrase.getframerate(), phrase.getnframes()
                samples = np.frombuffer(phrase.readframes(frames), dtype="<i2")
            if not frames or samples.size != frames:
                raise EOFError("файл короче, чем обещает заголовок")
            os.utime(path)
        except FileNotFoundError:
            return None
        except (EOFError, OSError, ValueError, wave.Error):
            path.unlink(missing_ok=True)
            return None
        return samples.astype(np.float32) / 32768.0, rate

    def write(self, key: str, audio: np.ndarray, rate: int) -> None:
        """Положить реплику. Файл появляется под своим именем целиком: читатель не увидит половины."""
        self._folder.mkdir(parents=True, exist_ok=True)
        draft = self._folder / f".{key}.{threading.get_ident()}"
        samples = np.clip(np.rint(np.asarray(audio, dtype=np.float32) * 32768.0), -32768, 32767).astype("<i2")
        with wave.open(str(draft), "wb") as phrase:
            phrase.setnchannels(1)
            phrase.setsampwidth(2)
            phrase.setframerate(int(rate))
            phrase.writeframes(samples.tobytes())
        os.replace(draft, self._folder / f"{key}.wav")
        phrases = sorted(self._folder.glob("*.wav"), key=lambda path: path.stat().st_mtime)
        for stale in phrases[: max(0, len(phrases) - self._max_phrases)]:
            stale.unlink(missing_ok=True)


def open_store() -> Optional[PhraseStore]:
    """Хранилище из ``TTS_CACHE_DIR``; папка не названа - ``None``, и всё синтезируется, как раньше."""
    folder = os.environ.get("TTS_CACHE_DIR", "")
    return PhraseStore(Path(folder)) if folder else None


def take(node: Any, chain: List[str], voice: Optional[str], language: Optional[str], text: str, sink: str,
         ctx: Dict[str, Any]) -> bool:
    """Реплика уже звучала этим голосом - взять её с диска (``ctx`` заполнен, синтез не нужен).

    Нет - ``False`` и отпечаток в ``ctx["phrase"]``: прозвучит целиком - её положит :func:`keep`. Спрашиваем до кэша
    «мёртвых» провайдеров: готовой реплике сеть не нужна. MiniMax не первый в цепочке - голос робота не его. Крик зверя
    посреди сказки готов всегда (:mod:`.cries`)."""
    if cries.take(node, voice, text, ctx):
        return True
    store = getattr(node, "_phrase_store", None)
    if store is None or chain[:1] != ["minimax"] or sink != "speaker" or ctx.get("beat_s") or len(text) > MAX_CHARS:
        return False
    applied, _refused = minimax_voice(node, voice)
    try:
        key = fingerprint(text, node._minimax_settings(applied, language))
        ready = store.read(key)
    except Exception as exc:  # noqa: BLE001 - хранилище не повод замолчать: реплика синтезируется, как без него
        node.get_logger().warning(f"⚠️ Готовая реплика не прочиталась: {type(exc).__name__}: {exc}")
        return False
    if ready is None:
        ctx["phrase"] = key
        return False
    ctx["audio_np"], ctx["sample_rate"] = ready
    ctx["used_provider"], ctx["used_voice"] = "minimax", applied
    node.get_logger().info(f"💾 Готовая реплика, {len(ready[0]) / ready[1]:.1f} с: без синтеза (voice={applied})")
    return True


def keep(node: Any, ctx: Dict[str, Any]) -> None:
    """Сохранить реплику, которой на диске не было, если её целиком сказал MiniMax. Не записалась - строка в журнале:
    реплика уже прозвучала, а в следующий раз синтезируется снова."""
    key, audio, rate = ctx.get("phrase"), ctx.get("audio_np"), ctx.get("sample_rate")
    if not key or audio is None or ctx.get("used_provider") != "minimax":
        return
    if isinstance(audio, PcmStream):
        if not audio.done or audio.error or audio.cancelled:
            return  # поток оборвался или реплику перебили: на диск попала бы половина фразы
        audio = audio.snapshot()
    try:
        node._phrase_store.write(key, audio, rate)
    except Exception as exc:  # noqa: BLE001 - реплика уже прозвучала; за нами в узле ещё закрытие потока и span
        node.get_logger().warning(f"⚠️ Готовая реплика не записалась: {type(exc).__name__}: {exc}")

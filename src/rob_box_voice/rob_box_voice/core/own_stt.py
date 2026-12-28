"""Своё распознавание речи: GigaAM-v3 разбирает фразу на самой плате, без облака (#7419).

Экзамен 28.12.2026 - 180 записей замера #6702 (люди издалека и команды роботу, треть в шуме), ошибок по словам: Яндекс
12,8 %, GigaAM 9,3 %, Vosk 38,2 %. Фраза в 5 с занимает 0,6 с двух ядер Sound Pi, модель - 380 МБ памяти. Откуда числа и
как повторить - ``docs/dialog/own_stt.md``.

Робот отвечает по тексту облака, а своё распознавание слушает ту же фразу рядом с ним (:func:`beside`) и пишет в журнал,
что услышало: разницу считает ``scripts/dialog/own_stt_report.py``. Облако не ответило - фразу отдаёт оно
(:func:`adapter`), и ждать не приходится: текст к этому времени уже готов.
"""

from __future__ import annotations

import threading
import time
from collections import OrderedDict
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from typing import Any, Callable, Optional

import numpy as np

from rob_box_voice.core.utterance_id import compute_utterance_id

#: Имя в цепочке провайдеров (``stt_provider_chain``).
NAME = "gigaam"
#: Модель кладёт на плату ресурсный пак: ``gigaam-v3-ctc`` и ``gigaam-v3-ctc-tokens``.
FOLDER = Path("/models/gigaam-v3-ctc")
WEIGHTS, TOKENS = "model.int8.onnx", "tokens.txt"
RATE = 16000
#: Двух ядер из четырёх хватает: рядом опознание голоса, речь и музыка.
NUM_THREADS = 2
#: Сколько последних фраз помним: облако отказывает через секунды, а фраза уже разобрана.
KEEP = 4
#: Фраз в очереди больше - распознавание отстало от разговора: рядом с облаком такую пропускаем.
WAITING_MAX = 2


def _open(folder: Path = FOLDER) -> Any:
    """Модель в память, около двух секунд. Нет файла или пакета - исключение: слышит одно облако."""
    for name in (WEIGHTS, TOKENS):
        if not (folder / name).is_file():
            raise FileNotFoundError(f"нет файла {folder / name}")
    import sherpa_onnx  # noqa: PLC0415 - есть только в образе голоса

    return sherpa_onnx.OfflineRecognizer.from_nemo_ctc(
        model=str(folder / WEIGHTS), tokens=str(folder / TOKENS), num_threads=NUM_THREADS)


class OwnStt:
    """Распознаватель на плате: фразы по одной, в своём потоке; ту же фразу второй раз не считает."""

    def __init__(self, log: Any, open_model: Callable[[], Any] = _open) -> None:
        self._log = log
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="own-stt")
        self._heard: "OrderedDict[str, Future]" = OrderedDict()
        self._lock = threading.Lock()
        self._model: Future = self._pool.submit(open_model)
        self._model.add_done_callback(self._opened)

    def _opened(self, model: Future) -> None:
        trouble = model.exception()
        if trouble is None:
            self._log.info("👂 [own] своё распознавание готово: слушает рядом с облаком и подхватит, если оно замолчит")
        else:
            self._log.warning(f"👂 [own] своё распознавание не завелось: {type(trouble).__name__}: {trouble}")

    @property
    def broken(self) -> bool:
        """Модель не открылась: в цепочке провайдеров её нет."""
        return self._model.done() and self._model.exception() is not None

    def loaded(self) -> bool:
        """Дождаться модели: её загрузка в срок фразы не входит."""
        return self._model.exception() is None

    def hear(self, pcm: bytes, patient: bool = True) -> Optional[Future]:
        """Фраза в очередь; уже стоит или разобрана - та же запись. Без терпения при длинной очереди - ``None``."""
        key = compute_utterance_id(pcm)
        with self._lock:
            if key not in self._heard:
                waiting = sum(not phrase.done() for phrase in self._heard.values())
                if not patient and waiting >= WAITING_MAX:
                    return None
                self._heard[key] = self._pool.submit(self._listen, key, pcm)
                while len(self._heard) > KEEP:
                    self._heard.popitem(last=False)
            return self._heard[key]

    def text(self, pcm: bytes) -> str:
        """Слова фразы (PCM16 моно, 16 кГц); рядом с облаком её уже разобрали - сразу."""
        phrase = self.hear(pcm)
        assert phrase is not None  # с терпением место в очереди есть всегда
        return phrase.result()

    def _listen(self, key: str, pcm: bytes) -> str:
        began = time.monotonic()
        try:
            text = self._decode(pcm)
        except Exception as exc:  # noqa: BLE001 - рядом с облаком исключения никто не ждёт: видно его только в журнале
            self._log.warning(f"👂 [own] {key} не разобрал фразу: {type(exc).__name__}: {exc}")
            raise
        spent_ms = (time.monotonic() - began) * 1000
        self._log.info(f"👂 [own] {key} {text!r} | {len(pcm) / 2 / RATE:.2f} с звука за {spent_ms:.0f} мс")
        return text

    def _decode(self, pcm: bytes) -> str:
        wave = np.frombuffer(pcm[:len(pcm) - len(pcm) % 2], "<i2").astype(np.float32) / 32768.0
        if not len(wave):  # на пустом звуке модель падает
            return ""
        model = self._model.result()
        stream = model.create_stream()
        stream.accept_waveform(RATE, wave)
        model.decode_stream(stream)
        return stream.result.text.strip()


def start(node: Any) -> Optional[OwnStt]:
    """``stt_node``: завести распознаватель (параметр ``own_stt``). Модель грузится сама, узел её не ждёт."""
    node.declare_parameter("own_stt", False)
    return OwnStt(node.get_logger()) if node.get_parameter("own_stt").value is True else None


def beside(node: Any, pcm: bytes) -> None:
    """Фраза уходит в облако - её же слушает и своё распознавание. Его не ждут."""
    own = getattr(node, "_own_stt", None)
    if own is not None and not own.broken:
        own.hear(pcm, patient=False)


def adapter(node: Any, make: Callable[..., Any]) -> Any:
    """Провайдер цепочки (``make`` - адаптер узла) или ``None``, если распознавателя нет."""
    own = getattr(node, "_own_stt", None)
    return None if own is None or own.broken else make(NAME, own.text, own.loaded)


__all__ = ["NAME", "OwnStt", "adapter", "beside", "start"]

"""Своё распознавание речи: GigaAM-v3 разбирает фразу на самой плате, без облака (#7419).

Экзамен 28.12.2026 - 180 записей замера #6702 (люди издалека и команды роботу, треть в шуме), ошибок по словам: Яндекс
12,8 %, GigaAM 9,3 %, Vosk 38,2 %. Фраза в 5 с занимает 0,6 с двух ядер Sound Pi, модель - 380 МБ памяти. Откуда числа и
как повторить - ``docs/dialog/own_stt.md``.

Своё распознавание разбирает ту же фразу рядом с Яндексом (:func:`beside`). Если облако не ответило, цепочка
использует уже начатый разбор (:func:`adapter`). При ответе Яндекса сравниваем слова на самой плате (:func:`compare`).
В журнал сравнения идут только числа для ``scripts/dialog/own_stt_report.py``, не вторая расшифровка.

Имя знакомого, которое облако услышало другим словом («лейтенанта» вместо «Литвина»), берём у своего распознавания
(:func:`named`, правило - ``core/own_names.py``). GigaAM ждём только при таком слове и не дольше :data:`NAME_WAIT_S`.

Имя робота облако тоже теряет: «рогат все хватит замолчи». Своё услышало, что робота зовут, - берём его фразу
(:func:`called`).

Ясный стоп («Робот, стой») уходит в диалог, как только его услышало своё распознавание: облако отвечает за полсекунды,
но каждая сороковая фраза ждёт его от двух до пяти секунд, а робот всё это время едет (:func:`_stop_now`).
"""

from __future__ import annotations

import contextlib
import os
import threading
import time
from collections import OrderedDict
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from typing import Any, Callable, NamedTuple, Optional, Sequence, Tuple

import numpy as np

from rob_box_dialog.words import name_tokens
from rob_box_dialog_host.people_registry import PeopleRegistry
from rob_box_voice.core import own_names, registry_feeds
from rob_box_voice.core.echo_window import stop_passes
from rob_box_voice.core.phrase_end import is_called
from rob_box_voice.core.utterance_id import compute_utterance_id

#: Имя в цепочке провайдеров (``stt_provider_chain``).
NAME = "gigaam"
#: Модель кладёт на плату ресурсный пак: ``gigaam-v3-ctc`` и ``gigaam-v3-ctc-tokens``.
FOLDER = Path("/models/gigaam-v3-ctc")
WEIGHTS, TOKENS = "model.int8.onnx", "tokens.txt"
RATE = 16000
#: Двух ядер из четырёх хватает: рядом опознание голоса, речь и музыка.
NUM_THREADS = 2
#: На сколько уступить им процессор (nice): втрое меньше времени, когда тесно, и ничего, когда свободно.
NICE = 5
#: Сколько последних фраз помним: облако отказывает через секунды, а фраза уже разобрана.
KEEP = 4
#: Фраз в очереди больше - распознавание отстало от разговора: рядом с облаком такую пропускаем.
WAITING_MAX = 2
#: Сколько ждать своё распознавание ради имени знакомого. Вечер 28.12.2026 на роботе, 56 фраз: к ответу Яндекса
#: GigaAM готов в 30, девять из десяти - не позже 0,31 с после него, дольше всех - 0,61 с.
NAME_WAIT_S = 0.35
#: Сколько ждать его же, когда в ответе облака робота не зовут: фраза иначе уйдёт в бэклог, и человек скажет её снова.
CALL_WAIT_S = 0.6


class Heard(NamedTuple):
    """Разобранная фраза: слова, за сколько мс и когда от её начала, с, прозвучала каждая буква."""

    text: str
    ms: int
    letters: Tuple[Tuple[str, float], ...] = ()


def _open(folder: Path = FOLDER) -> Any:
    """Модель в память, около двух секунд. Нет файла или пакета - исключение: слышит одно облако."""
    for name in (WEIGHTS, TOKENS):
        if not (folder / name).is_file():
            raise FileNotFoundError(f"нет файла {folder / name}")
    import sherpa_onnx  # noqa: PLC0415 - есть только в образе голоса

    return sherpa_onnx.OfflineRecognizer.from_nemo_ctc(
        model=str(folder / WEIGHTS), tokens=str(folder / TOKENS), num_threads=NUM_THREADS)


def _give_way() -> None:
    """Поток своего распознавания уступает процессор узнаванию голоса: рядом с ним оно замедлилось с 0,1-0,17 с до
    0,35-0,5, и голос стал опаздывать за текстом (ADR-0131 §3). В Linux nice - у потока, а потоки onnxruntime берут его
    у того, кто их создал: поэтому - до загрузки модели."""
    with contextlib.suppress(AttributeError, OSError):  # не Linux
        os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), NICE)


def distance(left: Sequence[str], right: Sequence[str]) -> int:
    """Сколько слов поправить, чтобы одна фраза стала другой. Не мера точности: эталона нет."""
    row = list(range(len(right) + 1))
    for number, word in enumerate(left, 1):
        above, row[0] = row[0], number
        for column, other in enumerate(right, 1):
            above, row[column] = row[column], min(row[column] + 1, row[column - 1] + 1, above + (word != other))
    return row[-1]


def _metrics(cloud: str, own: str, names: Sequence[str], ms: int) -> str:
    left, right = name_tokens(cloud), name_tokens(own)
    return (
        f"👂 [own-pair] cloud_call={int(is_called(cloud, names))} own_call={int(is_called(own, names))} "
        f"cloud_words={len(left)} own_words={len(right)} edits={distance(left, right)} ms={ms}"
    )


class OwnStt:
    """Распознаватель на плате: фразы по одной, в своём потоке; ту же фразу второй раз не считает."""

    def __init__(self, log: Any, open_model: Callable[[], Any] = _open) -> None:
        self._log = log
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="own-stt", initializer=_give_way)
        self._heard: "OrderedDict[str, Future]" = OrderedDict()
        self._lock = threading.Lock()
        self._model: Future = self._pool.submit(open_model)
        self._model.add_done_callback(self._opened)
        #: Имена и клички знакомых (тема ``/perception/people/names``, :func:`start`): по ним правим имя облака.
        self.people = PeopleRegistry()

    def _opened(self, model: Future) -> None:
        trouble = model.exception()
        if trouble is None:
            self._log.info("👂 [own] своё распознавание готово: слушает рядом с облаком и подхватит, если оно замолчит")
        else:
            self._log.warning(f"👂 [own] своё распознавание не завелось: {type(trouble).__name__}")

    @property
    def broken(self) -> bool:
        """Модель не открылась: в цепочке провайдеров её нет."""
        return self._model.done() and self._model.exception() is not None

    @property
    def ready(self) -> bool:
        """Для отчёта о здоровье: не ждём и не объявляем здоровой модель, пока она грузится."""
        return self._model.done() and not self.broken

    def hear(self, pcm: bytes, patient: bool = True) -> Optional[Future]:
        """Фраза в очередь; уже стоит или разобрана - та же запись. Без терпения при длинной очереди - ``None``."""
        key = compute_utterance_id(pcm)
        with self._lock:
            if key not in self._heard:
                waiting = sum(not phrase.done() for phrase in self._heard.values())
                if not patient and waiting >= WAITING_MAX:
                    return None
                self._heard[key] = self._pool.submit(self._listen, pcm)
                while len(self._heard) > KEEP:
                    self._heard.popitem(last=False)
            return self._heard[key]

    def after(self, work: Callable[[], None]) -> None:
        """Сделать ``work`` в своём потоке, когда разберёт всё, что уже в очереди."""
        self._pool.submit(work)

    def text(self, pcm: bytes) -> str:
        """Слова фразы (PCM16 моно, 16 кГц); рядом с облаком её уже разобрали - сразу."""
        phrase = self.hear(pcm)
        assert phrase is not None  # с терпением место в очереди есть всегда
        return phrase.result()[0]

    def _listen(self, pcm: bytes) -> Heard:
        began = time.monotonic()
        try:
            text, letters = self._decode(pcm)
        except Exception as exc:  # noqa: BLE001 - сообщение декодера может содержать слова фразы
            self._log.warning(f"👂 [own] не разобрал фразу: {type(exc).__name__}")
            raise RuntimeError(type(exc).__name__) from None
        return Heard(text, round((time.monotonic() - began) * 1000), letters)

    def compare(self, key: str, cloud: str, names: Sequence[str]) -> None:
        """Только уже запущенный разбор, без второго декодирования и ожидания в потоке диалога."""
        with self._lock:
            phrase = self._heard.get(key)
        if phrase is not None:
            # Один поток: разбор уже стоит раньше в этой же очереди, даже если Яндекс ответил первым.
            self._pool.submit(self._score, phrase, cloud, tuple(names))

    def waited(self, key: str, wait_s: float) -> Optional[str]:
        """Слова уже начатого разбора фразы, если он успеет за ``wait_s``; не начат, не успел или упал - ``None``."""
        with self._lock:
            phrase = self._heard.get(key)
        if phrase is None:
            return None
        try:
            return phrase.result(timeout=wait_s)[0]
        except Exception:  # noqa: BLE001 - не успел (TimeoutError) или упал: о падении уже сказал _listen
            return None

    def _score(self, phrase: Future, cloud: str, names: Sequence[str]) -> None:
        if phrase.exception() is not None:
            return  # о неудаче уже сказал _listen
        heard = phrase.result()
        self._log.info(_metrics(cloud, heard.text, names, heard.ms))

    def _decode(self, pcm: bytes) -> Tuple[str, Tuple[Tuple[str, float], ...]]:
        wave = np.frombuffer(pcm[:len(pcm) - len(pcm) % 2], "<i2").astype(np.float32) / 32768.0
        if not len(wave):  # на пустом звуке модель падает
            return "", ()
        model = self._model.result()
        stream = model.create_stream()
        stream.accept_waveform(RATE, wave)
        model.decode_stream(stream)
        heard = stream.result
        return heard.text.strip(), tuple(zip(heard.tokens, heard.timestamps))


def start(node: Any, string_type: Any = None) -> Optional[OwnStt]:
    """``stt_node``: завести распознаватель (параметр ``own_stt``). Модель грузится сама, узел её не ждёт.

    ``string_type`` - ``std_msgs/String`` узла: с ним распознаватель слушает имена знакомых (:func:`named`)."""
    node.declare_parameter("own_stt", False)
    if node.get_parameter("own_stt").value is not True:
        return None
    own = OwnStt(node.get_logger())
    if string_type is not None:
        node.create_subscription(string_type, registry_feeds.PEOPLE_TOPIC, registry_feeds.feeder(own.people),
                                 registry_feeds.latched_qos())
    return own


def beside(node: Any, pcm: bytes) -> None:
    """Фраза уходит в облако - её же слушает и своё распознавание. Его не ждут, а ясный стоп оно отдаёт диалогу само."""
    own = getattr(node, "_own_stt", None)
    if own is None or own.broken:
        return
    phrase = own.hear(pcm, patient=False)
    if phrase is not None and getattr(node, "_interrupts", None) is not None:
        key, admission = compute_utterance_id(pcm), node._admission
        phrase.add_done_callback(lambda done: _stop_now(node, done, key, admission))


def _stop_now(node: Any, phrase: Future, key: str, admission: Any) -> None:
    """«Робот, стой» - в ``/dialog/interrupt_request``, не дожидаясь облака; ход стопа придёт с его текстом, как всегда.

    Правило то же, что у слов облака: вейк, ясный стоп и решение эхо-окна по этой фразе. Опоздали - промолчать: после
    неё уже сказали другую («стой» - «поезжай на кухню»), или стоп по ней отправлен. В журнал - только время."""
    if phrase.cancelled() or phrase.exception() is not None or node._active_utterance_id != key:
        return
    heard = phrase.result()
    if stop_passes(heard.text, node.wake_words) and node._interrupts.offer(heard.text, key, admission, first=True):
        node.get_logger().info(f"⚡ [own-stop] стоп услышан своим распознаванием за {heard.ms} мс, облако не ждём")


def compare(node: Any, microphone: bool, key: str, attempts: Sequence[Any]) -> None:
    """После отсева эха: только микрофон и один ответ Яндекса. Не шлем, не второй язык, не запасной провайдер."""
    own = getattr(node, "_own_stt", None)
    if own is None or not microphone or len(attempts) != 1:
        return
    answer = attempts[0]
    if answer.provider == "yandex" and answer.reason in ("ok", "empty", "low_confidence"):
        own.compare(key, answer.text or "", node.wake_words)


def named(node: Any, microphone: bool, key: str, attempts: Sequence[Any], text: str) -> str:
    """Текст Яндекса с именами знакомых от своего распознавания (``own_names.fix``); иначе - как был.

    Только микрофон и один ответ Яндекса, как у :func:`compare`. Ждём разбор, только если в ответе облака есть слово,
    похожее на имя знакомого (``own_names.suspects``), и не дольше :data:`NAME_WAIT_S`. В журнал - только числа."""
    own = getattr(node, "_own_stt", None)
    if own is None or not microphone or len(attempts) != 1 or getattr(attempts[0], "provider", "") != "yandex":
        return text
    known = own.people.names()
    if not own_names.suspects(text, known):
        return text
    began = time.monotonic()
    heard = own.waited(key, NAME_WAIT_S)
    waited_ms = round((time.monotonic() - began) * 1000)
    if heard is None:
        node.get_logger().info(f"👂 [own-name] слово похоже на имя знакомого, своё не успело: ждал {waited_ms} мс")
        return text
    fixed, changed = own_names.fix(text, heard, known)
    node.get_logger().info(f"👂 [own-name] имён от своего распознавания: {changed}, ждал {waited_ms} мс")
    return fixed


def called(node: Any, microphone: bool, key: str, attempts: Sequence[Any], text: str) -> str:
    """Фраза своего распознавания, если робота зовут в ней, а в ответе Яндекса - нет; иначе - ответ Яндекса.

    За 29.12.2026-1.01.2027 из 999 фраз облако услышало имя иначе в восьми: «рыба тихо у нас сейчас», «ребутся глуши», «а
    вот сколько будет семью восемь». Во всех восьми робота и правда звали, на пять он промолчал, а лишнего зова своё
    распознавание не услышало ни разу. Берём фразу целиком: рядом с именем облако ослышалось и в соседних словах. Ждём не
    дольше :data:`CALL_WAIT_S` и только когда робота не зовут: позвали - ответ не медлит. В журнал - только время."""
    own = getattr(node, "_own_stt", None)
    if own is None or not (text and microphone) or is_called(text, node.wake_words):
        return text
    if len(attempts) != 1 or getattr(attempts[0], "provider", "") != "yandex":
        return text
    began = time.monotonic()
    heard = own.waited(key, CALL_WAIT_S)
    if not heard or not is_called(heard, node.wake_words):
        return text
    waited_ms = round((time.monotonic() - began) * 1000)
    node.get_logger().info(f"👂 [own-call] робота зовут, а облако имени не услышало: фраза своя, ждал {waited_ms} мс")
    return heard


def active_chain(node: Any, chain: Sequence[str]) -> list[str]:
    """Не обещать запасного распознавателя без загруженной модели."""
    own = getattr(node, "_own_stt", None)
    if own is not None and own.ready:
        return list(chain)
    return [name for name in chain if name != NAME]


def adapter(node: Any, make: Callable[..., Any]) -> Any:
    """Провайдер цепочки (``make`` - адаптер узла) или ``None``, если распознавателя нет."""
    own = getattr(node, "_own_stt", None)
    # Загрузка уже идёт с запуска ноды. Дожидаемся её только внутри вызова под сторожем, не в prepare().
    return None if own is None or own.broken else make(NAME, own.text)


__all__ = ["CALL_WAIT_S", "NAME", "NAME_WAIT_S", "OwnStt", "active_chain", "adapter", "beside", "called", "compare",
           "named", "start"]

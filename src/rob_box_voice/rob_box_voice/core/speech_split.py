"""Нарезка длинной речи на куски для STT (issue #3762, эпик #3683).

Раньше audio_node выбрасывал фразу длиннее ``speech_max_duration`` (15 с)
ДО распознавания: человек объяснял задачу 16-20 с, в бэклог ничего не
попадало, и голое «робот» после этого не имело что подхватывать.

Теперь длинная речь режется на куски ``<= max_s``; каждый уходит в STT как
обычная фраза. Лимиты провайдеров не растут (Yandex gRPC - таймаут 5 с на
фразу, поэтому потолок не поднимаем): граница остаётся одна - параметр
``speech_max_duration`` audio_node. Режем по самой тихой точке в последних
``SEARCH_WINDOW_S`` секундах куска (внутренняя пауза), в худшем случае это
просто конец окна.

Чистая функция без rclpy: решение (где резать) принимает код, не LLM.

Одна речь — один ход (#6125, шаг 1). Раньше речь копилась до паузы ``speech_continuation`` и резалась уже после неё:
история про робота 17.12 (~2,5 минуты без паузы) ушла разом двенадцатью кусками, ``stt_node`` распознавал их по
очереди по ~4 с, и каждый кусок стал отдельным ходом — 8 ответов в очередь речи. Теперь кусок длинной речи уходит
**по ходу** (:func:`emit_running_chunk`: набралось ``speech_max_duration`` — режем по самой тихой точке и шлём, пока
человек ещё говорит), а куски одной речи помечены (:data:`CHUNK_MARK_TOPIC`, :func:`mark_payload`): ``stt_node``
распознаёт их сразу и отдаёт в диалог одну реплику после последнего (``core/speech_chunks.py``). Метка уходит перед
своим куском; ``id`` куска — тот же ``compute_utterance_id`` PCM, что считают ``stt_node`` и биометрия.

Кусок на паузе (#6125, шаг 4). Фраза считается законченной после ``speech_continuation`` (3 с) тишины, и эти 3 с —
половина задержки ответа. Поэтому уже на паузе ``early_answer_s`` сказанное уходит в STT куском с меткой ``pause``
(:func:`emit_pause_chunk`), а отвечать ли сразу, решает ``stt_node`` по словам (``core/phrase_end.py``). Человек
продолжил — его слова придут следующим куском той же речи; промолчал — в конце паузы уходит одна метка конца, без
повторного распознавания тишины.

Фон фразу не продлевает (:func:`hears_phrase`). Чужой разговор и шум дают всплеск VAD каждые 1–2 с, и трёх секунд тишины
не наступало вовсе: на роботе 26.12 15:37Z «который сейчас час» распознано сразу, а ответ пришёл через 80 с. Фон слышен
издалека — он тише самой фразы, и по громкости это видно.
"""
from __future__ import annotations

import array
import functools
import json
import threading
from typing import Any, Callable, List, Optional

import numpy as np

from rob_box_voice.core.utterance_id import compute_utterance_id

#: Метки кусков одной речи (#6125): ``std_msgs/String`` JSON ``{"id", "phrase", "index", "final"}``. ``id`` — id PCM
#: куска (пусто — у речи нет больше звука: короткий хвост отбит порогом длины, речь кончилась на прошлом куске);
#: ``phrase`` — id первого куска речи; ``final`` — последний кусок; ``pause`` (только когда так) — кусок ушёл на
#: паузе ``early_answer_s``: речь, возможно, уже закончена.
CHUNK_MARK_TOPIC = "/audio/speech_chunk"

#: Окно поиска паузы в конце куска, с.
SEARCH_WINDOW_S: float = 3.0
#: Шаг анализа энергии, с.
FRAME_S: float = 0.05
#: Сколько тишины остаётся в буфере после куска на паузе, с: пустой буфер колбэк PyAudio начал бы заново с pre-roll,
#: и конец прошлого куска распознался бы второй раз.
PAUSE_KEEP_S: float = 0.2
#: Пауза настоящая, если её звук тише речи хотя бы на столько дБ. VAD ReSpeaker «рвётся» посреди слов (#6125, замер
#: 17.12: медиана паузы внутри фразы 0,21 с), и одному ему здесь верить нельзя: кусок разрезал бы слово.
PAUSE_DROP_DB: float = 9.0
#: Сколько кусков одной речи может уйти на паузах: дальше это чей-то рассказ, а каждый кусок — оплаченный запрос
#: распознавания.
PAUSE_CHUNKS_MAX: int = 4
#: Начало паузы в счёт не идёт: последний слог ещё затихает, с.
PAUSE_SETTLE_S: float = 0.3
#: Громкость фразы — та, что звучала в ней хотя бы столько, с: хлопок двери короче слова, и мерой фразы он не станет.
LOUD_FOR_S: float = 0.5
#: Короткий ответ — «да», «нет», «стой» — звучит меньше :data:`LOUD_FOR_S`; его громкость — та, что звучала хотя бы
#: столько, с (:func:`spoken_loudness`). Стук и щелчок ещё короче.
WORD_FOR_S: float = 0.15
#: Всплеск VAD тише фразы на столько дБ — фон, а не её продолжение. Робот, 26.12: фраза в метре −3…−20 дБ, речь поодаль
#: −30…−45 дБ, тишина −66…−76 дБ. Слабые слоги самой фразы внутри :data:`BURST_S` отстают от сильных на 6–8 дБ.
BACKGROUND_DROP_DB: float = 12.0
#: Громкость всплеска — самый громкий кадр за последние столько, с.
BURST_S: float = 0.3


def _quietest_offset(buf: bytes, sample_rate: int, lo: int, hi: int) -> int:
    """Смещение (байты, чётное) самого тихого кадра FRAME_S в [lo, hi)."""
    frame_bytes = max(2, int(sample_rate * FRAME_S) * 2)
    best_off, best_energy = hi - hi % 2, None
    for off in range(lo - lo % 2, hi - frame_bytes + 1, frame_bytes):
        samples = array.array("h")
        samples.frombytes(buf[off:off + frame_bytes])
        energy = sum(abs(s) for s in samples)
        if best_energy is None or energy < best_energy:
            best_off, best_energy = off, energy
    return best_off


def _levels(buf: bytes, sample_rate: int) -> Any:
    """Громкости кадров :data:`FRAME_S`, дБ, по возрастанию."""
    frame = max(1, int(sample_rate * FRAME_S))
    samples = np.frombuffer(buf[:len(buf) - len(buf) % 2], dtype="<i2").astype(np.float32)
    frames = samples[:len(samples) // frame * frame].reshape(-1, frame)
    return np.sort(10.0 * np.log10((frames ** 2).mean(axis=1) + 1.0)) if len(frames) else np.empty(0)


def phrase_loudness(buf: bytes, sample_rate: int) -> Optional[float]:
    """Громкость фразы: громче этого в ней звучало :data:`LOUD_FOR_S`; фраза короче — ``None``."""
    levels, count = _levels(buf, sample_rate), int(LOUD_FOR_S / FRAME_S)
    return float(levels[-count]) if len(levels) >= count else None


def spoken_loudness(buf: bytes, sample_rate: int) -> Optional[float]:
    """Громкость сказанного для паузы сразу за ним. У короткого ответа полсекунды голоса не наберётся, и мера фразы
    попадала в тишину вокруг него: паузы рядом «не было», и ответ ждал все ``speech_continuation``. На роботе
    28.12.2026 конец «нет, не надо» встык за вопросом робота ушёл в распознавание через 3 с. Такой меряется по
    :data:`WORD_FOR_S`."""
    loud, levels, word = phrase_loudness(buf, sample_rate), _levels(buf, sample_rate), round(WORD_FOR_S / FRAME_S)
    if len(levels) < word or (loud is not None and loud > float(levels[-word]) - PAUSE_DROP_DB):
        return loud
    return float(levels[-word])


def _quiet_beside(loud: Optional[float], pause: bytes, sample_rate: int) -> bool:
    """Тихо ли в паузе рядом с речью громкости ``loud``: громкие кадры паузы (80 %) ниже на :data:`PAUSE_DROP_DB`."""
    rest = _levels(pause, sample_rate)
    return loud is not None and len(rest) > 0 and loud - float(np.percentile(rest, 80.0)) >= PAUSE_DROP_DB


def split_long_speech(
    buf: bytes, sample_rate: int, max_s: float, min_s: float
) -> List[bytes]:
    """Режет PCM16 на куски ``<= max_s``, хвост не короче ``min_s``.

    Фраза в пределах ``max_s`` возвращается как есть (один элемент).
    """
    max_bytes = int(sample_rate * max_s) * 2
    min_tail = int(sample_rate * min_s) * 2
    if max_bytes <= 0 or len(buf) <= max_bytes:
        return [buf]
    window = int(sample_rate * SEARCH_WINDOW_S) * 2
    chunks: List[bytes] = []
    rest = buf
    while len(rest) > max_bytes:
        hi = min(max_bytes, len(rest) - min_tail)
        cut = _quietest_offset(rest, sample_rate, max(0, max_bytes - window), hi)
        if cut <= 0:
            cut = max_bytes
        chunks.append(rest[:cut])
        rest = rest[cut:]
    if rest:
        chunks.append(rest)
    return chunks


def publish_speech_chunks(buf, pub, msg_cls, logger, sample_rate, max_s, min_s,
                          marks: Optional[Callable[[str, str, int, bool], None]] = None) -> int:
    """Нарезать речь и опубликовать каждый кусок как отдельную фразу; число кусков. ``marks(id, речь, номер,
    последний)`` — метка куска (:data:`CHUNK_MARK_TOPIC`): у речи из нескольких кусков каждый кусок получает метку."""
    chunks = split_long_speech(buf, sample_rate, max_s, min_s)
    if len(chunks) > 1:
        logger.info(f'✂️ Длинная речь {len(buf) / (sample_rate * 2):.2f}с нарезана '
                    f'на {len(chunks)} кусков (max={max_s}с)')
    phrase = compute_utterance_id(chunks[0]) if len(chunks) > 1 else ""
    for index, chunk in enumerate(chunks):
        if phrase and marks is not None:
            marks(compute_utterance_id(chunk), phrase, index, index == len(chunks) - 1)
        msg = msg_cls()
        msg.data = list(chunk)
        pub.publish(msg)
    return len(chunks)


def mark_payload(chunk_id: str, phrase: str, index: int, final: bool, pause: bool = False) -> str:
    """Метка куска речи для :data:`CHUNK_MARK_TOPIC`."""
    mark = {"id": chunk_id, "phrase": phrase, "index": int(index), "final": bool(final)}
    return json.dumps({**mark, "pause": True} if pause else mark)


def _publish_mark(node: Any, chunk_id: str, phrase: str, index: int, final: bool, pause: bool = False) -> None:
    if node._chunk_marks_pub is None:  # узел без издателя меток: куски идут без меток, как раньше
        return
    msg = node._mark_msg_cls()
    msg.data = mark_payload(chunk_id, phrase, index, final, pause)
    node._chunk_marks_pub.publish(msg)


class RunningSpeech:
    """Речь, от которой уже ушли куски (#6125): id первого куска и номер следующего. Замок общий с колбэком
    PyAudio — он дописывает буфер речи, а резка и сброс буфера идут в таймере ``check_vad_and_doa``."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.phrase = ""
        self.index = 0
        # Смещение в PCM, с которого в паузу могла попасть речь робота (#6515). Новый голос снимает метку.
        self.playback_from: Optional[int] = None
        # На этой паузе кусок уже ушёл в STT (:func:`emit_pause_chunk`): громкость его речи, дБ. Новый голос снимает.
        self.paused_loud: Optional[float] = None
        # Громкость идущей фразы, дБ (:func:`hears_phrase`): только растёт, конец фразы снимает.
        self.loud: Optional[float] = None


def attach(node: Any, marks_pub: Any, msg_cls: Any, mark_cls: Any) -> None:
    """``audio_node``: состояние идущей речи, издатель меток кусков и типы сообщений речи (``AudioData``) и метки
    (``std_msgs/String``)."""
    node._running_speech = RunningSpeech()
    node._chunk_marks_pub = marks_pub
    node._speech_msg_cls = msg_cls
    node._mark_msg_cls = mark_cls


def _state(node: Any) -> RunningSpeech:
    """Состояние идущей речи узла. Узел без :func:`attach` (тесты собирают его через ``__new__``) получает его здесь:
    куски по ходу режутся, но меток нет — ``stt_node`` отдаёт их по одному, как раньше."""
    running = getattr(node, "_running_speech", None)
    if running is None:
        from audio_common_msgs.msg import AudioData  # noqa: PLC0415 — тип сообщения речи узла

        attach(node, None, AudioData, None)
        running = node._running_speech
    return running


def append_speech(node: Any, audio_bytes: bytes) -> None:
    """Колбэк PyAudio: дописать кусок звука в буфер речи (первый — с pre-roll) под замком резки."""
    with _state(node).lock:
        if len(node.speech_audio_buffer) == 0:
            node.speech_audio_buffer = node.speech_prefetch_buffer
        node.speech_audio_buffer += audio_bytes


def note_playback_start(node: Any) -> None:
    """Робот заговорил, пока мы ждём продолжения фразы в тишине (#6515): запомнить границу в PCM.

    Когда голос уже идёт, это может быть просьба остановиться: ничего не отмечаем (#4072). В паузе тоже
    не режем сразу: следующий подъём VAD отменит метку, в том числе если он запоздал за началом слова.
    Из нескольких реплик за паузу нужна граница первой. Фронты речи и VAD идут в одном исполнителе ROS,
    а буфер одновременно дописывает PyAudio.
    """
    if not getattr(node, "is_speeching", False) or getattr(node, "prev_vad", True):
        return
    running = _state(node)
    with running.lock:
        if running.playback_from is None:
            # Короткий всплеск мог уместиться между колбэками PyAudio. Начало фразы ещё в pre-roll,
            # который фронт воспроизведения сейчас очистит.
            if not node.speech_audio_buffer:
                node.speech_audio_buffer = node.speech_prefetch_buffer
            running.playback_from = len(node.speech_audio_buffer)


def running_cut(buf: bytes, sample_rate: int, max_s: float) -> int:
    """Где отрезать кусок от ещё идущей речи (байты): 0 — рано, речи не больше ``max_s``; иначе самая тихая точка
    в последних :data:`SEARCH_WINDOW_S` первых ``max_s`` секунд (внутренняя пауза), в худшем случае ``max_s``. Остаток
    не пуст: пустой буфер колбэк PyAudio начал бы заново с pre-roll, и в речь попал бы звук до её начала."""
    max_bytes = int(sample_rate * max_s) * 2
    if max_bytes <= 0 or len(buf) <= max_bytes:
        return 0
    window = int(sample_rate * SEARCH_WINDOW_S) * 2
    cut = _quietest_offset(buf, sample_rate, max(0, max_bytes - window), max_bytes)
    return cut if cut > 0 else max_bytes


def hears_phrase(node: Any, vad: bool) -> bool:
    """Продолжает ли всплеск VAD эту фразу. Нет фразы — любой голос её начинает; есть — всплеск тише неё на
    :data:`BACKGROUND_DROP_DB` считается фоном: пауза идёт дальше, и фраза кончается, хотя вокруг шумно."""
    if not vad:
        return False
    running, rate = _state(node), node.sample_rate
    with running.lock:
        buf = node.speech_audio_buffer
    heard = phrase_loudness(buf, rate)
    if heard is not None:
        running.loud = heard if running.loud is None else max(running.loud, heard)
    burst = _levels(buf[-int(BURST_S * rate) * 2:], rate)
    return running.loud is None or not len(burst) or float(burst[-1]) > running.loud - BACKGROUND_DROP_DB


def emit_running_chunk(node: Any) -> Optional[bytes]:
    """Человек ещё говорит (VAD), а речи набралось ``speech_max_duration`` — отрезать кусок и отправить сейчас, с
    меткой «не последний» (#6125). Остаток остаётся в буфере и копится дальше. Вернуть отправленный кусок или
    ``None``."""
    running = _state(node)
    with running.lock:
        # Вызывается на каждом положительном VAD, даже если резать ещё рано. Человек мог перебить
        # робота или продолжить после паузы: фраза целиком идёт в обычное эхо-окно stt_node.
        running.playback_from, running.paused_loud = None, None
        cut = running_cut(node.speech_audio_buffer, node.sample_rate, node.speech_max_duration)
        if not cut:
            return None
        chunk, node.speech_audio_buffer = node.speech_audio_buffer[:cut], node.speech_audio_buffer[cut:]
    chunk_id = compute_utterance_id(chunk)
    running.phrase = running.phrase or chunk_id
    _publish_mark(node, chunk_id, running.phrase, running.index, False)
    running.index += 1
    node.get_logger().info(f'✂️ Кусок {running.index} идущей речи {len(chunk) / (node.sample_rate * 2):.2f}с — '
                           'в STT сейчас, речь продолжается (#6125)')
    msg = node._speech_msg_cls()
    msg.data = list(chunk)
    node.speech_audio_pub.publish(msg)
    return chunk


def emit_pause_chunk(node: Any, silence_s: float) -> Optional[bytes]:
    """Тишина посреди речи длится ``early_answer_s`` — сказанное с прошлого куска уходит в STT сейчас, с меткой
    ``pause`` (#6125, шаг 4). В буфере остаётся :data:`PAUSE_KEEP_S` тишины: речь ещё может продолжиться. Один кусок
    на паузу. Говорит робот или звук не стих — ждём обычного конца. Вернуть отправленный кусок или ``None``."""
    early_s = float(getattr(node, "early_answer_s", 0.0) or 0.0)
    if early_s <= 0.0 or silence_s < early_s:
        return None
    running, second = _state(node), int(node.sample_rate) * 2
    with running.lock:
        buf = node.speech_audio_buffer
        spoken = len(buf) - int(silence_s * node.sample_rate) * 2
        if running.paused_loud is not None or running.playback_from is not None:
            return None
        if spoken < node.speech_min_duration * second or running.index >= PAUSE_CHUNKS_MAX:
            return None
        # Короткое слово меряем по-своему, только пока оно — вся речь: в чужом рассказе каждый кусок — платный запрос
        loud = (phrase_loudness if running.index else spoken_loudness)(buf[:spoken], node.sample_rate)
        if not _quiet_beside(loud, buf[spoken + int(PAUSE_SETTLE_S * node.sample_rate) * 2:], node.sample_rate):
            return None
        cut = len(buf) - int(PAUSE_KEEP_S * node.sample_rate) * 2
        chunk, node.speech_audio_buffer, running.paused_loud = buf[:cut], buf[cut:], loud
    chunk_id = compute_utterance_id(chunk)
    running.phrase = running.phrase or chunk_id
    _publish_mark(node, chunk_id, running.phrase, running.index, False, pause=True)
    running.index += 1
    node.get_logger().info(f'⏩ Пауза {silence_s:.2f}с — {len(chunk) / second:.2f}с речи в STT сейчас, '
                           'конец фразы пока не объявляю (#6125)')
    msg = node._speech_msg_cls()
    msg.data = list(chunk)
    node.speech_audio_pub.publish(msg)
    return chunk


def take_speech_buffer(node: Any) -> Optional[bytes]:
    """Речь кончилась: забрать буфер под замком. Хвост речи, от которой уже ушли куски, короче порога длины — его
    отбросит ``audio_node``: тогда здесь же уходит метка конца речи без звука, и ``stt_node`` не ждёт кусок, которого
    не будет. После куска на паузе так и осталось тихо — вся речь уже в STT: уходит та же метка, а вернётся ``None``."""
    running = _state(node)
    with running.lock:
        buf, node.speech_audio_buffer = node.speech_audio_buffer, b""
        start, running.playback_from = running.playback_from, None
        loud, running.paused_loud, running.loud = running.paused_loud, None, None
    if start is not None and start < len(buf):
        # Ни одного положительного VAD с начала воспроизведения. Тишина той же длины сохраняет
        # время начала фразы для STT и общую запись для STT и биометрии (#6515).
        muted = len(buf) - start
        buf = buf[:start] + bytes(muted)
        seconds = muted / (2 * node.sample_rate)
        node.get_logger().info(f"🔁 [echo #6515] речь робота в паузе фразы без VAD — заглушено {seconds:.2f}с")
    short = len(buf) < int(node.sample_rate * node.speech_min_duration) * 2
    said_all = _quiet_beside(loud, buf, node.sample_rate)
    if running.phrase and (short or said_all):
        _publish_mark(node, "", running.phrase, running.index, True)
        running.phrase, running.index = "", 0
    return None if said_all else buf


def finish_phrase(node: Any, silence_s: float) -> None:
    """Тишина длилась ``speech_continuation``: речь закончена — её остаток уходит в STT. После куска на паузе остатка
    нет (:func:`take_speech_buffer`), и распознавать нечего."""
    buf = take_speech_buffer(node)
    node.is_speeching = False
    if buf is None:
        node._note_speech_accepted()
        return
    duration = len(buf) / (node.sample_rate * 2)  # 16-bit = 2 bytes
    if duration < node.speech_min_duration:
        node.get_logger().warning(f'❌ Речь отклонена: {duration:.2f}с (min={node.speech_min_duration}, '
                                  f'max={node.speech_max_duration})')
        node._note_empty_speech(len(buf))  # «VAD видит речь, буфер захвата пуст» K раз подряд (#2701)
        return
    node.get_logger().info(f'✅ Речь распознана: {duration:.2f}с')
    # #1076: честный «замолчал → фраза готова» — вся пауза, а не ноль; вместе с «фраза → ПРИНЯТО» stt_node это
    # полная задержка до текста.
    node.get_logger().info(f"📊 [telemetry] silence_to_phrase_s={silence_s:.2f} "
                           f"(speech_continuation={node.speech_continuation})")
    # Речь длиннее speech_max_duration режется на куски, а не выбрасывается (#3762); хвост речи, от которой куски
    # ушли по ходу, - последним куском с меткой (#6125).
    publish_phrase_end(node, buf)
    node._note_speech_accepted()  # первая удачная фраза сбрасывает счётчик пустых (#2701)


def publish_phrase_end(node: Any, buf: bytes) -> int:
    """Конец речи: хвост речи, от которой уже ушли куски, — последний кусок с меткой; иначе — как раньше,
    нарезка готовой речи (:func:`publish_speech_chunks`). Число опубликованных кусков."""
    running = _state(node)
    if not running.phrase:
        return publish_speech_chunks(buf, node.speech_audio_pub, node._speech_msg_cls, node.get_logger(),
                                     node.sample_rate, node.speech_max_duration, node.speech_min_duration,
                                     functools.partial(_publish_mark, node))
    _publish_mark(node, compute_utterance_id(buf), running.phrase, running.index, True)
    node.get_logger().info(f'✂️ Последний кусок речи {len(buf) / (node.sample_rate * 2):.2f}с '
                           f'(кусков {running.index + 1}, #6125)')
    running.phrase, running.index = "", 0
    msg = node._speech_msg_cls()
    msg.data = list(buf)
    node.speech_audio_pub.publish(msg)
    return 1

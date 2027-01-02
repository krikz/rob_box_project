"""Обычный голос в двух-трёх шагах: его слышит ухо, а не плата (#7419).

Плата микрофонов решает, говорят ли рядом, сама - в шуме лидара, который стоит в ладони от неё. В ночь на 2.01.2027 живой голос из колонки
на 4 дБ громче этого шума плата пропустила весь, 48 фраз из 48. Без своего шума (``core/sound_clean.py``) его слышно: сторож речи
(``silero``, MIT) замечает все 48 и на 6 дБ тише.

Здесь - где в очищенном звуке фраза началась и кончилась (:class:`SpeechWatch`) и кончилась ли вся речь (:class:`Speech`). Режет и чистит
фразы ``core/ear.py``, носит ``ear_node``, а роботу ли они сказаны и не отдала ли их уже плата, решает ``stt_node``
(``core/far_calls.py``). Сколько слышно с какой громкости - ``docs/dialog/far_speech.md``.

**Рядом говорят другие.** Сторож слышит и телевизор в углу, и разговор поодаль: пауз в них нет, и фраза, сказанная роботу, тянулась бы вместе с
ними до двенадцати секунд. Но говорят они тише, и по громкости это видно: стало тише на :data:`ASIDE_DB` - фраза кончилась, хотя речь
слышна; стало громче - началась новая.
"""

from __future__ import annotations

import math
from collections import deque
from pathlib import Path
from typing import Any, Callable, Deque, List, NamedTuple, Optional, Tuple

import numpy as np

#: Фразы (``audio_common_msgs/AudioDataStamped``, PCM16 моно, 16 кГц), ``header.stamp`` - когда пришёлся первый отсчёт. Громкость - не
#: выровнена: шум самого робота в ней был бы :data:`OWN_PCM`. Пустой звук - речь кончилась. Издаёт ``ear_node``, читает ``stt_node``.
TOPIC = "/audio/far_speech"
#: Говорят ли рядом (``std_msgs/Bool``): пока говорят - дважды в секунду, замолчали - один раз. Приходит раньше самой фразы.
SPEAKING_TOPIC = "/audio/far_speaking"
#: Громкость шума робота в звуке фразы, среднее квадратичное от полной шкалы: голос на 40 дБ громче него ещё не срезан.
OWN_PCM = 0.002
#: Кладёт на плату ресурсный пак: ``speech-watch-silero``.
MODEL = Path("/models/silero-vad/silero_vad.onnx")
RATE = 16000
#: Сторож слушает такими окнами, а громкость ему поднимаем: свой шум робота у микрофонов - этот. Каким мерить, подобрано по записям.
WINDOW, OWN_LOUD = 512, 0.01
#: С какой уверенности это речь; короче :data:`SPOKEN_S` - не слово, длиннее :data:`LONGEST_S` - отдаём по частям.
SURE, SPOKEN_S, LONGEST_S = 0.5, 0.25, 12.0
#: Сколько тишины кончает фразу. ``sherpa_onnx`` ждёт её дважды - в самом стороже и поверх него: пауза выходит вдвое длиннее, 0,7 с.
SILENT_S = 0.35
#: Пауза длиннее - кончилась и речь: столько же ждёт и плата (``speech_continuation`` у ``audio_node``).
PAUSE_S = 3.0
#: Тише говорящего на столько дБ - говорит другой, поодаль. Столько секунд слышно только его - фраза кончилась: в тишине её раньше кончит сторож.
ASIDE_DB, ASIDE_S = 8.0, 0.8
#: Говорившего тише перед фразой меньше этого - это её же тихое начало, с. Столько тихого с каждой стороны - её.
BEFORE_S, EDGE_S = 1.0, 0.35
#: И ещё её начало - всё, что на столько дБ громче других: имя робота говорят и вполголоса.
ABOVE_DB = 3.0
#: Говорит тише этого, дБ, - по громкости от других не отличить: в этой мерке шум самого робота - :data:`OWN_LOUD`, -40 дБ. И тише этого - не
#: голос, а остаток того же шума.
CLEAR_DB, VOICE_DB = -37.0, -47.0
#: Громкость голоса - та, громче которой звучало столько, с: стук чашки о стол короче.
LOUD_S = 0.5
#: Сколько звука вырезать до и после фразы, сказанной в тишине, с: начинается она тише, чем её замечает сторож, а имя робота - в начале.
ROOM_S = (1.5, 0.5)


def _windows(seconds: float) -> int:
    return round(seconds * RATE / WINDOW)


def _open(path: Path) -> Any:
    """Сторож в память. Нет файла или пакета - исключение: робот слышит, как раньше, одной платой."""
    if not path.is_file():
        raise FileNotFoundError(f"нет файла {path}")
    import sherpa_onnx  # noqa: PLC0415 - есть только в образе голоса

    config = sherpa_onnx.VadModelConfig()
    silero = config.silero_vad
    silero.model, silero.window_size, silero.threshold = str(path), WINDOW, SURE
    silero.min_speech_duration, silero.min_silence_duration, silero.max_speech_duration = SPOKEN_S, SILENT_S, LONGEST_S
    config.sample_rate, config.num_threads = RATE, 1
    return sherpa_onnx.VoiceActivityDetector(config, buffer_size_in_seconds=2.0 * LONGEST_S)


class Said(NamedTuple):
    """Сказана фраза: когда началась и когда кончилась речь, и от какого до какого мига вырезать звук."""

    began: float
    ended: float
    first: float
    last: float

    @property
    def others_go_on(self) -> bool:
        """Кончилась она не тишиной: рядом говорят дальше."""
        return self.last == self.ended


def _loud(levels: np.ndarray) -> float:
    return float(np.sort(levels)[-min(_windows(LOUD_S), len(levels))])


def _loudest(levels: np.ndarray) -> Tuple[int, int]:
    """Где говорит самый громкий: с какого окна, по какое. Замолкал надолго - где говорил в последний раз."""
    his = np.flatnonzero(levels >= _loud(levels) - ASIDE_DB)
    pauses = np.flatnonzero(np.diff(his) >= _windows(ASIDE_S))
    return int(his[pauses[-1] + 1] if len(pauses) else his[0]), int(his[-1]) + 1


def _quiet_beginning(levels: np.ndarray, begin: int) -> int:
    """С какого окна началась фраза, которую громко слышно с ``begin``. Всё, что громче говоривших до неё, - тоже она."""
    step = _windows(EDGE_S)
    if begin - step < _windows(BEFORE_S):
        return begin
    others = _loud(levels[: max(begin - _windows(BEFORE_S), step)]) + ABOVE_DB
    while (early := np.flatnonzero(levels[max(begin - step, 0) : begin] > others)).size:
        begin = max(begin - step, 0) + int(early[0])
    return begin


class SpeechWatch:
    """Где в звуке фразы. Куски приходят подряд; пропало что-то между ними - :meth:`forget` и слушаем заново."""

    def __init__(self, path: Path = MODEL, open_model: Callable[[Path], Any] = _open) -> None:
        self._model = open_model(path)
        self._rest = np.zeros(0, np.float32)
        #: Громкость последних окон, дБ, сколько окон слушаем и с какого из них говорят сейчас.
        self._levels: Deque[float] = deque(maxlen=_windows(LONGEST_S + PAUSE_S))
        self._count = 0
        self._since: Optional[int] = None
        #: Когда пришёлся отсчёт, с которого сторож считает, и докуда уже слушали.
        self._zero = self.until = 0.0

    def forget(self, began: float) -> None:
        """Слушать с мига ``began``, как впервые."""
        self._model.reset()
        self._rest = np.zeros(0, np.float32)
        self._levels.clear()
        self._count, self._since = 0, None
        self._zero = self.until = began

    def hear(self, sound: np.ndarray) -> List[Said]:
        """Следующий кусок, моно, от -1 до 1. Фразы, которые в нём договорили."""
        self.until += len(sound) / RATE
        sound = np.concatenate([self._rest, sound])
        whole = len(sound) // WINDOW * WINDOW
        for begin in range(0, whole, WINDOW):
            window = sound[begin : begin + WINDOW]
            self._model.accept_waveform(window)
            self._levels.append(10.0 * math.log10(float(np.square(window).mean()) + 1e-12))
            self._count += 1
            if not self._model.is_speech_detected():
                self._since = None
            elif self._since is None:
                self._since = max(self._count - _windows(SPOKEN_S) - 2, 0)
        self._rest = sound[whole:]
        phrases = []
        while not self._model.empty():
            phrase = self._model.front
            last = (phrase.start + len(phrase.samples)) // WINDOW - _windows(SILENT_S)  # слова сторож отдаёт с тишиной после них
            phrases += self._by_voice(phrase.start // WINDOW, last)
            self._model.pop()
        now = [] if self._since is None else self._by_voice(self._since, self._count)
        if now and now[-1].others_go_on:
            phrases += now
            self.forget(now[-1].last)
        return phrases

    def _by_voice(self, first: int, last: int) -> List[Said]:
        """Речь от окна до окна - по голосам: последним - самый громкий, а до него - кто говорил тише."""
        skipped, edge = self._count - len(self._levels), _windows(EDGE_S)
        first = max(first, skipped)
        last = max(last, first + 1)  # короткую после двенадцати секунд речи без пауз сторож отдаёт почти без тишины
        levels = np.array(self._levels)[first - skipped : last - skipped]
        begin, end = _loudest(levels)
        begin = _quiet_beginning(levels, begin)
        clear = _loud(levels) >= CLEAR_DB
        others_before = clear and begin - edge >= _windows(BEFORE_S) and _loud(levels[: begin - edge]) >= VOICE_DB
        others_after = clear and len(levels) - end >= _windows(ASIDE_S) and _loud(levels[end:]) >= VOICE_DB
        quieter = self._by_voice(first, first + begin - edge) if others_before else []
        began = self._zero + (first + begin - edge if others_before else first) * WINDOW / RATE
        ended = self._zero + (first + end + edge if others_after else last) * WINDOW / RATE
        room = ROOM_S[0] * (not others_before), ROOM_S[1] * (not others_after)
        return [*quieter, Said(began, ended, began - room[0], ended + room[1])]

    @property
    def speaking(self) -> bool:
        """Говорят ли прямо сейчас."""
        return bool(self._model.is_speech_detected())


class Speech:
    """Речь из фраз: паузы короче :data:`PAUSE_S` её не рвут."""

    def __init__(self) -> None:
        self._ended: Optional[float] = None

    def said(self, ended: float) -> None:
        """Договорили фразу."""
        self._ended = ended

    def over(self, now: float, speaking: bool) -> bool:
        """Кончилась ли речь; говорит об этом один раз."""
        if self._ended is None or speaking or now - self._ended < PAUSE_S:
            return False
        self._ended = None
        return True


__all__ = ["LONGEST_S", "MODEL", "OWN_LOUD", "OWN_PCM", "PAUSE_S", "RATE", "ROOM_S", "SPEAKING_TOPIC", "TOPIC", "Said", "Speech", "SpeechWatch"]

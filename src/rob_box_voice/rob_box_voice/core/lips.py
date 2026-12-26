"""Губы под речь: какая гласная звучит в каждом окне огибающей и где губы сомкнуты (ADR-0150 §5.5.4).

Слово Шифу 26.12.2026: «понравилось, как он анимирует под речь ртом … надо, чтоб у нас было также вживую». Лицо умеет
рисовать рот по гласной (``SpeechEnvelope.vowel_hint``), но поле было пустым: рот на любом слове открывался буквой «А».

Гласную берём из текста реплики, а не на слух: по одному окну «о» от «а» не отличить и в половине случаев. Звук говорит
только, когда какая буква звучит. Буквы идут по порядку, поэтому задача — самый похожий путь по ним (Витерби): каждый
кадр в 20 мс — та же буква, следующая или через одну. Насколько кадр похож на букву, знает :class:`LipModel` — средний
спектр и громкость тринадцати классов звуков; у Химеры и у голосов провайдеров модели свои. Реплика приходит кусками
(поток MiniMax): :class:`Lips` помнит, на чём остановилась, продолжает и пересматривает конец прошлого куска.

Проверено 26.12.2026. У Химеры движок отдаёт настоящие губы: гласная верна в 85 % кадров песен, которых модель не
видела. У восьми голосов MiniMax и Яндекса начала слов сверены с распознавателем речи: 83 % — не дальше 0,2 с. Потоком,
кусками по секунде, губы те же в 97 % окон. Секунда речи считается на Sound Pi за 3 мс.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from functools import lru_cache
from importlib import resources
from types import MappingProxyType
from typing import Any, List, Mapping, NamedTuple, Optional, Sequence, Tuple

import numpy as np

#: Коды ``SpeechEnvelope.vowel_hint``: 0 — нет, 1 — А, 2 — О, 3 — Э, 4 — У, 5 — И и Ы, 6 — губы сомкнуты.
QUIET, SHUT = 0, 6
VOWEL_CODES: Mapping[str, int] = MappingProxyType({"A": 1, "O": 2, "E": 3, "U": 4, "I": 5, "Y": 5})
#: Классы звуков: гласные, «м», «п» и «б», «н», шумные, взрывные, плавные, тишина.
CLASSES = "AOUEIYmbnstl_"
SILENCE, CLOSED = "_", "mb"
#: Буква → класс. Мягкость и твёрдость губам безразличны, латиница — как в чужом слове.
LETTERS: Mapping[str, str] = MappingProxyType({
    letter: kind for letters, kind in (
        ("аяa", "A"), ("оёo", "O"), ("уюu", "U"), ("эеe", "E"), ("иiy", "I"), ("ы", "Y"), ("мm", "m"), ("пбpb", "b"),
        ("нn", "n"), ("сшщчцжзхфszcxfhj", "s"), ("ткдгtdkgq", "t"), ("лрйвlrwv", "l")) for letter in letters})
#: Сколько стоит пропустить звук: гласную — дорого, пауза на пробеле — даром, на точке она почти всегда есть.
_VOWEL_SKIP, _CONSONANT_SKIP, _STOP_SKIP, _COMMA_SKIP = 6.0, 3.0, 3.0, 0.5
_STOPS, _COMMAS = ".!?…\n", ",;:—–"
#: Вероятность, что в следующем кадре звук тот же (логарифм).
_STAY: Mapping[str, float] = MappingProxyType({
    **dict.fromkeys(VOWEL_CODES, -0.35), "m": -0.5, "b": -0.6, "n": -0.5, "s": -0.4, "t": -0.7, "l": -0.7,
    SILENCE: -0.05})
#: Вес сходства кадра с буквой против длительности: полосы спектра повторяют друг друга, и без веса гласная тянулась бы
#: за счёт соседних букв.
_WEIGHT = 0.25
#: Путь, который хуже лучшего на столько, уже не догонит: буквы реплики далеко впереди не считаются.
_BEAM = 25.0
#: Кадр: шаг и окно, секунд; полосы спектра от и до, Гц.
HOP_S, SPAN_S = 0.02, 0.04
_LOW_HZ, _HIGH_HZ = 120.0, 4600.0
#: Кадр тише громкого на столько дБ — уже не форма звука, а шум: судим только по громкости.
_HEARD_DB = (-45.0, -25.0)
#: Сомкнутые губы держим не короче двух окон огибающей: одно при 25 кадрах в секунду не видно.
_SHUT_WINDOWS = 2
#: Столько прошлого звука следующий кусок пересматривает: поток приходит в 3–6 раз быстрее, чем звучит.
LOOK_BACK_S = 2.0
#: Пауза короче стольких кадров рот не закрывает: это стык слов.
_PAUSE_FRAMES = 4


class _Sound(NamedTuple):
    """Звук реплики: класс, во что обойдётся пропуск, и может ли он звучать как «а» («о» без ударения)."""

    kind: str
    skip: float
    open_too: bool = False
    more: bool = False  # вторая половина той же гласной


def sounds_of(text: str) -> List[_Sound]:
    """Звуки текста по порядку; гласная — два состояния подряд, то есть не короче двух кадров. Нет ни одной буквы —
    пусто."""
    out = [_Sound(SILENCE, 0.0)]
    for letter in text.lower():
        kind = LETTERS.get(letter, "")
        if kind in VOWEL_CODES:
            out += [_Sound(kind, _VOWEL_SKIP, letter in "оo"), _Sound(kind, _CONSONANT_SKIP, letter in "оo", True)]
        elif kind:
            out.append(_Sound(kind, _CONSONANT_SKIP))
        elif letter in _STOPS or letter in _COMMAS or letter.isspace():
            cost = _STOP_SKIP if letter in _STOPS else _COMMA_SKIP if letter in _COMMAS else 0.0
            if out[-1].kind == SILENCE:
                out[-1] = _Sound(SILENCE, max(cost, out[-1].skip))
            else:
                out.append(_Sound(SILENCE, cost))
    if len(out) == 1:
        return []
    return out if out[-1].kind == SILENCE else [*out, _Sound(SILENCE, 0.0)]


@dataclass(frozen=True)
class LipModel:
    """Средний спектр классов (полосы без громкости), его общий разброс и громкость классов, дБ от громкой речи."""

    shapes: np.ndarray  # класс × полоса
    spread: np.ndarray  # полоса
    levels: np.ndarray
    level_spread: np.ndarray

    @classmethod
    def of(cls, rows: Mapping[str, Any]) -> "LipModel":
        return cls(np.array([rows["shapes"][kind] for kind in CLASSES]), np.array(rows["spread"]),
                   np.array([rows["levels"][kind] for kind in CLASSES]),
                   np.array([rows["level_spread"][kind] for kind in CLASSES]))

    def scores(self, shape: np.ndarray, level: np.ndarray) -> np.ndarray:
        """Кадр × класс: насколько похож."""
        seen, known = shape / self.spread, self.shapes / self.spread
        near = seen @ known.T - 0.5 * ((seen ** 2).sum(axis=1)[:, None] + (known ** 2).sum(axis=1)[None])
        quiet, loud = _HEARD_DB
        heard = np.clip((level - quiet) / (loud - quiet), 0.0, 1.0)[:, None]
        apart = (level[:, None] - self.levels[None]) / self.level_spread[None]
        return _WEIGHT * (heard * np.maximum(near, -40.0) - 0.5 * apart ** 2 - np.log(self.level_spread)[None])


@lru_cache(maxsize=None)
def lip_model(provider: str = "") -> LipModel:
    """Модель голоса из ``data/lip_model.json`` (собирает ``scripts/voice_bench/lip_model.py``): у Химеры своя, у
    остальных провайдеров — общая."""
    rows = json.loads(resources.files(__package__).joinpath("data/lip_model.json").read_text("utf-8"))
    return LipModel.of(rows.get(provider) or rows["voices"])


@lru_cache(maxsize=4)
def _bands(size: int, rate: int, count: int) -> np.ndarray:
    """Полосы равной ширины на слух (мел): частота × полоса. Верх поднят, как у предыскажения речи."""
    frequency = np.arange(size // 2 + 1) * rate / size
    mel, edges = (2595 * np.log10(1 + np.asarray(hz) / 700) for hz in (frequency, (_LOW_HZ, _HIGH_HZ)))
    marks = np.linspace(edges[0], edges[1], count + 2)
    rising = (mel[None] - marks[:-2, None]) / (marks[1:-1, None] - marks[:-2, None])
    falling = (marks[2:, None] - mel[None]) / (marks[2:, None] - marks[1:-1, None])
    return (np.clip(np.minimum(rising, falling), 0.0, None) * (frequency / 1000.0) ** 2).T


def features(samples: np.ndarray, rate: int, count: int) -> Tuple[np.ndarray, np.ndarray]:
    """Кадры по 20 мс: форма спектра в ``count`` полосах, без громкости, и громкость, дБ."""
    hop, span = int(rate * HOP_S), int(rate * SPAN_S)
    frames = -(-len(samples) // hop)
    padded = np.zeros(frames * hop + 2 * span, dtype=np.float32)
    padded[span // 2: span // 2 + len(samples)] = samples
    cut = padded[(np.arange(frames) * hop + hop // 2)[:, None] + np.arange(span)[None]]
    level = 10 * np.log10(np.mean(cut ** 2, axis=1) + 1e-10)
    power = np.abs(np.fft.rfft(cut * np.hanning(span).astype(np.float32), axis=1)) ** 2
    shape = np.log(power @ _bands(span, rate, count) + 1e-9)
    return shape - shape.mean(axis=1, keepdims=True), level


class Lips:
    """Губы одной реплики. Текст известен сразу, звук приходит кусками: :meth:`codes` продолжает с того же места."""

    def __init__(self, text: str, model: Optional[LipModel] = None) -> None:
        self._sounds = sounds_of(text)
        self._model = model or lip_model()
        self._levels = np.zeros(0)  # громкость кадров, которые уже прозвучали: от неё считается «громко»
        size = len(self._sounds)
        #: Последние :data:`LOOK_BACK_S` секунд: их путь и форма, и гласная, которая держалась перед ними.
        self._back, self._shape = np.zeros((0, size), dtype=int), np.zeros((0, self._model.shapes.shape[1]))
        self._last = QUIET
        self.again = 0  # сколько прошлых окон :meth:`codes` пересмотрел
        #: Счёт пути, который кончается в каждом звуке; два пустых места впереди — чтобы сдвиги не проверяли край.
        self._best = np.full(size + 2, -np.inf)
        kinds = [CLASSES.index(sound.kind) for sound in self._sounds]
        self._kinds = np.array(kinds, dtype=int)
        self._open_too = np.array([sound.open_too for sound in self._sounds], dtype=bool)
        self._letters = np.cumsum([not sound.more for sound in self._sounds])
        self._stay = np.array([_STAY[sound.kind] for sound in self._sounds])
        move = np.log1p(-np.exp(self._stay)) if size else np.zeros(0)
        self._step = np.concatenate([[-np.inf] * 2, move])
        self._jump = np.concatenate([[-np.inf] * 2, move[:-1] - [sound.skip for sound in self._sounds[1:]], [-np.inf]])

    def codes(self, audio: Any, rate: int, window_ms: int) -> List[int]:
        """Коды окон по ``window_ms``: сначала :attr:`again` прошлых окон заново, затем окна этого куска. Какая буква
        звучала в конце прошлого куска, видно только по следующему. Букв в тексте нет — пусто."""
        samples = np.asarray(audio, dtype=np.float32)
        samples = samples[:, 0] if samples.ndim > 1 else samples
        self.again = 0
        if not self._sounds or not samples.size:
            return []
        shape, level = features(samples, rate, self._model.shapes.shape[1])
        self._levels = np.concatenate([self._levels, level])
        steps = self._follow(self._model.scores(shape, level - np.percentile(self._levels, 95)))
        back, shape = np.concatenate([self._back, steps]), np.concatenate([self._shape, shape])
        codes, held = self._shapes(_way(back, int(self._best[2:].argmax())), shape)
        frames = max(1, round(window_ms / 1000 / HOP_S))
        self.again, odd = divmod(len(self._shape), frames)
        rest = max(0, len(codes) - round(LOOK_BACK_S / HOP_S))
        self._back, self._shape, self._last = back[rest:], shape[rest:], held[rest - 1] if rest else self._last
        return windows(codes[odd:], frames, self.again + -(-len(samples) // max(1, int(rate * window_ms / 1000))))

    def _follow(self, scores: np.ndarray) -> np.ndarray:
        """Счёт путей по кадрам куска; ответ — для каждого кадра и звука, на сколько звуков назад был прошлый кадр."""
        emitted = scores[:, self._kinds]
        emitted = np.where(self._open_too[None], np.maximum(emitted, scores[:, [0]]), emitted)
        size, best = len(self._sounds), self._best
        back = np.zeros(emitted.shape, dtype=int)
        for frame, seen in enumerate(emitted):
            alive = np.flatnonzero(best > best.max() - _BEAM)
            if not alive.size:  # самый первый кадр реплики: тишина или сразу первый звук
                best[2:4] = seen[0], seen[1] - self._sounds[0].skip
                continue
            first, last = alive[0] - 2, min(size, alive[-1] + 1)
            ways = np.stack([best[first + 2: last + 2] + self._stay[first:last],
                             best[first + 1: last + 1] + self._step[first + 1: last + 1],
                             best[first:last] + self._jump[first:last]])
            choice = ways.argmax(axis=0)
            back[frame, first:last] = choice
            fresh = np.full(size + 2, -np.inf)
            fresh[first + 2: last + 2] = ways[choice, np.arange(last - first)] + seen[first:last]
            best = fresh
        self._best = best
        return back

    def _shapes(self, path: np.ndarray, shape: np.ndarray) -> Tuple[List[int], List[int]]:
        """``(код, гласная, которая держится)`` каждого кадра: на согласных — прежняя, в долгой паузе — тишина."""
        codes: List[int] = []
        held: List[int] = []
        last = self._last
        for start, end in _runs(self._letters[path]):
            sound = self._sounds[path[start]]
            if sound.kind in VOWEL_CODES:
                last = self._vowel(sound, shape[start:end])
            elif sound.kind == SILENCE and end - start >= _PAUSE_FRAMES:
                last = QUIET
            codes += [SHUT if sound.kind in CLOSED else last] * (end - start)
            held += [last] * (end - start)
        return codes, held

    def _vowel(self, sound: _Sound, shape: np.ndarray) -> int:
        """«О», которое звучит как «а», — «а»."""
        if sound.open_too:
            open_shape, round_shape = self._model.shapes[0], self._model.shapes[1]
            nearer = [(((shape - known) / self._model.spread) ** 2).sum() for known in (open_shape, round_shape)]
            return VOWEL_CODES["A" if nearer[0] < nearer[1] else "O"]
        return VOWEL_CODES[sound.kind]


def windows(codes: Sequence[int], frames: int, count: int) -> List[int]:
    """Кадры → ``count`` окон по ``frames`` кадров: сомкнутые губы важнее гласной, гласная — тишины."""
    rows = [codes[at * frames: (at + 1) * frames] or [QUIET] for at in range(count)]
    return _held([SHUT if SHUT in row else max(row, key=lambda code: (code != QUIET, row.count(code))) for row in rows])


def _way(back: np.ndarray, place: int) -> np.ndarray:
    """Звук каждого кадра: от последнего (``place``) назад по шагам ``back``."""
    path = np.zeros(len(back), dtype=int)
    for frame in range(len(back) - 1, -1, -1):
        path[frame] = place
        place = max(0, place - back[frame, place])
    return path


def _runs(letters: np.ndarray) -> List[Tuple[int, int]]:
    """Отрезки кадров с одной буквой."""
    edges = np.flatnonzero(np.diff(letters)) + 1
    return list(zip([0, *edges.tolist()], [*edges.tolist(), len(letters)]))


def _held(codes: List[int]) -> List[int]:
    """Сомкнутые губы — не короче :data:`_SHUT_WINDOWS` окон: одинокое окно забирает следующее."""
    out = list(codes)
    at = 0
    while at < len(out):
        if out[at] != SHUT:
            at += 1
            continue
        end = at
        while end < len(out) and codes[end] == SHUT:
            end += 1
        while end - at < _SHUT_WINDOWS and end < len(out):
            out[end] = SHUT
            end += 1
        at = max(end, at + 1)
    return out


__all__ = ["CLASSES", "LETTERS", "LipModel", "Lips", "QUIET", "SHUT", "VOWEL_CODES", "features", "lip_model",
           "sounds_of", "windows"]

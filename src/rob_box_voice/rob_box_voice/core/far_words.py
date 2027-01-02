"""Чьи слова в куске от уха: того, кто позвал робота, или телевизора в углу (#7419).

Ухо режет куски по громкости (``core/far_speech.py``), но телевизор пауз не ждёт: между последним словом просьбы и его словом бывает десятая
доля секунды, и в кусок попадает и то и другое - «салют включи робот кто сегодня приходил», «робот который час любимая дочь переведи».
Распознавание говорит, когда прозвучала каждая буква, а звук - насколько громко, и чужое слово видно само: сцена из колонки перед роботом,
просьба на 12 дБ громче телевизора - слова просьбы -37…-46 дБ, его - -48…-62.

Слова порознь обманывают: «на три» в конце просьбы сказаны не громче телевизора, а он выкрикивает первое слово. Поэтому решает сумма по всем
словам дальше (:func:`_others_begin`) и пауза: вплотную друг за другом говорит один человек, и чужими такие слова считаем, только когда тихих
набралось три. Стенд с телевизором и две сцены у робота - ``docs/dialog/far_speech.md``.
"""

from __future__ import annotations

from typing import List, NamedTuple, Optional, Sequence, Tuple

import numpy as np

from rob_box_voice.core.phrase_end import CALL_NAMES, asks, call_in

RATE = 16000
#: Громкость меряем такими отрезками, с. Громкость слова - та, громче которой оно звучало столько, с.
FRAME_S, WORD_FOR_S = 0.01, 0.15
#: Тише этого, дБ, не бывает: слово на самом краю куска, и звука у него нет.
SILENT_DB = -120.0
#: Слово звучит дольше, чем горят его буквы, на столько до первой и после последней, с.
BEFORE_S, AFTER_S = 0.06, 0.12
#: Человек громче остальных меньше чем на столько, дБ, - по громкости их не разделить.
LOUDER_DB = 6.0
#: Насколько одно слово может склонить решение, дБ; пауза короче :data:`PAUSE_S` - что оба слова сказал один человек.
WORD_DB, SAME_DB, PAUSE_S = 6.0, 12.0, 0.3
#: По скольким словам меряем голос того, кто зовёт: имя и два за ним. Договаривает без имени он же, если слова громче середины вместе хотя бы на
#: столько, дБ: одно громкое слово телевизора - не он.
VOICE_WORDS, HIS_DB = 3, 3.0


class Word(NamedTuple):
    """Слово: когда прозвучало от начала куска, с, и насколько громко, дБ."""

    text: str
    began: float
    ended: float
    loud: float


class Mine(NamedTuple):
    """Слова, сказанные роботу: они сами и громкость голоса, дБ."""

    words: List[Word]
    loud: float

    @property
    def text(self) -> str:
        return " ".join(word.text for word in self.words)


def levels(pcm: bytes) -> np.ndarray:
    """Громкость звука (PCM16 моно) по сотым долям секунды, дБ."""
    size = int(FRAME_S * RATE)
    sound = np.frombuffer(pcm, "<i2").astype(np.float32) / 32768.0
    frames = sound[: len(sound) // size * size].reshape(-1, size)
    return 10.0 * np.log10(np.square(frames).mean(axis=1) + 10.0 ** (SILENT_DB / 10.0))


def spoken(letters: Sequence[Tuple[str, float]], loud: np.ndarray) -> List[Word]:
    """Слова по буквам распознавания и громкости куска (:func:`levels`). Имя робота, приклеенное к чужому хвосту, - отдельным словом."""
    words: List[List[Tuple[str, float]]] = [[]]
    for token, at in letters:
        if token[:1] in (" ", "\u2581") and words[-1]:
            words.append([])
        words[-1] += [(letter, at) for letter in token.strip(" \u2581")]
    found = []
    for word in filter(None, words):
        text = "".join(letter for letter, _ in word)
        name = next((name for name in CALL_NAMES if text.endswith(name)), text)
        cut = len(word) - len(name)
        found += [part for part in (word[:cut], word[cut:]) if part]
    return [_word(part, loud) for part in found]


def _word(letters: Sequence[Tuple[str, float]], loud: np.ndarray) -> Word:
    began, ended = letters[0][1], letters[-1][1]
    heard = np.sort(loud[max(int((began - BEFORE_S) / FRAME_S), 0) : int((ended + AFTER_S) / FRAME_S) + 1])
    top = heard[-min(int(WORD_FOR_S / FRAME_S), len(heard))] if len(heard) else SILENT_DB
    return Word("".join(letter for letter, _ in letters), began, ended, float(top))


def call(words: Sequence[Word], wake_words: Sequence[str], others: Optional[float]) -> Optional[Mine]:
    """Просьба, с которой позвали робота; не звали - ``None``. ``others`` - насколько громко говорят другие, дБ; никто - ``None``, и слова
    перед именем - его же: «музыку, робот, выключи»."""
    named = [place for place, word in enumerate(words) if word.text.endswith(CALL_NAMES)]
    for place in named or [0]:  # «робби», «робон»: имя, услышанное не так, узнаём только первым
        loud = max(one.loud for one in words[place : place + VOICE_WORDS])
        his, rest = _his(words, place, _between(loud, others)), list(words[place + 1 :])
        if his[-1] is words[place] and asks([one.text for one in rest]):
            his += rest  # просьбу от имени не отрезаем, как бы тихо её ни сказали
        said = call_in(" ".join(one.text for one in his), wake_words)
        if said:
            return Mine(his if others is None else his[len(his) - len(said.split()) :], loud)
    return None


def goes_on(words: Sequence[Word], loud: float, others: Optional[float]) -> List[Word]:
    """Слова того, кто звал робота голосом ``loud``, дБ; говорят только другие - пусто."""
    middle = _between(loud, others)
    his = _his(words, max(range(len(words)), key=lambda number: words[number].loud), middle)
    return his if -_quiet(his, middle).sum() >= HIS_DB else []


def _between(loud: float, others: Optional[float]) -> float:
    """Громкость, с которой слово уже не его, а чужое, дБ."""
    return -np.inf if others is None or loud - others < LOUDER_DB else (loud + others) / 2.0


def _his(words: Sequence[Word], place: int, middle: float) -> List[Word]:
    """Слова того, кто сказал слово ``place``: вперёд и назад от него, пока не заговорили другие."""
    last = place + 1 + _others_begin(words[place:], middle)
    first = place - _others_begin([Word(one.text, -one.ended, -one.began, one.loud) for one in reversed(words[: place + 1])], middle)
    return list(words[first:last])


def _quiet(words: Sequence[Word], middle: float) -> np.ndarray:
    """Насколько каждое слово тише середины, дБ; громкое - меньше нуля."""
    return np.clip([middle - word.loud for word in words], -WORD_DB, WORD_DB)


def _others_begin(words: Sequence[Word], middle: float) -> int:
    """Сколько слов после первого - ещё его. Сменился говорящий там, где дальше всего тише: тихие слова - за, громкие - против."""
    quiet = _quiet(words, middle)
    best, most = len(words) - 1, 0.0
    for cut in range(1, len(words)):
        together = words[cut].began - words[cut - 1].ended <= PAUSE_S
        score = quiet[cut:].sum() - SAME_DB * together
        if score > most:
            best, most = cut - 1, score
    return best


__all__ = ["Mine", "Word", "call", "goes_on", "levels", "spoken"]

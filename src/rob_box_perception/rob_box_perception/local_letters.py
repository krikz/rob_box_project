"""local_letters.py - ответ читающей сети → слова (#7610, п. 4) - без ROS и без самой сети.

Сеть PP-OCRv5 для каждого узкого столбца строки отдаёт вероятности пятисот знаков. Буквы из них собирает код:

* :class:`Letters` складывает виды одной буквы: «О» русскую, латинскую, строчную и ноль на табличке не отличить, и
  вероятность делится между ними. Сначала - какая буква, потом - какой её вид;
* :class:`WordList` - русские слова (1,5 млн форм, MIT). Слова нет - берём из почти столь же вероятных прочтений то,
  что в словаре есть: «РАВОТА» - «РАБОТА». Имён и новых слов он не знает, поэтому решает, только когда спор близкий;
* :func:`tidy` - одна азбука в слове, цифры среди цифр, один регистр;
* :class:`Speller` - всё вместе: строка текстом и доля букв, в которых уверены. Буква без уверенности - «?».

Экзамен - docs/research/2027-01-01-signs-without-internet.md.
"""

from __future__ import annotations

import math
import re
import zlib
from pathlib import Path
from typing import Container, Dict, Iterable, Iterator, List, NamedTuple, Sequence, Tuple, Union

import numpy as np

from .read_agree import UNREAD, letter_of

#: Знаки, которые бывают на табличках в России. Сеть знает ещё греческие, старые и математические: «каφе», «стоj».
KNOWN_SIGNS = frozenset(
    ["", " "]
    + list("АБВГДЕЁЖЗИЙКЛМНОПРСТУФХЦЧШЩЪЫЬЭЮЯабвгдеёжзийклмнопрстуфхцчшщъыьэюя")
    + list("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789")
    + list("!\"#%&'()*+,-./:;<=>?@[]_{}\\|~°±×№₽$€©®™«»“”„‘’–—…•·²³½¼→←↑↓")
)
#: Букве верим от такой вероятности, иначе на её месте «?».
SURE_LETTER = 0.55
#: Слово из словаря верно и с буквой похуже - до такой вероятности.
SURE_IN_WORD = 0.2
#: На сколько словарное прочтение может быть хуже лучшего (разность логарифмов) у слов из трёх букв, четырёх и длиннее.
WORD_MARGINS = {2: 0.5, 3: 0.5, 4: 1.0}
WORD_MARGIN = 1.5
#: Сколько прочтений слова держим и какие вероятности не смотрим.
BEAMS = 10
BEAM_LEAST = 0.01
#: Словарь читаем частями, байт: целиком он на минуту занял бы сотню мегабайт.
FILE_PART = 1 << 20
#: Со скольких букв слово пишем одним регистром и какая доля букв его решает.
CASE_FROM = 4
CASE_SHARE = 0.6

#: Цифра и буква, которые на табличке пишут одинаково.
_DIGIT_TWINS = {"о": "0", "з": "3", "б": "6"}
#: Русские буквы, у которых есть латинский двойник, и он сам.
_TWINS = dict(zip("АВЕКМНОРСТУХЬаеорсухкь", "ABEKMHOPCTYXbaeopcyxkb"))
_TO_LATIN = str.maketrans(_TWINS)
_TO_RUSSIAN = str.maketrans({latin: russian for russian, latin in _TWINS.items()})
_ONLY_LATIN = frozenset("DFGIJLNQRSUVWZdfghijlmnqrstuvwz")
#: Подряд идущие буквы и цифры слова; «О», «З» и «б» среди них - и то и другое.
_RUNS = re.compile(r"[^\W_]+")
_TO_DIGIT = str.maketrans("ОоOoЗзб", "0000336")
_TO_LETTER = str.maketrans("036", "ОЗб")
_EITHER = frozenset("ОоOoЗзб036")
#: «Касса N2»: знака номера сеть почти не пишет.
_NUMBER = re.compile(r"(?:\bN|№)[oоeе]?[. ]*(?=\d)")
#: «М3х12», «20х30»: вокруг «х» между цифрами - цифры.
_SIZES = re.compile(r"\b([МM]?)([\dЗзОоб]+)([хx×*])([\dЗзОоб]+)")
#: «Этаж3»: пробел перед числом сеть теряет.
_WORD_AND_NUMBER = re.compile(r"([^\W\d_]{3,}?)(\d+)")
#: Слова с нынешних табличек, которых словарь ещё не знает.
MODERN_WORDS = """
автомойка бургер вайфай венткамера видеонаблюдение гипермаркет зоотовары каршеринг коворкинг маркетплейс медиа
минимаркет мкад оао онлайн офлайн ооо пао роллы санитайзер серфинг фитнес хозтовары хостел шаверма шиномонтаж
электрощитовая
""".split()


def face_of(sign: str) -> str:
    """Буква без вида: регистр, похожие латинские и похожие цифры не различаем; знаки - как есть. Строчная «b» похожа на
    «ь», а не на «В»."""
    face = "ь" if sign == "b" else letter_of(sign) or sign
    return _DIGIT_TWINS.get(face, face)


class Letter(NamedTuple):
    """Знак строки: каким написан, какая это буква без вида, насколько уверены, какие столбцы ответа сети занял."""

    sign: str
    face: str
    sure: float
    start: int
    stop: int


class Letters:
    """Алфавит читающей сети."""

    def __init__(self, signs: Sequence[str]) -> None:
        #: Нулевой знак сети - «пусто», последний - пробел.
        self._signs = ["", *signs, " "]
        looks: Dict[str, List[int]] = {}
        for index, sign in enumerate(self._signs):
            if sign in KNOWN_SIGNS:
                looks.setdefault(face_of(sign), []).append(index)
        self.faces = list(looks)
        self._looks = list(looks.values())
        # Столбцы ответа переставляем так, чтобы виды одной буквы шли подряд.
        self._order = [index for same in self._looks for index in same]
        self._starts = np.cumsum([0] + [len(same) for same in self._looks[:-1]])

    def odds(self, answer: np.ndarray) -> np.ndarray:
        """Ответ сети по знакам → вероятности букв без вида."""
        if answer.shape[1] != len(self._signs):
            raise ValueError(f"сеть знает {answer.shape[1]} знаков, в алфавите {len(self._signs)}")
        faces = np.add.reduceat(answer[:, self._order], self._starts, axis=1)
        return faces / np.maximum(faces.sum(axis=1, keepdims=True), 1e-9)

    def best(self, answer: np.ndarray, odds: np.ndarray) -> List[Letter]:
        """Самое вероятное прочтение: повтор буквы в соседних столбцах - одна буква."""
        winners = odds.argmax(axis=1)
        edges = [0, *(np.flatnonzero(np.diff(winners)) + 1).tolist(), len(winners)]
        written = []
        for start, stop in zip(edges, edges[1:]):
            winner = int(winners[start])
            if self.faces[winner]:
                same = self._looks[winner]
                look = same[int(answer[start:stop, same].sum(axis=0).argmax())]
                sure = float(odds[start:stop, winner].max())
                written.append(Letter(self._signs[look], self.faces[winner], sure, start, stop))
        return written


class WordList:
    """Русские слова буквами без вида; вместо самих слов - их суммы: 6 МБ вместо полутора сотен."""

    def __init__(self, words: Iterable[bytes]) -> None:
        self._sums = np.unique(np.fromiter(map(zlib.crc32, words), dtype=np.uint32))

    @classmethod
    def of(cls, words: Iterable[str]) -> "WordList":
        """Из обычных слов."""
        return cls(map(_bare, words))

    @classmethod
    def from_file(cls, path: Union[str, Path], more: Sequence[str] = MODERN_WORDS) -> "WordList":
        """Из файла ``danakt/russian-words``: слово на строке, cp1251. Слов полтора миллиона, читаем частями."""
        table = bytes.maketrans(_ALPHABET.encode(_CP1251), _bare(_ALPHABET))

        def words() -> Iterator[bytes]:
            yield from map(_bare, more)
            with open(path, "rb") as file:
                while lines := file.readlines(FILE_PART):
                    yield from b"".join(lines).translate(table).split()

        return cls(words())

    def __contains__(self, word: object) -> bool:
        """Есть ли слово; ``word`` - буквами без вида."""
        wanted = np.uint32(
            zlib.crc32(str(word).encode(_CP1251, "replace"))
        )  # другой тип - и numpy перепишет весь массив
        place = int(self._sums.searchsorted(wanted))
        return place < len(self._sums) and self._sums[place] == wanted


_CP1251 = "cp1251"
_ALPHABET = "АБВГДЕЁЖЗИЙКЛМНОПРСТУФХЦЧШЩЪЫЬЭЮЯабвгдеёжзийклмнопрстуфхцчшщъыьэюя"


def _bare(word: str) -> bytes:
    return "".join(map(face_of, word)).encode(_CP1251, "replace")


#: Прочтения слова: буквы → логарифмы вероятностей, что строка кончилась пустым столбцом и что буквой.
_State = Dict[str, Tuple[float, float]]
_NEVER = -math.inf


def readings(odds: np.ndarray, faces: Sequence[str]) -> List[Tuple[float, str]]:
    """Прочтения слова от самого вероятного: логарифм вероятности и буквы (лучевой поиск по столбцам)."""
    state: _State = {"": (0.0, _NEVER)}
    for column in odds:
        likely = [(faces[index], math.log(column[index])) for index in np.flatnonzero(column > BEAM_LEAST)]
        longer = _one_column(state, [(face, chance) for face, chance in likely if not face or face.isalnum()])
        state = dict(sorted(longer.items(), key=lambda item: _either(*item[1]), reverse=True)[:BEAMS])
    return sorted(((_either(*ends), text) for text, ends in state.items()), reverse=True)


def _one_column(state: _State, likely: Sequence[Tuple[str, float]]) -> _State:
    """Прочтения после ещё одного столбца; ``likely`` - его буквы («» - пусто) и логарифмы их вероятностей."""
    following: _State = {}

    def add(text: str, empty: float = _NEVER, letter: float = _NEVER) -> None:
        was = following.get(text, (_NEVER, _NEVER))
        following[text] = (_either(was[0], empty), _either(was[1], letter))

    for text, (empty, letter) in state.items():
        for face, chance in likely:
            if not face:
                add(text, empty=_either(empty, letter) + chance)
            elif text.endswith(face):  # та же буква дальше - или вторая такая же после пустого столбца
                add(text, letter=letter + chance)
                add(text + face, letter=empty + chance)
            else:
                add(text + face, letter=_either(empty, letter) + chance)
    return following


def _either(one: float, other: float) -> float:
    """Логарифм суммы вероятностей."""
    high, low = max(one, other), min(one, other)
    return high if low == -math.inf else high + math.log1p(math.exp(low - high))


class Speller:
    """Строка: ответ сети → текст и доля уверенных букв."""

    def __init__(self, letters: Letters, words: Container[str] = ()) -> None:
        self._letters = letters
        self._words = words

    def spell(self, answer: np.ndarray) -> Tuple[str, float]:
        """Текст строки; букв в ней нет - пусто и ноль."""
        answer = answer.reshape(answer.shape[-2:])
        odds = self._letters.odds(answer)
        written = self._letters.best(answer, odds)
        text, sure, total, index = [], 0, 0, 0
        while index < len(written):
            stop = index
            while stop < len(written) and written[stop].sign.isalnum():
                stop += 1
            if stop == index:
                text.append(written[index].sign)
                index += 1
                continue
            word, certain = self._word(written[index:stop], odds)
            shown = [sign if known else UNREAD for sign, known in zip(word, certain)]
            tail = self._and_number(word)
            text += [*shown[:tail], " ", *shown[tail:]] if tail else shown
            sure, total, index = sure + sum(certain), total + len(certain), stop
        if not total:
            return "", 0.0
        line = re.sub(rf"\{UNREAD}+", UNREAD, "".join(text))
        return " ".join(line.split()), sure / total

    def _word(self, written: Sequence[Letter], odds: np.ndarray) -> Tuple[str, List[bool]]:
        """Слово и в каких его буквах уверены."""
        signs = "".join(letter.sign for letter in written)
        certain = [letter.sure >= SURE_LETTER for letter in written]
        if len(written) < 2 or not _may_be_russian(signs):
            return signs, certain
        face_word = "".join(letter.face for letter in written)
        if face_word in self._words:
            enough = all(letter.sure >= SURE_IN_WORD for letter in written)
            return signs, [True] * len(written) if enough else certain
        found = self._from_list(
            readings(odds[max(0, written[0].start - 1) : written[-1].stop + 1], self._letters.faces)
        )
        return (_like(found, signs), [True] * len(found)) if found else (signs, certain)

    def _and_number(self, signs: str) -> int:
        """Сколько букв до числа, к которому слово приклеилось: «Этаж3»; не тот случай - ноль."""
        parts = _WORD_AND_NUMBER.fullmatch(signs)
        known = parts is not None and "".join(map(face_of, parts.group(1))) in self._words
        return len(parts.group(1)) if parts is not None and known else 0

    def _from_list(self, variants: Sequence[Tuple[float, str]]) -> str:
        """Словарное слово среди прочтений, почти столь же вероятных, как лучшее; нет - пусто."""
        best = variants[0][0] if variants else 0.0
        for odds, text in variants:
            if best - odds > WORD_MARGINS.get(len(text), WORD_MARGIN):
                continue
            if len(text) >= 2 and text in self._words:
                return text
        return ""


def _may_be_russian(signs: str) -> bool:
    """Слово, которое стоит искать в словаре: без цифр и почти без чисто латинских букв."""
    digits = any(char.isdigit() and char not in _EITHER for char in signs)
    return not digits and sum(char in _ONLY_LATIN for char in signs) <= 1


def _like(face_word: str, pattern: str) -> str:
    """Слово из словаря русскими буквами и в регистре прочитанного."""
    word = "".join({digit: letter for letter, digit in _DIGIT_TWINS.items()}.get(face, face) for face in face_word)
    capitals = sum(char.isupper() for char in pattern)
    if capitals >= CASE_SHARE * len(pattern):
        return word.upper()
    return word[:1].upper() + word[1:] if pattern[:1].isupper() else word


def scripts_of(text: str) -> Tuple[int, int]:
    """Сколько в тексте букв только русских и только латинских."""
    return sum(_is_russian(char) for char in text), sum(char in _ONLY_LATIN for char in text)


def _is_russian(char: str) -> bool:
    return ("а" <= char.lower() <= "я" or char in "Ёё") and char not in _TWINS


def tidy(text: str, russian: bool) -> str:
    """Слова одной азбукой, одним регистром, цифры среди цифр: «MAME» рядом с русскими строками - «МАМЕ», «194О» -
    «1940», а «Wi-Fi», «4К» и «ЩР-3» остаются. ``russian`` - чем писать слово, в котором у всех букв есть двойники."""
    words = (_tidy_word(_RUNS.sub(_digits_apart, _SIZES.sub(_sizes, word)), russian) for word in text.split())
    return _NUMBER.sub("№ ", " ".join(words))


def _sizes(match: "re.Match[str]") -> str:
    """«МЗх12» - «М3х12»: размер, если хоть одна цифра в нём точно цифра."""
    thread, first, by, second = match.groups()
    if not any(char.isdigit() and char not in _EITHER for char in first + second):
        return match.group()
    return thread + first.translate(_TO_DIGIT) + by + second.translate(_TO_DIGIT)


def _digits_apart(match: "re.Match[str]") -> str:
    """Буквы или цифры подряд: «ВА3А» - «ВАЗА», «О0» - «00»; «4К» - и то и другое, «TVK6» - не по-русски: остаются."""
    run = match.group()
    digits = any(char.isdigit() and char not in _EITHER for char in run)
    letters = any(char.isalpha() and char not in _EITHER for char in run)
    if digits and letters or run.isdigit() or run.isalpha() or _ONLY_LATIN.intersection(run):
        return run
    return run.translate(_TO_LETTER if letters else _TO_DIGIT)


def _tidy_word(word: str, russian: bool) -> str:
    ours, theirs = scripts_of(word)
    if ours or theirs:
        russian = ours >= theirs
    word = word.translate(_TO_RUSSIAN if russian else _TO_LATIN)
    letters = [char for char in word if char.isalpha()]
    capitals = sum(char.isupper() for char in letters)
    if len(letters) < CASE_FROM:  # «кВт» и «ГОСТ» так и пишут
        return word
    if capitals >= CASE_SHARE * len(letters):
        return word.upper()
    return word[:1] + word[1:].lower() if capitals <= (1.0 - CASE_SHARE) * len(letters) else word


__all__ = ["Letter", "Letters", "Speller", "WordList", "face_of", "readings", "scripts_of", "tidy"]

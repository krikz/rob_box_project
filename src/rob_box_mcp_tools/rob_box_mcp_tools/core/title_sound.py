"""Английское название, записанное русскими буквами: «с тейрвой ту хэвон» — «Stairway to Heaven» (#3609).

Распознавание пишет английские слова по-русски и режет их не там, поэтому пословный разбор (``engine.search``) их не
узнаёт. Здесь и услышанное, и каждое название архива — строка звуков без пробелов, а ближе всех то название, в которое
услышанное превращается самыми дешёвыми правками: «д» и «т», «а» и «о» путаются дёшево, лишняя согласная стоит дорого.

Как звучит английское слово, знает ``data/english_sounds.txt`` (словарь произношений CMUdict, собирает
``scripts/music/english_sounds.py``); слова там нет — по буквам. Кроме названий узнаются исполнители («депешмоут») и
заказы «исполнитель + название» в любом порядке («металлика энтер сэндман»).

Проверено 26.12.2026 синтезом и распознаванием с настройками робота: ``test_title_sound_3609.py``.
"""

from __future__ import annotations

import re
import unicodedata
from collections import Counter, defaultdict
from dataclasses import dataclass
from functools import lru_cache
from importlib.resources import files
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Set, Tuple

SOUNDS_FILE = "english_sounds.txt"
_VOWELS = frozenset("aeiou")
#: Русская буква → звук; «C», «S», «Z», «J» — ч, ш, ж, дж.
_RUSSIAN = {"а": "a", "б": "b", "в": "v", "г": "g", "д": "d", "е": "e", "ё": "o", "ж": "Z", "з": "z", "и": "i",
            "й": "i", "к": "k", "л": "l", "м": "m", "н": "n", "о": "o", "п": "p", "р": "r", "с": "s", "т": "t",
            "у": "u", "ф": "f", "х": "h", "ц": "ts", "ч": "C", "ш": "S", "щ": "S", "ы": "i", "э": "e", "ю": "iu",
            "я": "ia"}
#: Английские буквы → звуки, когда слова нет в словаре произношений.
_LETTERS = (("sch", "S"), ("tch", "C"), ("sh", "S"), ("ch", "C"), ("ph", "f"), ("th", "s"), ("ck", "k"), ("qu", "kv"),
            ("ee", "i"), ("oo", "u"), ("x", "ks"), ("c", "k"), ("q", "k"), ("w", "v"), ("y", "i"), ("j", "J"))
#: Числа, которые в названии произносят словом; больше — остаются цифрами.
_NUMBERS = ("zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten", "eleven", "twelve")
#: Цена замены звуков, которые распознавание путает: звонкая и глухая пара, th («з», «д», «с», «ф», «т»), гласные.
_NEAR: Dict[str, float] = {}
for _cost, _pairs in ((0.35, "bp dt gk zs ZS vf JC vu mn"), (0.5, "zd st sf zv tf JZ CS Jg Ct hg hk zf Jd"),
                      (0.3, "ao ei ae ou"), (0.5, "ai au eo iu eu io")):
    for _pair in _pairs.split():
        _NEAR[_pair] = _NEAR[_pair[::-1]] = _cost
#: Цена лишнего или потерянного звука: гласные, «х» и «р» («харт», «вотер») пропадают легко. Цифра («Sum 41») — тоже
#: звук: без неё имя другое.
_GAP = {sound: 0.45 if sound in _VOWELS else 0.5 if sound in "hr" else 0.9 for sound in
        "abdefghiklmnoprstuvzCJSZ0123456789"}
#: Согласные, которые друг с другом путаются, — одним знаком: по парам соседних отбираются названия для сверки.
_GROUP = {**dict.fromkeys("bpfv", "P"), **dict.fromkeys("dt", "T"), **dict.fromkeys("szCSZJ", "S"),
          **dict.fromkeys("gk", "K"), **dict.fromkeys("mn", "M"), "l": "L", "r": "R",
          **dict.fromkeys("0123456789", "N")}
#: Сколько названий с похожими согласными сверять по звукам.
TRIED = 120
#: Правок на звук, с которыми находке можно верить без модели: фраза из нескольких разных слов; одно слово («макарена»)
#: или его повтор («мани мани мани») — строже и не короче :data:`WORD_SOUNDS` звуков: короткие русские слова звучат как
#: чужие названия («луна» — «Loon»).
SURE = 0.12
SURE_WORD = 0.1
WORD_SOUNDS = 7
_WORD_RE = re.compile(r"[a-z']+|\d+|[а-яё]+")


@lru_cache(maxsize=1)
def _pronounced() -> Mapping[str, str]:
    """Как звучат английские слова архива: ``слово → звуки``."""
    lines = (files("rob_box_mcp_tools.data") / SOUNDS_FILE).read_text(encoding="utf-8").splitlines()
    return dict(line.split() for line in lines if line and not line.startswith("#"))


def _once(sound: str) -> str:
    """Удвоение не слышно: «хилл» и «hill»."""
    return re.sub(r"(.)\1+", r"\1", sound)


def _word_sound(word: str) -> str:
    if word.isdigit():
        return _word_sound(_NUMBERS[int(word)]) if int(word) < len(_NUMBERS) else word
    if not word.isascii():
        return "".join(_RUSSIAN.get(letter, letter if letter == "J" else "") for letter in word.replace("дж", "J"))
    sound = _pronounced().get(word)
    if sound is None:
        sound = word.replace("'", "")
        for letters, heard in _LETTERS:
            sound = sound.replace(letters, heard)
    return sound


def _words(name: str) -> List[str]:
    """Слова имени: латиница — без надстрочных знаков («Señorita»), кириллица — как есть («й» — не «и»)."""
    return _WORD_RE.findall("".join(letter if "а" <= letter <= "ё" else unicodedata.normalize("NFKD", letter)[:1]
                                    for letter in name.lower()))


def name_sound(name: str) -> str:
    """Звуки названия или услышанного: каждое слово — по своему письму, без пробелов и удвоений."""
    return _once("".join(map(_word_sound, _words(name))))


def _edits(left: str, right: str, limit: float) -> Optional[float]:
    """Цена правок, которыми ``left`` превращается в ``right``; не дешевле ``limit`` — ``None``."""
    row = [0.0]
    for sound in right:
        row.append(row[-1] + _GAP[sound])
    for heard in left:
        drop, above = _GAP[heard], row[0]
        row[0] = cheapest = above + drop
        for place, sound in enumerate(right, 1):
            cost = above if heard == sound else above + _NEAR.get(heard + sound, 1.0)
            above = row[place]
            cost = row[place] = min(cost, above + drop, row[place - 1] + _GAP[sound])
            if cost < cheapest:
                cheapest = cost
        if cheapest >= limit:
            return None
    return row[-1] if row[-1] < limit else None


def _pairs_of(sound: str) -> Set[str]:
    """Пары соседних согласных и первая из них: «сайлент найт» — SL, LM, MT, TM и «^S»."""
    body = [_GROUP[ch] for ch in sound if ch in _GROUP]
    return {a + b for a, b in zip(body, body[1:])} | {"^" + first for first in body[:1]}


@dataclass(frozen=True)
class SoundName:
    """Что названо: ``title`` и ``artist`` — как в архиве (одно из них может быть пустым), ``known`` — насколько имя
    известно: из одинаково звучащих выбирается самое известное."""

    title: str = ""
    artist: str = ""
    known: int = 1


@dataclass(frozen=True)
class Sounding:
    """Находка по звучанию: ``edits`` — цена правок на звук (0 — точь-в-точь), ``sounds`` — сколько звуков услышано,
    ``sure`` — ей можно верить без модели."""

    name: SoundName
    edits: float
    sounds: int
    sure: bool


class TitleSounds:
    """Указатель названий и исполнителей по звучанию."""

    def __init__(self, names: Iterable[SoundName]) -> None:
        heard: Dict[Tuple[str, bool], SoundName] = {}
        for name in names:
            sounds = name_sound(name.title), name_sound(name.artist)
            for whole in {sounds[0] + sounds[1], sounds[1] + sounds[0]} if all(sounds) else {"".join(sounds)}:
                key = _once(whole), bool(name.title)
                if len(key[0]) > 1 and (key not in heard or heard[key].known < name.known):
                    heard[key] = name
        self._names: List[Tuple[str, SoundName]] = [(sound, name) for (sound, _titled), name in heard.items()]
        self._pairs: Dict[str, List[int]] = defaultdict(list)
        self._sizes: List[int] = []
        for place, (sound, _name) in enumerate(self._names):
            pairs = _pairs_of(sound)
            self._sizes.append(len(pairs))
            for pair in pairs:
                self._pairs[pair].append(place)

    def __len__(self) -> int:
        return len(self._names)

    def nearest(self, said: str) -> Optional[Sounding]:
        """Название или исполнитель, которые звучат ближе всего к ``said``."""
        sound = name_sound(said)
        best: Tuple[float, int] = (9.0, 0)
        found: Optional[SoundName] = None
        for place in self._alike(sound):
            other, name = self._names[place]
            size = max(len(sound), len(other))
            edits = _edits(sound, other, (best[0] + 0.001) * size)
            if edits is not None and (round(edits / size, 3), -name.known) < best:
                best, found = (round(edits / size, 3), -name.known), name
        if found is None:
            return None
        several = len(set(_words(said))) > 1
        sure = best[0] <= SURE if several else best[0] <= SURE_WORD and len(sound) >= WORD_SOUNDS
        return Sounding(found, best[0], len(sound), sure)

    def _alike(self, sound: str) -> Sequence[int]:
        """Названия, у которых больше всего общих пар согласных с услышанным."""
        pairs = _pairs_of(sound)
        shared = Counter(place for pair in pairs for place in self._pairs.get(pair, ()))
        return sorted(shared, key=lambda place: (-shared[place] / (len(pairs) + self._sizes[place]),
                                                 abs(len(self._names[place][0]) - len(sound))))[:TRIED]


__all__ = ["SOUNDS_FILE", "SoundName", "Sounding", "TitleSounds", "name_sound"]

"""Имя знакомого от своего распознавания там, где Яндекс услышал на его месте другое слово (#7419).

Ролик владельца 28.12.2026, 18:31 МСК: «когда увидишь <фамилия знакомого>, передай…» — Яндекс услышал на месте
фамилии «лейтенанта», и робот пообещал передать лейтенанту. GigaAM на плате на той же записи фамилию услышал верно.
Целиком в диалог фразу GigaAM не берём: остальные слова — от облака, как раньше; меняется только имя. Примеры ниже
и в тестах — с выдуманной фамилией «Лотман»: имён знакомых робота в репозитории нет.

Правило (:func:`fix`): слово облака — не имя знакомого и не имя из словаря, похоже на слово GigaAM (та же первая
буква, те же две первые согласные, доля общих букв не меньше :data:`LIKE`), а GigaAM на этом месте фразы услышал имя
или кличку знакомого
(``person_names.known_person``: «лотмана» — это «Лотман»). Место — по выравниванию слов двух фраз: одно слово
заменено одним, и хотя бы один сосед совпал. Правим только фразы о людях (:data:`PERSON_CUES`: «передай»,
«увидишь», «найди», «позови»…) со словом, похожим на имя знакомого (:func:`suspects`); остальные фразы GigaAM не ждут.
Экзамен 28.12.2026 (180 записей) со списком знакомых робота (33 имени и клички): о людях - 18 фраз, из них со словом,
похожим на имя, - 8; без условия «о людях» похожее слово нашлось бы в 91.

Знакомые — тема ``/perception/people/names`` (``rob_box_dialog_host.people_registry``), та же, по которой ход
сверяет поиск человека. Чистый модуль: подписка и ожидание — у ``own_stt``.
"""

from __future__ import annotations

import re
from difflib import SequenceMatcher
from typing import List, Optional, Sequence, Tuple

from rob_box_dialog.person_names import is_name, known_person

#: Насколько слово облака похоже на имя по буквам (``SequenceMatcher.ratio``): «лейтенанта» - «лотмана» 0,47,
#: «денег» - «дениска» 0,50; «лето» - «лотмана» 0,36 и «лицо» - «лотман» 0,40 - не похожи.
LIKE = 0.45
#: Короче — не имя: «у», «к», «ну».
SHORTEST = 3
#: Фраза о человеке: начала слов просьб, где звучит имя («передай Лотману», «когда увидишь Лотмана», «позови
#: Дениску», «кто такой Буран»).
PERSON_CUES = ("переда", "скаж", "увид", "увиж", "встрет", "замет", "найд", "найти", "позов", "позв", "поздорова",
               "подъед", "подъезж", "напомн", "поговори", "кто такой", "кто такая", "зовут")
#: Согласные для остова слова: «лейтенанта» - «лтннт», «лотмана» - «лтмн»; «й» и знаки - не в счёт.
_CONSONANTS = frozenset("бвгджзклмнпрстфхцчшщ")

_EDGES = re.compile(r"^(\W*)(.*?)(\W*)$", re.S)


def _plain(word: str) -> str:
    """Слово без знаков по краям, строчными, «ё» как «е»."""
    return _EDGES.match(word).group(2).lower().replace("ё", "е")


def _like(word: str, other: str) -> bool:
    """Похоже ли слово на другое на слух: «лейтенанта» - «лотмана» да; «передай» - «петр» нет («пр» и «пт»)."""
    return (word[:1] == other[:1] and _skeleton(word)[:2] == _skeleton(other)[:2]
            and SequenceMatcher(None, word, other).ratio() >= LIKE)


def _skeleton(word: str) -> str:
    return "".join(letter for letter in word if letter in _CONSONANTS)


def _odd(word: str, known: Sequence[str]) -> bool:
    """Слово облака может быть ослышкой имени: не короткое, не имя знакомого и не имя из словаря."""
    return len(word) >= SHORTEST and not known_person(word, known) and not is_name(word)


#: Окончания, с которыми имя звучит в просьбе: «Лотмана», «Лотману», «с Лотманом», «Маше».
_ENDINGS = ("", "а", "у", "ом", "ем", "е", "и", "ы", "ой", "ей", "ю", "я")


def _name_words(known: Sequence[str]) -> Tuple[str, ...]:
    """Слова имён и кличек знакомых в падежах: облако слышит «лейтенанта» на месте «Лотмана», а не «Лотман»."""
    words = (plain for name in known for plain in (_plain(part) for part in name.split()) if len(plain) >= SHORTEST)
    return tuple(dict.fromkeys(form for word in words for form in _forms(word)))


def _forms(word: str) -> Tuple[str, ...]:
    stem = word[:-1] if word[-1] in "аяьй" else word
    return (word, *(stem + ending for ending in _ENDINGS))


def suspects(text: str, known: Optional[Sequence[str]]) -> bool:
    """Фраза о человеке, и в ней слово, похожее на имя знакомого, но не имя: только тогда ждём GigaAM и правим."""
    if not text or not known:
        return False
    words = [_plain(token) for token in text.split()]
    spoken = " ".join(words)
    if not any(spoken.startswith(cue) or f" {cue}" in spoken for cue in PERSON_CUES):
        return False
    names = _name_words(known)
    return any(_odd(word, known) and any(_like(word, name) for name in names) for word in words)


def fix(cloud: str, own: str, known: Optional[Sequence[str]]) -> Tuple[str, int]:
    """Текст облака с именами знакомых, которые на тех же местах услышал GigaAM, и сколько слов заменено."""
    if not cloud or not own or not known:
        return cloud, 0
    tokens = cloud.split()
    kept = [(index, _plain(token)) for index, token in enumerate(tokens) if _plain(token)]
    ours = [plain for _index, plain in kept]
    theirs_tokens = [token for token in own.split() if _plain(token)]
    theirs = [_plain(token) for token in theirs_tokens]
    places = [(first, other) for first, other in _swaps(ours, theirs) if _heard_name(ours[first], theirs[other], known)]
    for first, other in places:
        index = kept[first][0]
        tokens[index] = _put(tokens[index], theirs_tokens[other])
    return (" ".join(tokens), len(places)) if places else (cloud, 0)


def _swaps(ours: List[str], theirs: List[str]) -> List[Tuple[int, int]]:
    """Места, где одно слово облака заменено одним словом своего распознавания, а сосед совпал."""
    return [(first, other_first)
            for tag, first, last, other_first, other_last
            in SequenceMatcher(None, ours, theirs, autojunk=False).get_opcodes()
            if tag == "replace" and last - first == 1 and other_last - other_first == 1
            and _anchored(ours, theirs, first, other_first)]


def _heard_name(word: str, heard: str, known: Sequence[str]) -> bool:
    """Облако услышало не имя, своё на том же месте - знакомого, и на слух слова похожи."""
    return _odd(word, known) and known_person(heard, known) and _like(word, heard)


def _anchored(ours: List[str], theirs: List[str], first: int, other_first: int) -> bool:
    """Хотя бы один сосед заменённого слова совпал в обеих фразах: место найдено, а не угадано."""
    before = first > 0 and other_first > 0 and ours[first - 1] == theirs[other_first - 1]
    after = first + 1 < len(ours) and other_first + 1 < len(theirs) and ours[first + 1] == theirs[other_first + 1]
    return before or after


def _put(token: str, heard: str) -> str:
    """Слово GigaAM с заглавной на место слова облака; знаки облака по краям остаются."""
    lead, _word, tail = _EDGES.match(token).groups()
    name = _EDGES.match(heard).group(2)
    return f"{lead}{name[:1].upper()}{name[1:]}{tail}"


__all__ = ["LIKE", "PERSON_CUES", "fix", "suspects"]

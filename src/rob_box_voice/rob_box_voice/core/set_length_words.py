"""Длина DJ-сета из слов человека: «сет на 3 трека», «три десятка», «на 20 треков», «на полчаса» → число треков.

Решение Шифу 06.10: сет конечный — 10 треков, а названное человеком число решает КОД, не свободный текст LLM
(ADR-0148): грамматика медиакоманд (:mod:`.media_command_grammar`) вырезает фразу длины из реплики и отдаёт число
полем ``tracks``, а ``dj_set`` из хода LLM читает его из реплики хода (:func:`heard_set_length`). Время («на полчаса»,
«на 40 минут», «на час») переводится в треки по средней длине трека ``set_plan.TRACK_SECONDS``; результат зажат в
1..``set_plan.MAX_TRACKS``.

Разбор — по словам и таблицам, без регексов (мораторий #3132). Модуль чистый: без ROS и I/O.
"""

from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple

from rob_box_music.set_plan import MAX_TRACKS, TRACK_SECONDS

_UNITS: Dict[str, int] = {
    "один": 1, "одного": 1, "одну": 1, "два": 2, "две": 2, "двух": 2, "пару": 2, "пара": 2, "парочку": 2,
    "три": 3, "трёх": 3, "трех": 3, "четыре": 4, "четырёх": 4, "четырех": 4, "пять": 5, "пяти": 5,
    "шесть": 6, "шести": 6, "семь": 7, "семи": 7, "восемь": 8, "восьми": 8, "девять": 9, "девяти": 9,
}
_TEENS: Dict[str, int] = {
    "десять": 10, "десяти": 10, "одиннадцать": 11, "одиннадцати": 11, "двенадцать": 12, "двенадцати": 12,
    "тринадцать": 13, "тринадцати": 13, "четырнадцать": 14, "четырнадцати": 14, "пятнадцать": 15,
    "пятнадцати": 15, "шестнадцать": 16, "шестнадцати": 16, "семнадцать": 17, "семнадцати": 17,
    "восемнадцать": 18, "восемнадцати": 18, "девятнадцать": 19, "девятнадцати": 19,
}
_TENS: Dict[str, int] = {
    "двадцать": 20, "двадцати": 20, "тридцать": 30, "тридцати": 30, "сорок": 40, "сорока": 40,
    "пятьдесят": 50, "пятидесяти": 50, "шестьдесят": 60, "шестидесяти": 60,
}
#: «три десятка», «десяток», «дюжина» — множитель числа перед ним (без числа — один).
_GROUPS: Dict[str, int] = {
    "десяток": 10, "десятка": 10, "десятков": 10, "десятку": 10, "дюжина": 12, "дюжину": 12, "дюжины": 12,
}
_TRACK_WORDS = frozenset({
    "трек", "трека", "треков", "треки", "трэк", "трэка", "трэков", "песен", "песни", "композиций", "композиции",
})
_MINUTE_WORDS = frozenset({"минут", "минуты", "минуту", "минутка", "минутку", "минуток", "мин"})
_HOUR_WORDS = frozenset({"час", "часа", "часов", "часик"})
_SECOND_WORDS = frozenset({"секунд", "секунды", "секунду", "секундочку", "сек"})
#: Слова единиц длины сета («треков», «минут», «час») — не тема сета (``media_command_grammar.SET_REQUEST_WORDS``).
LENGTH_WORDS = _TRACK_WORDS | _MINUTE_WORDS | _HOUR_WORDS
#: Слова перед длиной: «на 3 трека», «из десяти треков» — вырезаются вместе с ней.
_LEADS = frozenset({"на", "из", "в"})
#: Половина единицы одним словом: «на полчаса», «на полминуты» — секунды.
_HALVES: Dict[str, float] = {
    "полчаса": 1800.0, "полчасика": 1800.0, "получаса": 1800.0, "полминуты": 30.0, "полминутки": 30.0,
}
#: Единица перед числом — «минут пять», «часа на два»: приблизительный счёт, а не «на минуту три песни».
_ROUGH_UNITS = frozenset({"минут", "минуты", "минуток", "часов", "часа", "секунд", "секунды"})
#: Слова перед сроком звучания: «на пять минут», «в течение получаса».
_TIME_LEADS = (("в", "течение"), ("в", "течении"), ("на", "протяжении"), ("на",))
#: Оговорки перед временем — «примерно на пять минут», «где-то минут десять»: уходят вместе с ним.
_HEDGES: Tuple[Tuple[str, ...], ...] = (
    ("примерно",), ("приблизительно",), ("ровно",), ("минимум",), ("хотя", "бы"), ("где", "то"),
)

#: Слово реплики: (нижний регистр, начало, конец) в исходном тексте.
Token = Tuple[str, int, int]


def _kind(ch: str) -> str:
    low = ch.lower()
    return "d" if ch in "0123456789" else "a" if "a" <= low <= "z" or "а" <= low <= "я" or low == "ё" else ""


def tokens(text: str) -> List[Token]:
    """Слова и числа реплики с позициями: «на 3трека» → «на», «3», «трека» (цифры — отдельное слово)."""
    out: List[Token] = []
    start = 0
    for i in range(1, len(text) + 1):
        if i == len(text) or _kind(text[i]) != _kind(text[start]):
            if _kind(text[start]):
                out.append((text[start:i].lower(), start, i))
            start = i
    return out


def _number(words: Sequence[str], i: int) -> Tuple[Optional[float], int]:
    """Число со слова ``i``: цифры, «двадцать пять», «полтора»; ``(None, i)`` — не число."""
    word = words[i]
    if word.isdigit():
        return float(word), i + 1
    if word in _TENS:
        unit = _UNITS.get(words[i + 1], 0) if i + 1 < len(words) else 0
        return float(_TENS[word] + unit), i + (2 if unit else 1)
    value = _TEENS.get(word) or _UNITS.get(word) or (1.5 if word in ("полтора", "полторы") else None)
    return (None, i) if value is None else (float(value), i + 1)


def tracks_for(seconds: float, track_seconds: float = TRACK_SECONDS) -> int:
    """Треков на ``seconds`` при средней длине трека ``track_seconds`` (синтез — ``TRACK_SECONDS``, кэш и генерация —
    ``knowledge.GEN_SET_DURATION_S``), не меньше одного."""
    return max(1, round(seconds / track_seconds))


def _amount_at(words: Sequence[str], i: int) -> Tuple[float, bool, int]:
    """``(число, время ли, конец)`` длины, начатой словом ``i``: треки или секунды; ``(0, False, i)`` — длины нет."""
    word = words[i]
    if word == "полчаса":
        return 1800.0, True, i + 1
    if word in _HOUR_WORDS and i > 0 and words[i - 1] == "на":  # «сет на час»
        return 3600.0, True, i + 1
    value, end = _number(words, i)
    if value is None and word in _GROUPS:  # «десяток треков»
        value, end = 1.0, i
    if value is None:
        return 0.0, False, i
    unit = words[end] if end < len(words) else ""
    if unit in _GROUPS:
        value, end = value * _GROUPS[unit], end + 1
        unit = words[end] if end < len(words) else ""
        return float(int(value)), False, end + (1 if unit in _TRACK_WORDS else 0)
    if unit in _TRACK_WORDS:
        return float(int(value)), False, end + 1
    if unit in _MINUTE_WORDS:
        return value * 60, True, end + 1
    if unit in _HOUR_WORDS:
        return value * 3600, True, end + 1
    return 0.0, False, i


def _find_amount(words: Sequence[str]) -> Tuple[float, bool, int, int]:
    for i in range(len(words)):
        value, timed, end = _amount_at(words, i)
        if value:
            start = i - 1 if i > 0 and words[i - 1] in _LEADS else i
            return value, timed, start, end
    return 0.0, False, 0, 0


def find_set_length(words: Sequence[str]) -> Tuple[int, int, int]:
    """``(треков, начало, конец)`` первой длины сета в словах (с «на»/«из» перед ней); ``(0, 0, 0)`` — числа нет.
    Время — в треки по ``TRACK_SECONDS``. Число зажато в 1..``MAX_TRACKS``: «сет на два часа» — самый длинный сет."""
    value, timed, start, end = _find_amount(words)
    if not value:
        return 0, 0, 0
    tracks = tracks_for(value) if timed else int(value)
    return min(max(1, tracks), MAX_TRACKS), start, end


def heard_set_seconds(text: str) -> Optional[float]:
    """Длина сета временем («хочу 10 минут музыки», «на полчаса») в секундах; названы треки или ничего — ``None``.
    Сет из кэша и генерации (ADR-0158) считает треки по своей длине трека, а не по ``TRACK_SECONDS`` синтеза."""
    value, timed, _start, _end = _find_amount([t[0] for t in tokens(text or "")])
    return value if value and timed else None


def split_set_length(text: str) -> Tuple[int, str]:
    """``(треков, реплика без фразы длины)``: «включи сет на 3 трека: Марио, Тетрис» → (3, «включи сет: Марио,
    Тетрис»). Числа нет — ``(0, text)``. Знаки препинания вне фразы длины остаются (перечисление темы)."""
    toks = tokens(text)
    tracks, start, end = find_set_length([t[0] for t in toks])
    if not tracks:
        return 0, text
    return tracks, (text[:toks[start][1]].rstrip() + " " + text[toks[end - 1][2]:].lstrip()).strip()


def heard_set_length(text: str) -> Optional[int]:
    """Длина сета, названная в реплике, или ``None``. ``dj_set`` на пути LLM берёт её из реплики хода
    (06.10: «замути сэт на 30 минут» → 24; LLM вызвала ``dj_set`` без ``tracks``, сет шёл 10 треков)."""
    tracks, _rest = split_set_length(text)
    return tracks if tracks else None


def _unit_seconds(word: str) -> float:
    """Секунд в единице времени: «минут» — 60, «часа» — 3600, «секунд» — 1; не время — 0."""
    return 60.0 if word in _MINUTE_WORDS else 3600.0 if word in _HOUR_WORDS else 1.0 if word in _SECOND_WORDS else 0.0


def _count(words: Sequence[str], i: int) -> Tuple[float, int]:
    """``(число, конец)`` со слова ``i``: «пять», «пол», «три с половиной», «десять — пятнадцать» (больший край);
    числа нет — ``(0, i)``."""
    if words[i:i + 1] == ["пол"]:
        return 0.5, i + 1
    value, end = 0.0, i
    while end < len(words) and _number(words, end)[0] is not None:
        number, end = _number(words, end)
        value = number or 0.0
    return (value + 0.5, end + 2) if value and words[end:end + 2] == ["с", "половиной"] else (value, end)


def _counted_time(words: Sequence[str], i: int) -> Tuple[float, int]:
    """``(секунды, конец)`` счёта со слова ``i``: «пять минут», «три с половиной минуты»; нет — ``(0, i)``."""
    value, end = _count(words, i)
    unit = _unit_seconds(words[end]) if value and end < len(words) else 0.0
    return (value * unit, end + 1) if unit else (0.0, i)


def _direct_time(words: Sequence[str], i: int) -> Tuple[float, int]:
    """``(секунды, конец)`` времени сразу за «на»: «полчаса», «минуту», «три минуты тридцать секунд»;
    нет — ``(0, i)``."""
    word = words[i] if i < len(words) else ""
    bare = _HALVES.get(word, 0.0) or _unit_seconds(word)
    seconds, end = (bare, i + 1) if bare else _counted_time(words, i)
    if not seconds:
        return 0.0, i
    more, after = _counted_time(words, end + 1 if words[end:end + 1] == ["и"] else end)
    return (seconds + more, after) if more else (seconds, end)


def _rough_time(words: Sequence[str], i: int) -> Tuple[float, int]:
    """``(секунды, конец)`` приблизительного счёта со слова ``i``: «минут пять», «минут на десять», «часа на два».
    Перед единицей уже стоит число («пять минут на три голоса») — счёт прямой; нет времени — ``(0, i)``."""
    if words[i:i + 1] == [] or words[i] not in _ROUGH_UNITS or (i > 0 and _number(words, i - 1)[0] is not None):
        return 0.0, i
    value, end = _count(words, i + 2 if words[i + 1:i + 2] == ["на"] else i + 1)
    return (value * _unit_seconds(words[i]), end) if value else (0.0, i)


def _play_time(words: List[str]) -> Tuple[float, int, int]:
    """``(секунды, начало, конец)`` срока звучания в словах; ``(0, 0, 0)`` — срока нет."""
    for i in range(len(words)):
        lead = next((len(lead) for lead in _TIME_LEADS if tuple(words[i:i + len(lead)]) == lead), 0)
        seconds, end = _rough_time(words, i + lead)
        if not seconds and lead:
            seconds, end = _direct_time(words, i + lead)
        if seconds:
            return seconds, i, end
    return 0.0, 0, 0


def play_time_span(words: Sequence[str]) -> Tuple[float, int, int]:
    """``(секунды, начало, конец)`` срока звучания в словах вместе с оговоркой перед ним («примерно на пять минут»);
    ``(0, 0, 0)`` — срока нет."""
    seconds, start, end = _play_time(list(words))
    hedged = (len(hedge) for hedge in _HEDGES if tuple(words[max(0, start - len(hedge)):start]) == hedge)
    return seconds, start - next(hedged, 0), end


def split_play_time(text: str) -> Tuple[Optional[float], str]:
    """``(секунды, реплика без слов о сроке)`` заказа песни: «спой хором Let It Snow на пять минут» → (300.0, «спой
    хором Let It Snow»). Владелец 24.12: названный срок — сколько звучать, а не слова названия. Срока нет —
    ``(None, text)``.

    Срок — только со словами срока: «на …», «в течение …», «минут пять». Голое «пять минут» — название («сыграй пять
    минут», «спой тридцать минут тату»). Оговорка перед сроком («примерно на пять минут») уходит вместе с ним."""
    toks = tokens(text or "")
    seconds, start, end = play_time_span([token[0] for token in toks])
    if not seconds:
        return None, text
    before, after = text[:toks[start][1]].rstrip(), text[toks[end - 1][2]:].lstrip()
    if before.endswith(",") and after[:1] in ("", ",", ".", "!", "?"):
        before = before[:-1]
    return seconds, (before + ("" if after[:1] in (",", ".", "!", "?") else " ") + after).strip()


__all__ = ["LENGTH_WORDS", "Token", "find_set_length", "heard_set_length", "heard_set_seconds", "play_time_span",
           "split_play_time", "split_set_length", "tokens", "tracks_for"]

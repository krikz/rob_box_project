"""Ноты заказа хора (#5542): пьеса библиотеки, новая песня, новые слова на известную мелодию.

Слово Шифу 24.12: «спой приглашение … под доктор дре стилл» и «он игнорирует, когда я произношу длительность». Слова на
чужую мелодию кладёт ядро (``arrange.under_song``). Срок закладывается в саму песню: дека повторяет её только целиком
(``gen.audio.repeated``), и «на две минуты» звучало один раз по 89 секунд.

Без numpy и scipy: этим же кодом нода проверяет, лягут ли слова на мелодию, до того как пообещать песню.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

from rob_box_music.arrange.choir import ChoirSong, song_of_score, song_of_theme
from rob_box_music.arrange.choir_form import Form
from rob_box_music.arrange.new_song import SongText, new_form
from rob_box_music.arrange.under_song import carries, under_form
from rob_box_music.material import bar_beats, from_json

from .choir import ChoirPiece

#: Длиннее одна песня не бывает: слов в ней два куплета и припев. Просят дольше — она звучит несколько раз подряд.
LONGEST_S = 180.0
#: Сколько разных «сколько раз подряд» примерить под срок.
TURNS_TRIED = 4
#: Песня попала в срок: дальше не подбирать.
NEAR_S = 2.0

Syllables = Mapping[str, Sequence[Mapping[str, Any]]]


def order_song(notes: Mapping[str, Any]) -> ChoirSong:
    """Пьеса библиотеки: ``record`` — рингтон каталога, ``score`` — файл партитуры.

    Размер ``meter`` записан у русских песен (``core.rtttl_ru``); рингтон архива его не знает — он на 4/4."""
    if notes.get("record"):
        from ..classic import song_material

        record = dict(notes["record"])
        count, unit = str(record.get("meter") or "4/4").split("/")
        per_bar = bar_beats((int(count), int(unit)))
        return song_of_theme(song_material(record, str(notes.get("title") or ""), per_bar))
    if notes.get("score"):
        return song_of_score(from_json(Path(str(notes["score"])).read_text(encoding="utf-8")))
    raise ValueError("в заказе нет ни рингтона, ни партитуры")


def carries_words(piece: ChoirPiece) -> bool:
    """Ложатся ли на мелодию пьесы новые слова."""
    return carries(order_song({**piece.notes, "title": piece.title}))


def order_text(order: Mapping[str, Any]) -> SongText:
    """Слова новой песни из заказа: в JSON кортежи стали списками."""
    return SongText(**{name: tuple(value) if isinstance(value, list) else value
                       for name, value in order["words"].items()})


def song_form(order: Mapping[str, Any], syllables: Syllables) -> Form:
    """Новая песня заказа: ``words`` на мелодию из зерна ``seed`` или на мелодию ``under``, длиной под ``seconds``."""
    text, seed = order_text(order), int(order.get("seed") or 0)
    song = order_song(order["under"]) if order.get("under") else None

    def form(seconds: Optional[float]) -> Form:
        if song is None:
            return new_form(text, syllables, seed, seconds)
        return under_form(text, syllables, seed, song, seconds)

    asked = float(order.get("seconds") or 0.0)
    return lasting(form, asked) if asked > 0 else form(None)


def lasting(form: Callable[[Optional[float]], Form], asked: float) -> Form:
    """Песня на срок ``asked``: одна целиком или такая, что за несколько раз подряд выйдет ровно он."""
    first = max(1, math.ceil(asked / LONGEST_S))
    tried = []
    for turns in range(first, first + TURNS_TRIED):
        made = form(asked / turns)
        missed = abs(turns * form_seconds(made) - asked)
        if missed <= NEAR_S * turns:
            return made
        tried.append((missed, turns, made))
    return min(tried, key=lambda row: row[:2])[2]


def form_seconds(form: Form) -> float:
    """Сколько звучит песня: куски и последний такт с выкриком."""
    return (sum(part.bars for part in form.parts) + 1) * form.per_bar * 60 / form.bpm


__all__ = ["LONGEST_S", "carries_words", "form_seconds", "lasting", "order_song", "order_text", "song_form"]

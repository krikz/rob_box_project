"""Срок заказа музыки: «сыграй чардаш на пять минут» — сколько звучать, а не слова названия (#3609).

:func:`asked_time` снимает срок со слов заказа и с реплики хода, :func:`play_length` переводит его в доли трека. Доли
отсчитывает ``PlayerOwner`` (``play(..., beats=...)``): срок вышел — трек кончился, как кончается пьеса без срока.
Запись (трек кэша, сочинённый трек, песня) кончается вместе с файлом — срок она набирает повторами
(:func:`record_time`, ``gen.audio.repeated``).
"""

from __future__ import annotations

import math
from typing import Any, Dict, Optional, Tuple

from rob_box_dialog.second_ask import ASK_JOINS

from .search import content_stems, stem

#: Тактов музыки во фразе: срок короче прохода формы кончается на ней, а не посреди мысли.
PHRASE_BARS = 4


def play_beats(program: Any, seconds: Optional[float]) -> Optional[float]:
    """Сколько долей звучать программе, чтобы вышел срок человека: целые проходы формы, ближайшие к сроку, — пьеса
    кончается там, где кончается, а не обрывается; просили меньше одного прохода — до конца фразы, на которой срок
    вышел (у вальса фраза — 12 долей, ``Program.bar_beats``). Срок не назван — ``None``."""
    if not seconds:
        return None
    form, asked = float(program.form_beats), seconds * program.bpm / 60.0
    if asked >= form:
        return form * math.floor(asked / form + 0.5)
    phrase = PHRASE_BARS * float(program.bar_beats)
    return min(form, phrase * math.ceil(asked / phrase))


def play_length(program: Any, once: bool, seconds: Optional[float], log: Any) -> Dict[str, Any]:
    """Конец трека для ``PlayerOwner.play``. Назван срок — трек звучит столько и кончается, даже трек стиля, что без
    срока идёт по кругу; не назван — как решено раньше (``once``)."""
    beats = play_beats(program, seconds)
    if beats is None:
        return {"once": once}
    log.info(f"⏱️ [music] срок {seconds:g} с — {beats:g} долей: форма {program.form_beats:g}, bpm={program.bpm:g}")
    return {"once": True, "beats": beats}


def record_time(seconds: Optional[float]) -> Dict[str, float]:
    """Срок записи для ``play_library_track``: она повторяется целиком; срок не назван — звучит один раз."""
    return {"seconds": seconds} if seconds else {}


def asked_time(text: str, heard_text: Optional[str]) -> Tuple[Optional[float], str, Optional[str]]:
    """``(срок в секундах, слова заказа, реплика хода)`` — оба текста уже без слов срока. Срока у заказа нет —
    ``None`` и тексты, какими были. Модель передаёт и одно название («чардаш») — тогда срок слышен из реплики."""
    from rob_box_voice.core.set_length_words import split_play_time

    named, order = split_play_time(text)
    heard, reply = split_play_time(heard_text)
    seconds = named or (None if heard and _of_another(order, heard_text) else heard)
    return (seconds, order, reply) if seconds else (None, text, heard_text)


def _of_another(order: str, heard_text: str) -> bool:
    """Срок реплики — у другой просьбы: «покажи огонь на десять секунд и сыграй чардаш», «сыграй чардаш на пять минут,
    а потом калинку» (заказ — калинка). Слова заказа в реплике есть, и каждое отделено от срока союзом. В реплике их
    нет (модель назвала пьесу по-своему) — срок заказа."""
    from rob_box_voice.core.set_length_words import play_time_span, tokens

    words, named = ([token[0] for token in tokens(said)] for said in (heard_text, order))
    _seconds, start, end = play_time_span(words)
    while start and words[start - 1] in ASK_JOINS:  # «на балалайке и на пять минут» — срок того же заказа
        start -= 1
    stems = content_stems(order) or {stem(word) for word in named}  # «музыка» — слово служебное, а заказ — оно
    apart = [words[at:start] if at < start else words[end:at] for at, word in enumerate(words)
             if not start <= at < end and stems & {stem(word), *content_stems(word)}]
    return bool(apart) and all(ASK_JOINS.intersection(between) for between in apart)


__all__ = ["PHRASE_BARS", "asked_time", "play_beats", "play_length", "record_time"]

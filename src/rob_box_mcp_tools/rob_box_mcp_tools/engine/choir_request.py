"""Что просят у хора: готовую песню или новую, о чём она, на какой мотив, сколько петь и прислать ли файл (#5542).

Ход из ТГ 24.12.2026 17:12:43Z: «спой хором, что я пришёл, а никого ещё нет, и пришли сюда файл» — вся фраза, вместе со
словами о файле, ушла в поиск названием песни и кончилась отказом «не нашёл ноты». Здесь реплика разложена на части, что
с ними делать — :mod:`.choir_order`. Слова о хоре и название узнаёт ядро (``rob_box_dialog.choir_ask``), срок —
``rob_box_voice.core.set_length_words``. Решают слова человека, по таблицам, без модели (ADR-0148).

Слово Шифу 26.12.2026: «попросил зачитать рэп хором, но он не рэп сделал, а песенку» — на «зачитай рэпчик хором» хор
спел стихи, которые робот читал перед этим. Рэп хором — новый, если не сказано «этот»; а «спой калинку аллигатором»
называет солиста (``rob_box_dialog.beast_ask``).
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import List, Optional, Sequence, Tuple

from rob_box_dialog.beast_ask import BEAST_SINGERS, beast_singer
from rob_box_dialog.choir_ask import (
    CHOIR_ABOUT_WORDS,
    CHOIR_TOLD_WORDS,
    CHOIR_WORDS_TO_PEOPLE,
    choir_name,
    choir_new,
    choir_rap,
    choir_story,
    choir_topic,
    choir_tune,
    without_choir,
)
from rob_box_dialog.rap_ask import RAP_VERBS, RAP_WORDS
from rob_box_dialog.words import name_tokens

from .gen.choir import RAP

#: Откуда песня. Просят сочинить — готовую не ищут; названа тема — своя песня с полки, нет — сочинить.
NEW = "new"
TOPIC = "topic"
#: То ли тема, то ли название («про кота») — полка, ноты, потом сочинить; название — полка, ноты, иначе отказ.
EITHER = "either"
FIND = "find"
#: Длиннее названия песен не бывают: «что я пришёл, а никого ещё нет» — рассказ, о чём петь.
TITLE_WORDS_MAX = 6
#: «Спой, что мы …», «спой, как они …» — дальше рассказ, если за союзом стоит, о ком он.
STORY_JOINS = frozenset(("что", "как"))
#: Жанр, а не мелодия: «колыбельную про кота» — тема, «катюшу про наш отряд» — новые слова на известную.
SONG_KINDS = frozenset((
    "песня", "песню", "песенку", "колыбельную", "балладу", "частушку", "частушки", "рэп", "сказку", "романс", "марш",
    "гимн", "вальс", "оду", "серенаду", "блюз", "арию", "кантату", "припев", "куплет", "хит"))

#: Просьба прислать запись.
SEND_VERBS = frozenset((
    "пришли", "пришлите", "прислать", "пришлешь", "скинь", "скиньте", "скинуть", "кинь", "киньте", "отправь",
    "отправьте", "отправить", "вышли", "вышлите"))
#: И приказ, и рассказ: «пришли файл» — «гости пришли».
SEND_OR_CAME = frozenset(("пришли", "вышли"))
#: Просят файл, только если он назван: «запиши в файл», «дай запись».
FILE_VERBS = frozenset(("запиши", "запишите", "сохрани", "сохраните", "сделай", "сделайте", "дай", "дайте"))
FILE_WORDS = frozenset((
    "файл", "файлом", "файлик", "файликом", "запись", "записью", "mp", "мп", "аудио", "аудиофайл", "аудиофайлом",
    "аудиозапись"))
#: Что прислать и куда — всё, что стоит рядом с глаголом отправки.
SENT_WORDS = FILE_WORDS | frozenset((
    "3", "песню", "песней", "трек", "ее", "его", "мне", "нам", "сюда", "в", "на", "с", "чат", "телеграм", "телеграмм",
    "телеграмме", "телегу", "тг", "личку", "лс", "потом", "пожалуйста", "готовую", "готовый", "эту", "этот",
    "результат", "виде"))
SEND_JOINS = frozenset(("и", "а", "потом", "затем"))
#: «Эту песню», «этот рэп», «то, что ты читал» — о том, что робот читал перед просьбой: названия в ней нет, одни эти
#: слова («песню» разбор названия выбрасывает сам).
RECITED_WORDS = frozenset((
    "этот", "эту", "это", "эти", "тот", "ту", "то", "его", "ее", "их", "свой", "свою", "твой", "твою", "же", "самое",
    "все", "весь", "всю", "стих", "стихи", "стишок", "стихотворение", "поэму", "рэп", "рэпчик", "репчик", "текст",
    "слова", "сказку", "историю", "рассказ", "что", "как", "ты", "он", "робот", "сейчас", "только", "читал", "прочитал",
    "прочел", "зачитал", "рассказывал", "рассказал"))
#: «Зачитай этот рэп хором» — о прочитанном; без них рэп просят новый.
THIS_WORDS = frozenset(("этот", "эту", "это", "эти", "тот", "ту", "его", "ее", "их", "же", "самое", "только"))
#: «Какую-нибудь интересную мелодию», «что-нибудь весёлое» — слова о песне, а не её название.
TUNE_WORDS = frozenset(("мелодию", "мелодии", "песню", "песенку", "музыку"))
TUNE_KIND_ENDS = ("ую", "юю", "ое", "ее")
#: В конце просьбы хватает их одних: «спой хором калинку файлом», «… в файл».
AS_FILE = frozenset(("файл", "файлом", "файликом", "аудиофайл", "аудиофайлом"))


@dataclass(frozen=True)
class ChoirRequest:
    """``names`` — названия, по которым ищут готовое и ноты: слова модели, затем человека; ``said`` — реплика без слов о
    сроке и файле; ``how`` — :data:`NEW`, :data:`TOPIC`, :data:`EITHER` или :data:`FIND`; ``topic`` — о чём новая песня,
    ``tune`` — на какую известную мелодию; ``seconds`` — сколько петь; ``file`` — прислать запись в чат; ``recited`` —
    человек ничего не назвал или говорит о том, что робот только что читал («эту песню», «этот рэп»); ``singer`` —
    зверь-солист, именем движка; ``rap`` — читать, а не петь."""

    names: Tuple[str, ...]
    said: str
    how: str
    topic: str = ""
    tune: str = ""
    seconds: Optional[float] = None
    file: bool = False
    recited: bool = False
    singer: str = ""
    rap: bool = False

    @property
    def performer(self) -> str:
        """Чья это будет запись (``gen.choir.performer``): зверя, чтецов или обычного хора — пусто."""
        return RAP if self.rap else self.singer


def choir_request(text: str, heard: Optional[str] = None) -> ChoirRequest:
    """``text`` — слова модели (аргумент тула), ``heard`` — реплика человека: по ней решают, модель её пересказывает."""
    from rob_box_voice.core.set_length_words import split_play_time  # в ходе: ядро импортируется и без голоса

    seconds, said = split_play_time(heard or text or "")
    model_seconds, model = split_play_time(text or "")
    said, file = without_file(said)
    singer = BEAST_SINGERS.get(beast_singer(said), "")
    if singer:
        asked = _by_beast(said, singer)
    else:
        asked = _rap(said) if choir_rap(said) else _by_choir(said, without_file(model)[0])
    return replace(asked, seconds=seconds or model_seconds, file=file)


def _by_choir(said: str, model: str) -> ChoirRequest:
    """Песня хором: готовая под названием, своя о чём-то или новые слова на известную мелодию."""
    named = (choir_name(model), choir_name(said))
    names = tuple(dict.fromkeys(name for name in named if name))
    new = choir_new(said)
    how = _known_or_new(said) if new is None else NEW
    topic = "" if how == FIND else new or named[1] or named[0]
    about, tune = _on_tune(topic, how)
    if tune and how == EITHER:  # новые слова на известную мелодию: песни с таким названием нет
        how = TOPIC
    return ChoirRequest(names, said, how, about, tune,
                        recited=new is None and set(name_tokens(named[1])) <= RECITED_WORDS)


def _by_beast(said: str, singer: str) -> ChoirRequest:
    """Мелодия голосом зверя: слов он не знает, поэтому и тема («про слона») — только название для поиска."""
    name = choir_name(said)
    titled = any(word not in TUNE_WORDS and not word.endswith(TUNE_KIND_ENDS) for word in name.split())
    return ChoirRequest((name,) if titled else (), said, FIND, singer=singer)


def _rap(said: str) -> ChoirRequest:
    """Рэп хором: новый, о чём попросили, или тот, что робот только что читал, — «этот», «зачитай хором»."""
    words = name_tokens(without_choir(said))
    about = next((at for at, word in enumerate(words) if word in CHOIR_ABOUT_WORDS), len(words))
    unnamed = about == len(words) and not set(words) & (RAP_WORDS | RAP_VERBS)  # «прочитай хором»: что читал
    return ChoirRequest((), said, NEW, topic=" ".join(words[about:]), rap=True,
                        recited=unnamed or bool(THIS_WORDS & set(words)))


def without_file(text: str) -> Tuple[str, bool]:
    """``(реплика без слов об отправке, просят ли файл)``: «спой хором калинку и пришли сюда файл» → («спой хором
    калинку», ``True``); «спой хором, что гости пришли сюда» — рассказ, реплика та же."""
    from rob_box_voice.core.set_length_words import tokens

    spots = tokens(text)
    words = [word.replace("ё", "е") for word, _start, _end in spots]
    for at in range(len(words) - 1, -1, -1):
        if words[at] in SEND_VERBS | FILE_VERBS:
            first, end = _sent_span(words, at)
            if _asks_file(words, first, at, end):
                before, after = text[:spots[first][1]].rstrip(" ,"), text[spots[end - 1][2]:].lstrip(" ,")
                return f"{before} {after}".strip(), True
    if len(words) > 1 and words[-1] in AS_FILE:
        last = len(words) - 1
        while last > 1 and words[last - 1] in SEND_JOINS | {"в"}:
            last -= 1
        return text[:spots[last][1]].rstrip(" ,"), True
    return text, False


def _sent_span(words: Sequence[str], at: int) -> Tuple[int, int]:
    """Границы слов об отправке вокруг глагола ``at``: «и файл пришли мне сюда»."""
    first, end = at, at + 1
    while first and words[first - 1] in SEND_JOINS | FILE_WORDS:
        first -= 1
    while end < len(words) and words[end] in SENT_WORDS:
        end += 1
    return first, end


def _asks_file(words: Sequence[str], first: int, at: int, end: int) -> bool:
    """Глагол ``at`` просит запись: рядом назван файл, или реплика им кончается — «…и пришли сюда», «…отправь в чат»."""
    if FILE_WORDS & set(words[first:end]):
        return True
    if words[at] in FILE_VERBS or end < len(words):
        return False
    return words[at] not in SEND_OR_CAME or (first < at and end > at + 1)


def _known_or_new(said: str) -> str:
    """Просят спеть, а сочинить словами не просят: название это или рассказ, о чём петь."""
    name = choir_name(said)
    words = name.split()
    long, told = len(words) > TITLE_WORDS_MAX, _told(name_tokens(without_choir(said)))
    if set(words[:1]) & CHOIR_WORDS_TO_PEOPLE or (told and long):
        return TOPIC
    return EITHER if told or choir_topic(name) or _kind_about(words) or (long and choir_story(name)) else FIND


def _told(words: List[str]) -> bool:
    """«Что я пришёл», «как мы едем» — рассказ; «как молоды мы были», «что стоишь качаясь» — названия."""
    return any(join in STORY_JOINS and who in CHOIR_TOLD_WORDS for join, who in zip(words, words[1:]))


def _kind_about(words: Sequence[str]) -> bool:
    """Жанр и тема: «весёлую песню про кота», «новогоднюю балладу о снеге»."""
    about = next((at for at, word in enumerate(words) if word in CHOIR_ABOUT_WORDS), 0)
    return bool(SONG_KINDS & set(words[:about]))


def _on_tune(topic: str, how: str) -> Tuple[str, str]:
    """``(о чём, известная мелодия)`` новой песни; мелодия не названа — тема целиком."""
    split = choir_tune(topic, new=how == NEW)
    if split is None or SONG_KINDS & set(split[1].split()):
        return topic, ""
    return split


__all__ = ["ChoirRequest", "EITHER", "FIND", "NEW", "TOPIC", "choir_request", "without_file"]

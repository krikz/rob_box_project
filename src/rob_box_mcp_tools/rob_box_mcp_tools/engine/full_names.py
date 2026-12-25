"""Заказ с короткими словами или одним именем исполнителя: «доктор дре стил», «U2 One», «дип пёрпл» (#3609).

Обычный поиск (``search.terms``) русское слово короче четырёх букв бросает: по звуку на него похоже слишком многое, и
одно такое слово ничего не называет. «Доктор дре стил» он искал как «доктор» и играл «Doctor Gradus ad Parnassum»
Клементи (живой заказ владельца 24.12), хотя «Still Dre» в архиве есть. Среди остальных слов заказа короткое слово
проверяемо: в архиве есть запись, где стоят **все** слова заказа — целиком, в названии или исполнителе
(``rtttl_library.named_records``). Она и есть заказанное.

1. :func:`every_word` — слова заказа без служебных, короткие тоже. Коротких нет, и заказ — не имя исполнителя, —
   решает обычный поиск.
2. :func:`named_in_full` — записи, где стоит каждое слово; первой та, в названии которой меньше лишних слов.
   Обращения в архиве пишут по-разному: «доктор» — и «Doctor», и «Dr» (:data:`_ADDRESS`).
3. :func:`divided` — чьё имя, а чьё название. Слова заказа — ровно название записи («доктор джонс») — это название;
   ровно подпись («что-нибудь из доктора дре», «дип пёрпл») — заказан исполнитель, пьесу выберет ``Chooser``; иначе
   слова подписи — исполнитель, остальные — название.

Нашлось — записи идут первыми, прежние находки остаются за ними (:func:`with_full_names`); нет — поиск как был. Только
одиночная пьеса (:func:`whole_order`, ``DjSetTool.work_hits``): тема сета и мост ожидания ищут по-прежнему.
Само обращение (:func:`address`) пьесу не называет и автором не бывает: «мистер вэйн» — не «Mister DJ», а «Mr» в поле
«композитор» партитур — чужой.

Русскую песню узнаёт указатель имён (:mod:`..core.ru_song_names`), и слова названия у заказа тогда её собственные
(:func:`_own_song`): человек называет песню и строчкой, и половиной названия, а партитуры ищутся по всему. Просят
любую из группы («новогоднюю песню», :mod:`..core.ru_song_groups`) — находки заказа и есть вся группа (:func:`_any_of`).
"""

from __future__ import annotations

from dataclasses import replace
from typing import Any, Callable, Dict, FrozenSet, List, Mapping, Optional, Sequence, Tuple

from rob_box_music.works import PEOPLE_STOP, TITLE_STOP, key_slot

from ..core.rtttl_library import named_records
from ..core.ru_song_groups import ru_group
from ..core.ru_song_names import ru_song
from ..core.translit_ru import transliterate_ru
from .search import _MAX_ALTS, _STOP, _WORD_RE, PartQuery, Term, ThemeHits, ThemeQuery, _normal, _vocab, stem, title_key

#: Кто поёт и что: слова исполнителя и слова названия.
Signed = Tuple[Tuple[Term, ...], Tuple[Term, ...]]
#: Обращение — и как ещё его пишут в именах и названиях каталога: «Dr Dre», «Doctor Jones», «Mr Vain».
_ADDRESS = {"доктор": "dr", "doctor": "dr", "dr": "doctor", "мистер": "mr", "mister": "mr", "mr": "mister",
            "миссис": "mrs", "missis": "mrs", "mrs": "missis"}
#: Латинское слово не длиннее — тоже короткое: «U2», «One», «Dre».
_SHORT_LATIN = 3
#: Записей, где стоят все слова заказа: у исполнителя их бывают десятки, а версий песни — единицы.
FULL_MAX = 24


def _service(word: str) -> bool:
    """Служебное слово заказа. «Стил» совпадает с основой слова «стиль», но это не оно: у «стиля» окончание есть."""
    return (word in _STOP or stem(word) in _STOP) and f"{word}ь" not in _STOP


def address(word: str) -> bool:
    """Слово — обращение («доктора», «мистер», «Mr»): стоит в сотне имён и названий, само не называет ничего."""
    return stem(word) in _ADDRESS


def spelled(term: Term) -> Term:
    """Слово заказа со всеми написаниями каталога: у обращения их два."""
    other = _ADDRESS.get(stem(term.word))
    return replace(term, alts=tuple(dict.fromkeys((*term.alts, other)))) if other else term


def _said(vocab: Any, work: str) -> List[str]:
    """Слова заказа. «U2» грамматика отдаёт как «u 2» — буква и число снова одно слово, если архив такое знает."""
    said: List[str] = []
    for word in _WORD_RE.findall(_normal(work)):
        if said and word.isdigit() and len(said[-1]) == 1 and vocab.exact(said[-1] + word):
            said[-1] += word
        else:
            said.append(word)
    return list(dict.fromkeys(said))


def every_word(library: Any, work: str) -> Tuple[Tuple[Term, ...], bool]:
    """``(слова заказа work, кроме служебных; есть ли среди них короткое)``. Слов нет — заказано одно слово («U2» — имя,
    а не слово) или какого-то архив не знает."""
    vocab, words, short = _vocab(library), [], False
    for word in _said(vocab, work):
        term = vocab.term(word)
        if term is None and _service(word):
            continue
        short = short or term is None or address(word) or (word.isascii() and len(word) <= _SHORT_LATIN)
        if term is None:
            latin = transliterate_ru(word)
            term = Term(word, vocab.exact(latin)[:_MAX_ALTS], (latin, latin, False))
        words.append(spelled(term))
        if not words[-1].alts:
            return (), False
    named = len(words) > 1 or (words and not words[0].word.isalpha() and not words[0].word.isdigit())
    return (tuple(words), short) if named else ((), False)


def _title(record: Mapping[str, Any]) -> FrozenSet[str]:
    return frozenset(title_key(record.get("title") or "").split()) - TITLE_STOP


def _artist(record: Mapping[str, Any]) -> FrozenSet[str]:
    return frozenset(title_key(record.get("artist") or "").split()) - TITLE_STOP - PEOPLE_STOP


def same_artist(name: str, signed: str) -> bool:
    """Подпись записи ``signed`` — это исполнитель ``name``: одно имя целиком стоит в другом («Yusuf / Cat Stevens» —
    «Cat Stevens»). «Twenty One Pilots» — не «Stone Temple Pilots», хотя последнее слово одно."""
    said, written = _artist({"artist": name}), _artist({"artist": signed})
    return bool(said and written) and (said <= written or written <= said)


def named_in_full(library: Any, words: Sequence[Term]) -> List[Dict[str, Any]]:
    """Записи архива, где стоит каждое из слов ``words``; меньше в названии лишнего — раньше."""
    if not words:
        return []
    said = frozenset().union(*(term.alts for term in words))
    records = named_records(library, [term.alts for term in words])
    return sorted(records, key=lambda record: len(_title(record) - said))[:FULL_MAX]


def _spell(words: Sequence[Term], names: FrozenSet[str]) -> bool:
    """Слова ``names`` — ровно слова заказа ``words``, без лишних."""
    said = frozenset().union(*(term.alts for term in words))
    return names <= said and all(names.intersection(term.alts) for term in words)


def called(words: Sequence[Term], record: Mapping[str, Any]) -> bool:
    """Запись зовётся или подписана ровно словами ``words``: музыку из фильма архив и называет фильмом («Titanic»), и
    подписывает им («Theme — The Matrix»)."""
    return _spell(words, _title(record)) or _spell(words, _artist(record))


def divided(words: Sequence[Term], records: Sequence[Mapping[str, Any]]) -> Optional[Signed]:
    """Исполнитель и название среди слов заказа — по записям ``records``, где стоят они все. Заказ — ровно название
    (таких записей больше, чем подписанных этими же словами) — исполнителя в нём нет; ровно имя, а названия такого
    нет, — заказан исполнитель. ``None`` — не разобрать: так зовутся и фильм, и его темы («Star Wars»), все слова стоят
    в чьём-то названии рядом с другими или подписи в заказе нет; кто автор, решает :func:`.piece.work_ref`."""
    titles, artists = [_title(record) for record in records], [_artist(record) for record in records]
    exact, signed = (sum(_spell(words, names) for names in fields) for fields in (titles, artists))
    if exact > signed:
        return (), tuple(words)
    if signed and not exact:
        return tuple(words), ()
    if any(all(title.intersection(term.alts) for term in words) for title in titles):
        return None
    return next(filter(None, (_beside(words, artist) for artist in artists)), None)


def _beside(words: Sequence[Term], artist: FrozenSet[str]) -> Optional[Signed]:
    """Подпись ``artist`` названа в заказе целиком, рядом — слова названия; ``None`` — не названа."""
    by = tuple(term for term in words if artist.intersection(term.alts))
    return (by, tuple(term for term in words if term not in by)) if by and _spell(by, artist) else None


def _own_song(work: str, song: Mapping[str, Any], hits: ThemeHits) -> ThemeHits:
    """Находки ``hits`` заказа ``work``, который назвал русскую песню ``song``: она первая, слова названия — её,
    кириллицей, как в записи, и латиницей, как в партитурах («V Lesu Rodilas' Elochka»)."""
    said = [(word, transliterate_ru(word)) for word in title_key(song["title"]).split() if len(word) > 2]
    words = tuple(Term(word, (word, latin), (latin, latin, False)) for word, latin in said)
    names = tuple(dict.fromkeys((song["name"], *hits.names)))
    return replace(hits, names=names, query=ThemeQuery(work, (PartQuery(work, words),)), signed=((), words))


def with_full_names(library: Any, work: str, hits: ThemeHits) -> ThemeHits:
    """Находки ``hits`` заказа ``work`` с записями, где стоят все его слова, — первыми; таких нет — как были. Назван
    один исполнитель — записи, подписанные только им: «сыграй доктора дре» — не «No Diggity», где он в гостях, «дип
    пёрпл» — не «How Deep Is Your Love». Коротких слов нет, и заказ не имя — решает обычный поиск."""
    own = ru_song(library, work)
    if own is not None:
        return _own_song(work, own, hits)
    words, short = every_word(library, work)
    records = named_in_full(library, words)
    signed = divided(words, records)
    alone = signed is not None and not signed[1]
    if not records or not (short or alone):
        return hits
    if alone:
        records = [record for record in records if _spell(words, _artist(record))]
    names = tuple(dict.fromkeys((*(str(record["name"]) for record in records), *hits.names)))
    return replace(hits, names=names, query=ThemeQuery(work, (PartQuery(work, words),)), signed=signed)


def artist_only(library: Any, work: str) -> str:
    """Исполнитель архива, когда заказ назвал его и больше ничего («что-нибудь из доктора дре»), — как он записан в
    архиве: «Mister President» — «Mr. President»; иначе «»."""
    words, _short = every_word(library, work)
    records = named_in_full(library, words)
    signed = divided(words, records)
    if signed is None or signed[1]:
        return ""
    return next(str(record["artist"]) for record in records if _spell(words, _artist(record)))


def _any_of(work: str, names: Tuple[str, ...]) -> ThemeHits:
    """Находки заказа ``work``, который просит любую из песен ``names``. Ни автора, ни названия он не называет — выбор
    остаётся за кубиком (:mod:`.piece`)."""
    return ThemeHits(names=names, query=ThemeQuery(work, (PartQuery(work),)), signed=((), ()))


def whole_order(library: Callable[[], Any], find: Callable[[str], ThemeHits]) -> Callable[[str], ThemeHits]:
    """Поиск одиночной пьесы: ``find`` и записи, где стоят все слова заказа (тональность — не слово названия). Заказ
    любой песни из группы искать незачем."""
    def look(work: str) -> ThemeHits:
        title = key_slot(work)[0]
        group = ru_group(library(), title)
        return _any_of(title, group) if group else with_full_names(library(), title, find(work))
    return look


__all__ = ["FULL_MAX", "Signed", "address", "artist_only", "called", "divided", "every_word", "named_in_full",
           "same_artist", "spelled", "whole_order", "with_full_names"]

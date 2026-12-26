"""Заказ с короткими словами или одним именем исполнителя: «доктор дре стил», «U2 One», «дип пёрпл» (#3609).

Обычный поиск (``search.terms``) русское слово короче четырёх букв бросает: по звуку на него похоже слишком многое, и
одно такое слово ничего не называет. «Доктор дре стил» он искал как «доктор» и играл «Doctor Gradus ad Parnassum»
Клементи (живой заказ владельца 24.12), хотя «Still Dre» в архиве есть. Среди остальных слов заказа короткое слово
проверяемо: в архиве есть запись, где стоят **все** слова заказа — целиком, в названии или исполнителе
(``rtttl_library.named_records``). Она и есть заказанное.

1. :func:`every_word` — слова заказа без служебных, короткие тоже. Коротких нет, и заказ — не имя исполнителя, —
   решает обычный поиск. Имя из одного слова («Queen», «стинга») узнаёт :func:`lone_name`: обычный поиск ставил по нему
   «God Save The Queen» и «Chestnuts Roasting».
2. :func:`named_in_full` — записи, где стоит каждое слово; первой та, в названии которой меньше лишних слов.
   Обращения в архиве пишут по-разному: «доктор» — и «Doctor», и «Dr» (:data:`_ADDRESS`).
3. :func:`divided` — чьё имя, а чьё название. Слова заказа — ровно название записи («доктор джонс») — это название;
   ровно подпись («что-нибудь из доктора дре», «дип пёрпл») — заказан исполнитель, пьесу выберет ``Chooser``; иначе
   слова подписи — исполнитель, остальные — название. Назван один исполнитель — :func:`of_performer`.

Нашлось — записи идут первыми, прежние находки остаются за ними (:func:`with_full_names`); нет — поиск как был. Только
одиночная пьеса (:func:`whole_order`, ``DjSetTool.work_hits``): тема сета и мост ожидания ищут по-прежнему.
Само обращение (:func:`address`) пьесу не называет и автором не бывает: «мистер вэйн» — не «Mister DJ», а «Mr» в поле
«композитор» партитур — чужой.

Русскую песню узнаёт указатель имён (:mod:`..core.ru_song_names`), и слова названия у заказа тогда её собственные
(:func:`_own_song`): человек называет песню и строчкой, и половиной названия, а партитуры ищутся по всему. Просят
любую из группы («новогоднюю песню», :mod:`..core.ru_song_groups`) — находки заказа и есть вся группа (:func:`_any_of`).
"""

from __future__ import annotations

import re
from dataclasses import replace
from itertools import zip_longest
from typing import Any, Callable, Dict, FrozenSet, List, Mapping, Optional, Sequence, Tuple

from rob_box_music.works import PEOPLE_STOP, TITLE_STOP, key_slot

from ..core.rtttl_library import artist_named, named_records
from ..core.ru_song_groups import ru_group
from ..core.ru_song_names import ru_song
from ..core.title_kind import performer
from ..core.translit_ru import strip_version_tail, transliterate_ru
from .search import (_MAX_ALTS, _STOP, _WORD_MIN, _WORD_RE, PartQuery, Term, ThemeHits, ThemeQuery, _normal, _vocab,
                     name_spellings, names_alias, stem, title_key)

#: Кто поёт и что: слова исполнителя и слова названия.
Signed = Tuple[Tuple[Term, ...], Tuple[Term, ...]]
#: Обращение — и как ещё его пишут в именах и названиях каталога: «Dr Dre», «Doctor Jones», «Mr Vain».
_ADDRESS = {"доктор": "dr", "doctor": "dr", "dr": "doctor", "мистер": "mr", "mister": "mr", "mr": "mister",
            "миссис": "mrs", "missis": "mrs", "mrs": "missis"}
#: Латинское слово не длиннее — тоже короткое: «U2», «One», «Dre».
_SHORT_LATIN = 3
#: Записей, где стоят все слова заказа: у исполнителя их бывают десятки, а версий песни — единицы.
FULL_MAX = 24
#: Артикль имени: человек говорит «The Doors», архив подписывает «Doors».
_ARTICLE = "the"
#: Во столько раз чаще, чем в подписях, слово стоит в чужих названиях — это слово, а не имя: одну запись подписал Moon,
#: а «Moon» — в шестнадцати песнях. У Kiss — семь подписей на двадцать названий.
_JUST_A_WORD = 3
#: Столько записей должно быть подписано, чтобы русское слово оказалось именем: «соната» — не певица Sonata, а «луна» —
#: не дуэт Loona.
_RU_SIGNED = 3
#: Так архив зовёт музыку фильма, сериала или игры, а в исполнителе пишет их имя: «Theme — Zelda».
_THEME = frozenset({"theme", "themes", "main", "title"})
#: Номер набора в конце названия: «Final Countdown 3» — та же песня.
_NUMBERED = re.compile(r"(?<=\w) \d$")
#: Слова имени и записи, подписанные только им.
Performer = Tuple[Tuple[Term, ...], List[Dict[str, Any]]]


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


def _plainest(records: Sequence[Dict[str, Any]], words: Sequence[Term]) -> List[Dict[str, Any]]:
    """Записи по порядку: меньше в названии слов, которых человек не говорил, — раньше."""
    said = frozenset().union(*(term.alts for term in words))
    return sorted(records, key=lambda record: len(_title(record) - said))


def named_in_full(library: Any, words: Sequence[Term]) -> List[Dict[str, Any]]:
    """Записи архива, где стоит каждое из слов ``words``; меньше в названии лишнего — раньше."""
    return _plainest(named_records(library, [term.alts for term in words]), words)[:FULL_MAX] if words else []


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


def _titled(record: Mapping[str, Any]) -> str:
    return title_key(strip_version_tail(str(record.get("title") or "")))


def _is_theme(record: Mapping[str, Any]) -> bool:
    return _THEME.issuperset(_titled(record).split())


def _signs_others(library: Any, record: Mapping[str, Any]) -> bool:
    """Подпись записи ``record`` — настоящий исполнитель: в архиве так подписано и другое («Eiffel 65»)."""
    name = title_key(record.get("artist") or "")
    words = [(word,) for word in name.split()]
    return any(title_key(other.get("artist") or "") == name and _titled(other) != _titled(record)
               for other in (named_records(library, words) if words else ()))


def _is_a_name(library: Any, term: Term, titles: FrozenSet[str], signed: Sequence[Mapping[str, Any]],
               records: Sequence[Mapping[str, Any]]) -> bool:
    """Слово ``term`` — скорее имя, чем название. Записей ``records``, подписанных им (``signed``), больше, чем зовётся
    так ровно (``titles``), и песни с таким названием нет ни у кого другого: «Blue» — это Eiffel 65, «Titanic» — Celine
    Dion; а в чужих названиях оно стоит не втрое чаще (:data:`_JUST_A_WORD`). «Theme» подписывают фильмом, сериалом или
    игрой («Theme — Zelda») — их ищет обычный поиск. У сотен записей архива поля перепутаны («Eminem» — «Loose
    Yourself»): название, где вместо исполнителя стоит его же песня, — не чужое."""
    if len(signed) < (1 if term.word.isascii() else _RU_SIGNED) or any(map(_is_theme, signed)):
        return False
    own = {_titled(record) for record in signed}
    strangers = [record for record in records if not _artist(record).intersection(term.alts)]
    called = [record for record in strangers
              if _titled(record) in titles and title_key(record.get("artist") or "") not in own]
    common = len(strangers) >= _JUST_A_WORD * len(signed) or len(called) >= len(signed)
    return not common and not any(_signs_others(library, record) for record in called)


def _songs(records: Sequence[Dict[str, Any]], words: Sequence[Term]) -> List[Dict[str, Any]]:
    """Песни исполнителя ``words``: по одной записи каждой, затем остальные версии. Первой — тема («Theme — South Park»),
    за ней те, что люди набирали чаще («We Are The Champions», «… 1», «… 2»)."""
    versions: Dict[str, List[Dict[str, Any]]] = {}
    for record in _plainest(records, words):
        versions.setdefault(_NUMBERED.sub("", _titled(record)), []).append(record)
    songs = sorted(versions.values(), key=lambda song: (not _is_theme(song[0]), -len(song)))
    return [record for nth in zip_longest(*songs) for record in nth if record is not None][:FULL_MAX]


def _one_word(library: Any, work: str) -> Optional[Term]:
    """Единственное слово заказа — с именами исполнителей архива, которые пишутся так («стинга» — sting). Слов больше,
    слово короткое или никто так не подписан — ``None``."""
    said = [word for word in _said(_vocab(library), work) if word != _ARTICLE and not _service(word)]
    word = said[0] if len(said) == 1 else ""
    if len(word) < (2 if word.isascii() else _WORD_MIN):
        return None
    names = tuple(name for name in name_spellings(library, word)
                  if artist_named(library, name) or artist_named(library, f"{_ARTICLE} {name}"))
    return Term(word, names, (transliterate_ru(word), transliterate_ru(stem(word)), False)) if names else None


def lone_name(library: Any, work: str, sure: bool = False) -> Performer:
    """Заказ из одного слова — имя исполнителя: «Queen», «The Doors», «стинга»; ``sure`` — что это исполнитель, сказал сам
    заказ («группы Blue»), и спорить с названиями незачем. Не имя или алиас библиотеки («тетрис») — пусто."""
    term = _one_word(library, work)
    if term is None or (names_alias((term,)) and not sure):
        return (), []
    records = named_records(library, [term.alts])
    signed = [record for record in records if _spell((term,), _artist(record))]
    the = f"{_ARTICLE} " if _ARTICLE in work.lower().split() else ""  # «The Calling» — не песня «Calling»
    titles = frozenset(the + name for name in term.alts)
    return ((term,), signed) if sure or _is_a_name(library, term, titles, signed, records) else ((), [])


def of_performer(library: Any, work: str) -> Optional[Performer]:
    """Заказ назвал исполнителя и больше ничего: слова имени и записи, подписанные только им («сыграй доктора дре» — не
    «No Diggity», где он в гостях, «дип пёрпл» — не «How Deep Is Your Love»); иначе ``None``. «Песню группы Kiss»,
    «из репертуара Queen» — кто это, сказано словом (:func:`..core.title_kind.performer`). Русская песня библиотеки —
    не исполнитель."""
    if ru_song(library, work) is not None:
        return None
    name = performer(work)
    words, _short = every_word(library, name or work)
    if words:
        signed = divided(words, named_in_full(library, words))
        alone = bool(name) or (signed is not None and not signed[1])
        found = named_records(library, [term.alts for term in words]) if alone else []
        records = [record for record in found if _spell(words, _artist(record))]
    else:
        words, records = lone_name(library, name or work, sure=bool(name))
    return (words, _songs(records, words)) if records else None


def _own_song(work: str, song: Mapping[str, Any], hits: ThemeHits) -> ThemeHits:
    """Находки ``hits`` заказа ``work``, который назвал русскую песню ``song``: она первая, слова названия — её,
    кириллицей, как в записи, и латиницей, как в партитурах («V Lesu Rodilas' Elochka»)."""
    said = [(word, transliterate_ru(word)) for word in title_key(song["title"]).split() if len(word) > 2]
    words = tuple(Term(word, (word, latin), (latin, latin, False)) for word, latin in said)
    names = tuple(dict.fromkeys((song["name"], *hits.names)))
    return replace(hits, names=names, query=ThemeQuery(work, (PartQuery(work, words),)), signed=((), words))


def with_full_names(library: Any, work: str, hits: ThemeHits) -> ThemeHits:
    """Находки ``hits`` заказа ``work`` с записями, где стоят все его слова, — первыми; таких нет — как были. Назван
    один исполнитель — записи, подписанные только им (:func:`of_performer`). Коротких слов нет, и заказ не имя — решает
    обычный поиск."""
    own = ru_song(library, work)
    if own is not None:
        return _own_song(work, own, hits)
    artist = of_performer(library, work)
    if artist:
        (words, records), signed = artist, (artist[0], ())
    else:
        words, short = every_word(library, work)
        records = named_in_full(library, words) if short else []
        signed = divided(words, records)
    if not records:
        return hits
    names = tuple(dict.fromkeys((*(str(record["name"]) for record in records), *hits.names)))
    return replace(hits, names=names, query=ThemeQuery(work, (PartQuery(work, words),)), signed=signed)


def artist_only(library: Any, work: str) -> str:
    """Исполнитель архива, когда заказ назвал его и больше ничего («что-нибудь из доктора дре»), — как он записан в
    архиве: «Mister President» — «Mr. President»; иначе «»."""
    artist = of_performer(library, work)
    return str(artist[1][0]["artist"]) if artist else ""


def _any_of(work: str, names: Tuple[str, ...]) -> ThemeHits:
    """Находки заказа ``work``, который просит любую из песен ``names``. Ни автора, ни названия он не называет — выбор
    остаётся за кубиком (:mod:`.piece`)."""
    return ThemeHits(names=names, query=ThemeQuery(work, (PartQuery(work),)), signed=((), ()))


def _signed_by(work: str, words: Tuple[Term, ...], records: Sequence[Mapping[str, Any]]) -> ThemeHits:
    """Находки заказа ``work``, который назвал одного исполнителя: записи ``records``, подписанные словами ``words``."""
    names = tuple(str(record["name"]) for record in records)
    return ThemeHits(names=names, query=ThemeQuery(work, (PartQuery(work, words),)), signed=(words, ()))


def whole_order(library: Callable[[], Any], find: Callable[[str], ThemeHits]) -> Callable[[str], ThemeHits]:
    """Поиск одиночной пьесы: ``find`` и записи, где стоят все слова заказа (тональность — не слово названия). Заказ
    любой песни из группы или любой исполнителя, названного одним словом, искать незачем."""
    def look(work: str) -> ThemeHits:
        title = key_slot(work)[0]
        group = ru_group(library(), title)
        if group:
            return _any_of(title, group)
        artist = of_performer(library(), title)
        if artist and len(artist[0]) == 1:
            return _signed_by(title, *artist)
        return with_full_names(library(), title, find(work))
    return look


__all__ = ["FULL_MAX", "Performer", "Signed", "address", "artist_only", "called", "divided", "every_word", "lone_name",
           "named_in_full", "of_performer", "same_artist", "spelled", "whole_order", "with_full_names"]

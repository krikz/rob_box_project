"""Заказ не одной песни, а любой из группы: «новогоднюю песню», «что-нибудь детское», «из мультфильма», «Шаинского»
(#3609).

Песен у нас по нескольку на каждый такой заказ, но ни одну он не называет: поиск по словам «новогоднюю песню» не
находил ничего. Группу задают слова, за которыми стоят песни файла (:mod:`.rtttl_ru`):

* метка песни (``tags``) — :data:`_ASKED`: «новогодняя», «детская», «военных лет», «русская народная»;
* предмет песни — :data:`_ABOUT`: «песню про зиму», но не «сыграй зиму» — это пьеса Вивальди;
* автор (``artist``): «Шаинского», «Максима Дунаевского»;
* фильм или мультфильм (``from``): «из фильма Бриллиантовая рука», а после «из» — и часть названия: «из Электроника».

Метки складываются: «детскую новогоднюю» — и та и другая. Мультфильм и фильм — пожелание: «новогоднюю из фильма»
останется новогодней, когда в фильмах такой нет. Любое слово не о песнях («русский **рок**», «военный **марш**»,
«детский **альбом**») — заказ не группы, его разбирает обычный поиск; назвал человек песню
(:func:`.ru_song_names.named`) — играет она одна.
"""

from __future__ import annotations

from collections import defaultdict
from functools import lru_cache
from itertools import chain
from typing import Any, Dict, FrozenSet, Iterable, Iterator, List, Mapping, NamedTuple, Optional, Set, Tuple

from .rtttl_ru import slug, songs
from .ru_song_names import _SERVICE, _base, _words, held, named

__all__ = ["about_music", "called", "group", "ru_group", "title_of"]

#: Слова заказа подряд, основами.
Key = Tuple[str, ...]


class _Mark(NamedTuple):
    """Слова заказа, за которыми стоят песни ``songs``; ``kind`` — метка, у автора и фильма — «». ``spelled`` — с чего
    начинается слово, без которого основы обманывают: у «Листова» и Ференца Листа она одна, у «Ну, погоди» и «погоды»
    тоже."""

    kind: str
    songs: FrozenSet[str]
    spelled: str = ""


#: Метка — какими словами такие песни просят. ``ours`` — все, кроме ``world``; ``soviet`` — из них те, у которых есть
#: автор: народные старше.
_ASKED = (
    ("christmas", ("новогодняя", "новый год", "рождество", "рождественская", "зимняя", "ёлочная", "дед мороз",
                   "christmas", "new year")),
    ("kids", ("детская", "дети", "детишки", "детство", "детский сад", "малыши", "ребёнок", "внуки")),
    ("folk", ("народная", "застольная")),
    ("war", ("военная", "военных лет", "военных годов", "фронтовая", "девятое мая", "9 мая")),
    ("ours", ("русская", "российская", "отечественная")),
    ("soviet", ("советская", "советский союз", "ссср")),
    ("tv", ("мультфильм", "мультик", "мультяшная", "мультипликационная")),
    ("movie", ("фильм", "кинофильм", "киношная")),
)
#: То же — о чём песня: годится, когда заказ говорит о песне или «про …».
_ABOUT = (("christmas", ("зима", "ёлка", "ёлочка", "снегурочка")), ("war", ("война",)))
#: То же — откуда песня: годится после «из». «Включи кино» — не о песне.
_FROM = (("movie", ("кино",)),)
#: Пожелания, а не условия.
_WISHES = frozenset({"tv", "movie"})
#: Известное каждому из архива рингтонов — к новогодним песням: ``name`` записи и как песню зовут.
_CHRISTMAS = {"jinglebe_6": "Jingle Bells", "lastchri_5": "Last Christmas", "letitsno_2": "Let It Snow",
              "wewishyo": "We Wish You A Merry Christmas"}

_MUSIC = frozenset(map(_base, ("песня", "мелодия", "музыка", "композиция", "саундтрек")))
#: Слова, которые группу не меняют. Среди служебных есть и стили: «русская классика» — это не «Катюша».
_NEUTRAL = (_SERVICE | _MUSIC | frozenset(map(_base, (
    "вещь", "хит", "трек", "весёлая", "грустная", "красивая", "хорошая", "знакомая", "классная", "праздничная",
    "душевная", "самая", "любая", "какая", "нибудь", "что", "или", "для", "гости", "под", "одна", "другая",
    "композитор", "автор", "время", "времена"))
)) - frozenset(map(_base, ("классика", "классическая", "classic", "classical", "чиптюн", "chiptune", "геймер", "gamer",
                           "gamers")))


def _key(text: str) -> Key:
    """Основы слов ``text``. «На новый год» — тоже о новом годе, а «в детской» — уже место."""
    return tuple(before.replace("на ", "") + _base(word) for before, word in _words(text))


def _signed(artist: str) -> Iterator[Tuple[Key, str]]:
    """Как зовут автора: фамилией или с именем, в любом порядке; одно имя — ещё не автор. У одной фамилии на «-ов»,
    «-ев», «-ин» рядом и ``spelled`` — она сама."""
    first, *family = _key(artist) or ("",)
    if family:
        surname = _words(artist)[-1][1]
        yield (*family,), surname if surname.endswith(("ов", "ев", "ин")) else ""
        yield from (((first, *family), ""), ((*family, first), ""))


def _titled(film: str, source: bool) -> Iterator[Tuple[Key, str]]:
    """Как зовут фильм. Выпало из названия короткое слово («**Ну**, погоди») — в ``spelled`` оно; после «из»
    (``source``) хватает и части названия."""
    key = _key(film)
    short = next((word for word in film.lower().split() if not _key(word)), "")
    yield key, short.strip(",")
    if source:
        yield from ((part, "") for part in _parts(key))


def _parts(film: Key) -> Iterator[Key]:
    """Слова названия подряд: «из Простоквашино», «из Ивана Васильевича». Одни общие слова — не название."""
    runs = (film[at:end] for at in range(len(film)) for end in range(at + 1, len(film) + 1))
    return (run for run in runs if not _NEUTRAL.issuperset(run))


@lru_cache(maxsize=1)
def _titles() -> Dict[str, str]:
    """``name`` песен всех групп и как их зовут, в порядке файла."""
    return {**{slug(song["names"][0]): str(song["names"][0]) for song in songs()}, **_CHRISTMAS}


def title_of(name: str) -> str:
    """Как зовут песню группы: «В лесу родилась ёлочка», «Jingle Bells»."""
    return _titles()[name]


@lru_cache(maxsize=1)
def _tagged() -> Dict[str, FrozenSet[str]]:
    """Песни каждой метки; ``all`` — все."""
    out: Dict[str, Set[str]] = defaultdict(set)
    for song in songs():
        ours = "world" not in song["tags"]
        for kind in (*song["tags"], "all", *("ours",) * ours, *("soviet",) * (ours and bool(song["artist"]))):
            out[kind].add(slug(song["names"][0]))
    for kind in ("christmas", "all"):
        out[kind].update(_CHRISTMAS)
    return {kind: frozenset(names) for kind, names in out.items()}


@lru_cache(maxsize=4)
def _index(source: bool, about: bool) -> Dict[Key, _Mark]:
    """Какие слова что значат: ``source`` — после «из», ``about`` — в заказе о песне или «про …»."""
    signed: Dict[Key, Set[str]] = defaultdict(set)
    spelled: Dict[Key, str] = {}
    for song in songs():
        artist = _signed(song["artist"]) if "world" not in song["tags"] else ()
        for key, start in chain(artist, *(_titled(film, source) for film in song.get("from", ()))):
            signed[key].add(slug(song["names"][0]))
            spelled[key] = start
    out = {key: _Mark("", frozenset(names), spelled[key]) for key, names in signed.items()}
    for kind, words in (*_ASKED, *(_ABOUT if about else ()), *(_FROM if source else ())):
        out.update((_key(word), _Mark(kind, _tagged()[kind])) for word in words)
    return out


def _read(text: str, index: Mapping[Key, _Mark]) -> Optional[List[_Mark]]:
    """Метки слов ``text`` по порядку, из нескольких — самая длинная; есть слово не о песнях — ``None``."""
    found: List[_Mark] = []
    said, heard = _key(text), text.replace("ё", "е").split()
    longest, at = max(map(len, index)), 0
    while at < len(said):
        marks = ((size, index.get(said[at:at + size])) for size in range(longest, 0, -1))
        size, mark = next(((size, mark) for size, mark in marks if mark and _heard(mark, heard)), (1, None))
        if mark:
            found.append(mark)
        elif said[at] not in _NEUTRAL:
            return None
        at += size
    return found


def _heard(mark: _Mark, words: Iterable[str]) -> bool:
    """Среди слов заказа есть то, без которого ``mark`` — о другом."""
    return any(word.startswith(mark.spelled) for word in words)


def about_music(text: str) -> bool:
    """Заказ говорит о музыке сам: «новогоднюю **песню**», «**музыку** из мультфильма»."""
    return not _MUSIC.isdisjoint(_key(text))


def _marks(text: str) -> List[_Mark]:
    """Метки заказа; он не о группе песен — пусто."""
    padded = f" {text.lower()} "
    about = about_music(text) or any(word in padded for word in (" про ", " о ", " об "))
    head, _source, tail = padded.partition(" из ")
    before, after = _read(head, _index(False, about)), _read(tail, _index(True, about))
    return [] if before is None or after is None else before + after


def _unsaid(said: Set[str]) -> Iterator[FrozenSet[str]]:
    """Что человек имеет в виду молча: новогодние — только когда о них сказано, а «русская», «советская» — это взрослая
    песня. ``said`` — метки заказа."""
    tagged = _tagged()
    if "christmas" not in said:
        yield tagged["all"] - tagged["christmas"]
    if said <= {"ours", "soviet"}:
        yield tagged["all"] - tagged["kids"]


@lru_cache(maxsize=256)
def group(text: str) -> Tuple[str, ...]:
    """``name`` песен, любую из которых просит ``text``, в порядке файла; просят не группу — ``()``."""
    marks = _marks(text)
    if not marks or named(text):
        return ()
    wishes = [mark.songs for mark in marks if mark.kind in _WISHES]
    found = frozenset.intersection(*([mark.songs for mark in marks if mark.kind not in _WISHES] or wishes))
    for wish in (*wishes, *_unsaid({mark.kind for mark in marks})):
        found = found & wish or found
    return tuple(name for name in _titles() if name in found)


@lru_cache(maxsize=4096)
def called(text: str) -> Tuple[str, ...]:
    """``name`` песен, о которых говорит ``text``: одна по имени или вся группа; ни о каких — ``()``."""
    said = _key(text)
    name = named(text) or next((name for name, title in _CHRISTMAS.items() if _key(title) == said), "")
    return (name,) if name else group(text)


def ru_group(library: Any, work: str) -> Tuple[str, ...]:
    """Песни группы, которую просит заказ ``work``, — те, что у библиотеки есть (:func:`group`)."""
    return tuple(name for name in group(work) if held(library, name))

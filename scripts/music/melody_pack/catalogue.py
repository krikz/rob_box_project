"""Каталог: какие записи есть под каждым именем пьесы и что о ней знаем мы сами."""

from __future__ import annotations

import gzip
import json
import re
import sqlite3
from collections import defaultdict
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path

from melody_pack.lines import RING, RING_VIEWS, Place
from melody_pack.names import is_generic, is_name, is_song, names_of, readable, words_of
from rob_box_music import works

#: Партитуру, которую открывали реже, не берём: чаще всего это чей-то черновик.
SEEN = 60
#: Сколько записей сверяем под одним именем: партитур и рингтонов. Под «вальсом» и «сонатой» живут десятки пьес.
SCORES, RINGS, OF_MANY = 6, 5, 14
#: Известные нам имена: ``имена в каталогах | название; как ещё просят | автор; и чья ещё | какая это песня | запись``.
#: Последнее — если каталог выбирает не ту: начало имени файла или ``ring:имя``. После неё — где в записи мелодия, когда
#: сборщик ошибся и тут: ``#партия``, ``@доля``, с которой петь, и ``=темп`` четвертей в минуту.
KNOWN_FILE = Path(__file__).with_name("known.txt")
_RECORD = re.compile(r"(?P<source>[^#@=]*)(?:#(?P<part>\d+))?(?:@(?P<start>[\d.]+))?(?:=(?P<bpm>[\d.]+))?")


@dataclass(frozen=True)
class Source:
    """Запись пьесы: партитура или рингтон."""

    key: str  # файл партитуры или ``ring:имя``
    title: str
    author: str
    views: int
    tags: tuple = ()
    rtttl: str = ""
    names: tuple = ()  # как ещё просят эту песню
    per_bar: float = 0.0  # четвертей в такте, если рингтон записан тактами


@dataclass(frozen=True)
class Known:
    """Строка ``known.txt``."""

    keys: tuple
    title: str
    names: tuple
    authors: tuple
    mood: str
    source: str = ""
    place: Place = Place()


@dataclass(frozen=True)
class Entry:
    """Имя, которым просят пьесу, и записи, у которых оно есть, — от самой верной."""

    key: str
    spelling: str
    sources: tuple
    known: "Known | None" = None


def scores_of(index: Path) -> list:
    """Партитуры каталога, которые открывали."""
    out = []
    with closing(sqlite3.connect(index)) as db:
        rows = db.execute("SELECT file, title, composer, n_views, genres FROM score_index WHERE n_views >= ?", (SEEN,))
        for file, title, composer, views, genres in rows:
            title, composer = readable(title or ""), readable(composer or "")
            if title and is_song(title, composer):
                out.append(Source(file, title, composer, views, tuple(filter(None, (genres or "").split("-")))))
    return out


def rings_of(archive: Path) -> list:
    """Рингтоны архива: название и исполнитель вычищены, категория каталога — среди слов о пьесе. У тех, что набраны
    в DOS, вместо букв с точками — другие знаки: такие пропускаем."""
    out = []
    with gzip.open(archive, "rt", encoding="utf-8") as stream:
        for record in map(json.loads, stream):
            who = works.clean_identity(record)
            title, artist = " ".join(who.title.split()), readable(who.artist)
            if title and readable(title) == title and is_song(title, artist):
                tags = {str(tag).rpartition(":")[2] for tag in record.get("tags") or ()} | {who.work_type}
                key = RING + str(record["name"])
                out.append(Source(key, title, artist, RING_VIEWS, tuple(sorted(tags - {""})), record["rtttl"]))
    return out


def russian_of(path: Path) -> list:
    """Русские песни робота (``rtttl_ru.jsonl``): в архиве рингтонов их почти нет. Мелодию в них набрали тактами."""
    out = []
    for song in map(json.loads, path.read_text(encoding="utf-8").splitlines()):
        title, *names = song["names"]
        beats, unit = map(int, song["meter"].split("/"))
        record = (RING + "ru/" + title, title, song["artist"], RING_VIEWS, tuple(song["tags"]))
        out.append(Source(*record, f"{title}:{song['notes']}", tuple(names), 4 * beats / unit))
    return out


def known_of(path: Path = KNOWN_FILE) -> list:
    """Таблица известных имён. Строка с «#» — заметка."""
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip() and not line.startswith("#"):
            keys, names, authors, mood, record = (*(field.strip() for field in line.split("|")), "")[:5]
            title, *others = _listed(names)
            keys = tuple(names_of(key)[0][0] for key in _listed(keys))
            out.append(Known(keys, title, tuple(others), _listed(authors), mood, *_record(record)))
    return out


def _record(field: str) -> tuple:
    """Запись, которую мы выбрали сами, и где в ней мелодия."""
    found = _RECORD.fullmatch(field)
    if not found:
        raise ValueError(f"запись в known.txt: {field!r}")
    part, start, bpm = found["part"], found["start"], found["bpm"]
    return found["source"], Place(int(part) if part else None, *(float(one) if one else None for one in (start, bpm)))


def _listed(field: str) -> tuple:
    return tuple(filter(None, (one.strip() for one in field.split(";"))))


def _best(rows: list, most: int) -> list:
    """Записи одного имени: сначала те, у кого оно — всё название. Из рингтонов берём несколько разных."""
    scores = [row for row in rows if not row[2].startswith(RING)]
    rings = [row for row in rows if row[2].startswith(RING)]
    return sorted(scores)[:most] + sorted(rings)[: max(RINGS, most // 2)]


def entries_of(sources: list, known: list) -> list:
    """Имена и записи под ними. Имена одной известной нам пьесы — одна запись."""
    rows = defaultdict(list)
    for source in sources:
        for place, (key, spelling) in enumerate(names_of(source.title, source.author)):
            if is_name(key, place):
                rows[key].append((place, -source.views, source.key, source, spelling))
    out = []
    for one in known:
        found = {}
        for key in one.keys:
            for row in _best(rows.pop(key, []), SCORES):
                found.setdefault(row[2], row)
        chosen = [source for source in sources if one.source and source.key.startswith(one.source)][:1]
        if found or chosen:
            best = _best(list(found.values()), 2 * SCORES)
            theirs = dict.fromkeys([*chosen, *(row[3] for row in best)])
            out.append(Entry(one.keys[0], one.title, tuple(theirs), one))
    for key, found in rows.items():
        best = _best(found, OF_MANY if is_generic(key) else SCORES)
        out.append(Entry(key, min(best)[4], tuple(row[3] for row in best)))
    return out


#: Слова вокруг имени автора и годы его жизни.
_CREDIT = re.compile(
    r"\b(?:orchestrat\w*|edited|ed\.|compos(?:ed|iteur|itie)|music(?:al)?|lyrics|words|written|performed|text|melody"
    r"|tune|unbekannt|misc traditional|traditional|trad\.?|comp\.?|composer|unknown|anon(?:[iy]m\w*)?|various|by|and"
    r"|from|original(?:ly)?(?: (?:artist|song|by))?|artist|author|музыка|слова|муз|сл)\b[.:]?|\(.*?\)|\[.*?\]"
    r"|(?:\bc\.\s*)?(?<!\d)(?:1[5-9]|20)\d\d(?!\d)",
    re.I,
)
#: Дальше — о том, кто перекладывал. Слово бывает приклеено к имени: «Toby FoxArranged by …».
_ARRANGED = re.compile(
    r"(?i:\b(?:re)?arr(?:ang|\b)|\btranscri|\badapt|\W\s*piano$|\bbwv|\bop(?:us|\.) *\d|\n)"
    r"|(?<=\w)(?:(?:Re)?Arr(?:ang|\b)|arr\.|(?i:transcri)|Piano\b|Cover\b|Recreated|Opus\b|Op\.)"
)
#: «Исполнитель», который на деле — раздел каталога, народ или место, откуда пьеса.
_NOT_PEOPLE = re.compile(
    r"christmas|\bcarols?\b|anthem|nursery|\bthemes?\b|soundtrack|\btv\b|movies?|folk|public domain|bollywood"
    r"|\bhymns?\b|\bshanty\b|ringtone|^misc\b|^nokia|^(?:the )?(?:musicals|irish|arabic|kurdish|koerdisch|religious"
    r"|german|french|russian|other|wwf|sinterklaas|songs?|tunes?|jewish|hebrew|children|none|test|piano|cover"
    r"|(?:русская )?народная.*)$",
    re.I,
)


def _credited(author: str) -> str:
    """Первый, кто назван до слов «аранжировка» и «обработка»."""
    head = _ARRANGED.split(author, maxsplit=1)[0]
    name = re.sub(r"\s+", " ", _CREDIT.sub(" ", head)).strip(" .,;:/-–&*(")
    if _NOT_PEOPLE.search(name) or not re.search(r"(?=\w*[^\W\d])\w\w", name):
        return ""
    return name if len(name) <= 40 else name[:40].rpartition(" ")[0] or name[:40]


def author_of(sources) -> str:
    """Чья это пьеса: кого назвали в большинстве записей, а при равенстве — в самой известной."""
    spelled, votes = {}, defaultdict(float)
    for source in sorted(sources, key=lambda one: -one.views):
        name = _credited(source.author)
        for surname in words_of(name)[-1:]:
            spelled.setdefault(surname, name)
            votes[surname] += 1
    return spelled[max(votes, key=votes.get)] if votes else ""

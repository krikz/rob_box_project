"""Собрать библиотеку мелодий колонки (#5027): каталог партитур и рингтонов → файл ``songs.db``.

Чужих слов и записей в файле нет: ноты куплета, аккорды и имена. Слоги и хор раскладывает колонка.

    PYTHONPATH=scripts/music:src/rob_box_mcp_tools python -m melody_pack.build --station ../rob_box_station \\
        --index score_index.db --scores scores/ --rings rtttl_melodies.jsonl.gz --russian rtttl_ru.jsonl --out songs.db

Весь порядок — ``docs/runbooks/station-igor-install.md``, «Библиотека настоящих мелодий».
"""

from __future__ import annotations

import argparse
import functools
import itertools
import json
import pickle
import re
import statistics
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field, replace
from pathlib import Path

from melody_pack import cast
from melody_pack.catalogue import Entry, author_of, entries_of, known_of, rings_of, russian_of, scores_of
from melody_pack.chords import chords_of
from melody_pack.cut import Verse, best_verse, phrases_of
from melody_pack.lines import RING, line_of_ring, lines_of_score, with_pickup
from melody_pack.names import called_in, is_generic, names_of
from melody_pack.people import called, people_of, same_person
from melody_pack.versions import KNOWN_VIEWS, SHORTEST, WINDOW, pieces_of
from rob_box_music.arrange import theme_align

#: Сколько пьес держим под одним именем. Под «вальсом» и «сонатой» их ищут по автору.
PIECES, OF_MANY = 3, 8
#: Известная нам пьеса важнее любой другой: её мы выписали сами.
KNOWN_WEIGHT = 40.0
#: Короче — обрывок: ради него рот не открывают.
SCRAP_S = 6.0
#: Словарь сжатия — не длиннее окна deflate.
DICTIONARY = 32_000


@dataclass
class Found:
    """Пьеса, найденная под одним именем."""

    key: str
    spelling: str
    weight: float
    source: str  # запись, из которой взят куплет
    sources: tuple  # все записи этой пьесы
    verse: Verse
    names: list = field(default_factory=list)
    known: "object | None" = None


@functools.lru_cache(maxsize=256)
def _score_lines(path: Path, views: int, part: "int | None") -> tuple:
    return tuple(lines_of_score(path, views, part))


def _lines(entry: Entry, scores: Path, pickups: dict, ours: dict) -> list:
    """Линии всех записей имени. ``ours`` — записи, в которых место мелодии нашли мы сами."""
    out = []
    for source in entry.sources:
        if source.key.startswith(RING):
            line = line_of_ring(source.key[len(RING) :], source.rtttl, source.per_bar)
            out += [line] * (len(line.notes) >= 2)
        else:
            part = ours[source.key].part if source.key in ours else None
            out += with_pickup(_score_lines(scores / source.key, source.views, part), pickups.get(source.key))
    return out


def found_under(entry: Entry, scores: Path, pickups: dict) -> list:
    """Пьесы, которые живут под этим именем, — от самой известной. ``pickups`` — затакты партитур по имени файла."""
    chosen, known = (entry.known.source, entry.sources) if entry.known else ("", ())
    sure, out = {one.key: entry.known.place for one in known if one.key.startswith(chosen)}, []
    lines = _lines(entry, scores, pickups, sure)
    for piece in pieces_of(lines, sure)[: OF_MANY if is_generic(entry.key) else PIECES]:
        theme, verse = best_verse(piece, chosen)
        if verse.beats * verse.second >= SCRAP_S:
            out.append(Found(entry.key, entry.spelling, piece.weight, theme.line.source, piece.sources, verse))
    return out


def claimed(entry: Entry, found: list, people: list) -> list:
    """Те же пьесы, и та, о которой строка ``known.txt``, знает это: в ней наша запись, или автор тот же, или она самая
    известная. Зовутся все так, как в их собственных записях."""
    sources = {source.key: source for source in entry.sources}
    out = [replace(one, names=[name for key in one.sources for name in sources[key].names]) for one in found]
    if entry.known and out:
        chosen = entry.known.source
        first = [one for one in out if chosen and one.source.startswith(chosen)]
        theirs = [
            one
            for one in out
            if any(same_person(entry.known.authors, sources[key].author, people) for key in one.sources)
        ]
        mine = (first or theirs or out)[0]
        mine.known, mine.weight = entry.known, mine.weight + KNOWN_WEIGHT
        for one in out:
            if one is not mine:
                one.key, one.spelling = names_of(sources[one.source].title, sources[one.source].author)[0]
    for one in out:
        records = sorted((sources[key] for key in one.sources), key=lambda source: -source.views)
        one.spelling = called_in(one.key, [(source.title, source.author) for source in records]) or one.spelling
    return out


def _job(task: tuple) -> tuple:
    entry, scores, pickups = task
    try:
        return entry, found_under(entry, scores, pickups), ""
    except (ArithmeticError, LookupError, OSError, TypeError, ValueError) as exc:
        return entry, [], f"{type(exc).__name__}: {exc}"


def _mark(entry: Entry) -> tuple:
    """Примета имени: те же записи и тот же выбор — тот же разбор. Ноты русских песен правим мы сами: их сверяем."""
    chosen = (entry.known.source, entry.known.place) if entry.known else ""
    return entry.key, tuple(source.key + source.rtttl * bool(source.per_bar) for source in entry.sources), chosen


def parsed(entries: list, tasks, jobs: int, done: dict) -> dict:
    """Разбор имён: примета имени → пьесы под ним. ``done`` — разобранное раньше, второй раз его не считают."""
    began, failed = time.monotonic(), []
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for number, (entry, pieces, trouble) in enumerate(pool.map(_job, tasks(entries), chunksize=8), 1):
            if trouble:
                failed.append(f"{entry.key}: {trouble}")
            else:
                done[_mark(entry)] = pieces
            if number % 1000 == 0:
                print(f"{number} имён, {time.monotonic() - began:.0f} с", flush=True)
    print(f"разобрано {len(entries)}, не прочлось {len(failed)}", *failed[:10], sep="\n  ", flush=True)
    return done


class Tunes:
    """Мелодии принятых пьес: у кого из них звучит то же самое."""

    #: Столько интервалов подряд — уже примета мелодии, а не случайность; столько общих примет ждём от чужих по имени.
    _RUN, _MUCH = 5, 6
    #: Скольких самых похожих сверяем нота в ноту: сверка дорогая.
    _NEAR = 25

    def __init__(self):
        self._where = defaultdict(set)
        self._found = {}

    def _signs(self, heights: list) -> set:
        steps = [b - a for a, b in zip(heights, heights[1:])]
        runs = (tuple(steps[at : at + self._RUN]) for at in range(len(steps) - self._RUN + 1))
        return {run for run in runs if len(set(itertools.accumulate(run, initial=0))) >= 3}

    def add(self, one: Found) -> None:
        self._found[id(one)] = one
        for sign in self._signs(one.verse.heights):
            self._where[sign].add(id(one))

    def twin(self, heights: list, akin) -> "Found | None":
        """Пьеса с той же мелодией. ``akin(пьеса)`` — родня ли она по имени или записи: родне верим на слово, а чужим
        мелодиям надо совпасть почти нота в ноту: простые песенки похожи друг на друга."""
        shared = Counter(number for sign in self._signs(heights) for number in self._where.get(sign, ()))
        for number, count in shared.most_common(self._NEAR):
            other = self._found[number]
            level = 0.75 if akin(other) else 0.88
            if (level < 0.8 or count >= self._MUCH) and _alike(heights, other.verse.heights) >= level:
                return other
        return None


def _alike(one: list, other: list) -> float:
    """Насколько начало одной мелодии слышно в другой: 0…1."""
    pairs = ((one, other[:WINDOW]), (other, one[:WINDOW]))
    hits = [theme_align.best_match({"": whole}, [window]) for whole, window in pairs if len(window) >= SHORTEST]
    return max((hit[0] for hit in hits if hit), default=0.0)


def _akin(key: str, sources: tuple):
    """Родня пьесы: общая запись или имя, в котором есть все слова другого."""
    words, records = set(key.split()), set(sources)

    def akin(other: Found) -> bool:
        theirs = set(other.key.split())
        return bool(records & set(other.sources)) or words <= theirs or theirs <= words

    return akin


def united(found: list) -> list:
    """Пьесы без повторов: та же мелодия под другим именем добавляет к первой это имя. Свой список разводим сами: в
    нём похожие простые песенки — разные."""
    kept, tunes = [], Tunes()
    for one in sorted(found, key=lambda one: (-one.weight, one.key)):
        twin = tunes.twin(one.verse.heights, _akin(one.key, one.sources))
        if twin is None or (one.known and twin.known):
            kept.append(one)
            tunes.add(one)
            twin = one
        twin.names += [one.spelling, one.key, *one.names]
    return kept


#: Хвост названия, который не произносят: тональность и то, что в скобке осталось без пары.
_TAIL = re.compile(
    r"\s+[-–—]\s*[A-H](?:[b#♭♯]|\s*(?:flat|sharp))?(?:\s*(?:major|minor|maj|min|m))?$|\s*\[[^\]]*$", re.I
)


def _nice(spelling: str) -> str:
    """Название, которое произнесут: без тональности и знаков ударения, не заглавными и не строчными."""
    text = re.sub(r"(?<=[а-яё])\u0301", "", spelling, flags=re.I)
    text = _TAIL.sub("", text).strip(" -–—") or spelling
    if text.isupper() and len(text) > 4:
        return text.title()
    return text if any(sign.isupper() for sign in text) else text[:1].upper() + text[1:]


def _moved(phrases: tuple, verse: Verse) -> tuple:
    """Мелодия в до мажоре или ля миноре: одинаковые ходы записаны одинаково, и файл сжимается лучше."""
    step = -((verse.tonic - (9 if verse.minor else 0)) % 12)
    middle = statistics.median(verse.heights) + step
    while middle < 60:
        step, middle = step + 12, middle + 12
    while middle >= 72:
        step, middle = step - 12, middle - 12
    return tuple(tuple((midi + step if midi else 0, beats) for midi, beats in phrase) for phrase in phrases), step


def song_of(found: Found, people: list, words: tuple) -> dict:
    """Запись для ``station_library.write_library``. ``people`` — имена автора, ``words`` — слова о мелодии."""
    voice, (style, slot) = cast.voice_of(found.verse, words), cast.style_of(found.verse, words)
    phrases, step = _moved(phrases_of(found.verse), found.verse)
    chords = "".join(
        chr((ord(sign.upper()) - ord("A") + step) % 12 + ord("A" if sign.isupper() else "a"))
        for sign in chords_of(found.verse, slot)
    )
    title = found.known.title if found.known else _nice(found.spelling)
    names = [*(found.known.names + found.known.keys if found.known else ()), *found.names]
    return {
        "title": title, "author": people[0] if people else "", "people": people, "mood": ", ".join(cast.told(words)),
        "names": list(dict.fromkeys(names)), "voice": voice, "style": style, "bpm": round(found.verse.bpm, 1),
        "slot": slot, "pickup": round(found.verse.pickup, 3), "phrases": phrases, "chords": chords,
    }  # fmt: skip


def songs_of(kept: list, listed: list, people: list, jobs: int) -> list:
    """Записи всех пьес. Аккорды подбирать долго, поэтому — процессами."""
    sources, by_author = {source.key: source for source in listed}, cast.genres_by_author(listed)
    names, words = [], []
    for one in kept:
        own = [sources[key] for key in one.sources]
        authors = one.known.authors if one.known else (author_of(own),)
        names.append(list(dict.fromkeys(name for author in authors for name in called(author, people))))
        words.append(cast.words_about(own, by_author, one.known.mood if one.known else ""))
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        return list(pool.map(song_of, kept, names, words, chunksize=32))


def dictionary_of(records: list) -> bytes:
    """Словарь сжатия: типичные записи. Ближе к концу — самые похожие на остальные, их достать дешевле."""
    step = max(1, len(records) // 150)
    return "\n".join(records[::step]).encode("utf-8")[-DICTIONARY:]


def worth_a_look(entry: Entry) -> bool:
    """Одинокую партитуру без просмотров подтвердить нечем."""
    first = entry.sources[0]
    return bool(entry.known) or len(entry.sources) > 1 or first.key.startswith(RING) or first.views >= KNOWN_VIEWS


def _tasks(entries: list, scores: Path, pickups: "Path | None") -> list:
    """Задания процессам: имя, каталог партитур и затакты тех из них, что живут под этим именем."""
    rows = map(json.loads, pickups.read_text(encoding="utf-8").splitlines()) if pickups else ()
    beats = {row["file"]: row for row in rows if "parts" in row}
    return [
        (entry, scores, {one.key: beats[one.key] for one in entry.sources if one.key in beats}) for entry in entries
    ]


def _parsed_before(path: "Path | None") -> dict:
    return pickle.loads(path.read_bytes()) if path and path.exists() else {}


def main(argv: "list | None" = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for name in ("station", "index", "scores", "rings", "out"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--russian", type=Path, help="русские песни робота: rtttl_ru.jsonl")
    parser.add_argument("--pickups", type=Path, help="затакты партитур: их пишет pickups.py")
    parser.add_argument("--need", type=Path, help="записать сюда имена нужных партитур и выйти: весь каталог — 1,6 ГБ")
    parser.add_argument("--only", default="", help="только имена с этими словами, через запятую")
    parser.add_argument("--limit", type=int, default=20_000, help="не больше стольких пьес")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument(
        "--parsed", type=Path, help="разбор прошлого раза: считаем только новое. Сменился код — удалить"
    )
    parser.add_argument("--report", type=Path, help="сюда — что взято: JSON по строке на пьесу")
    args = parser.parse_args(argv)
    sys.path.insert(0, str(args.station / "scripts"))
    import station_library

    began, people, known = time.monotonic(), people_of(), known_of()
    listed = scores_of(args.index) + rings_of(args.rings) + (russian_of(args.russian) if args.russian else [])
    entries = [entry for entry in entries_of(listed, known) if worth_a_look(entry)]
    absent = set(known) - {entry.known for entry in entries}
    print("нет в каталоге:", *sorted(one.title for one in absent), sep="\n  ", flush=True)
    only = [word.strip() for word in args.only.split(",") if word.strip()]
    entries = [entry for entry in entries if not only or any(word in entry.key for word in only)]
    if args.need:
        needed = {source.key for entry in entries for source in entry.sources if not source.key.startswith(RING)}
        args.need.write_text("".join(f"{name}\n" for name in sorted(needed)), encoding="utf-8", newline="\n")
        print(f"имён {len(entries)}, партитур для них {len(needed)}")
        return 0
    done = _parsed_before(args.parsed)
    fresh = [entry for entry in entries if _mark(entry) not in done]
    print(f"записей {len(listed)}, имён {len(entries)}, из них новых {len(fresh)}", flush=True)
    parsed(fresh, functools.partial(_tasks, scores=args.scores, pickups=args.pickups), args.jobs, done)
    if args.parsed:
        args.parsed.write_bytes(pickle.dumps(done))
    found = [one for entry in entries for one in claimed(entry, done.get(_mark(entry), ()), people)]
    kept = united(found)[: args.limit]
    print(f"пьес без повторов {len(kept)} из {len(found)}, {time.monotonic() - began:.0f} с", flush=True)
    songs = songs_of(kept, listed, people, args.jobs)
    station_library.write_library(args.out, songs, dictionary_of([station_library.pack_song(song) for song in songs]))
    if args.report:
        with args.report.open("w", encoding="utf-8", newline="\n") as stream:
            for one, song in zip(kept, songs):
                row = {**song, "weight": round(one.weight, 2), "source": one.source, "sources": one.sources}
                stream.write(json.dumps(row, ensure_ascii=False) + "\n")
    print(f"пьес {len(songs)}, файл {args.out.stat().st_size / 1e6:.2f} МБ, {time.monotonic() - began:.0f} с")
    return 0


if __name__ == "__main__":
    from melody_pack.build import main  # noqa: F811 — разбор на диске помнит, из какого модуля его классы

    raise SystemExit(main())

"""Как петь мелодию: слова о ней, чей голос, чем держать ход."""

from __future__ import annotations

import re
import statistics
from collections import Counter, defaultdict

from melody_pack.cut import Verse
from melody_pack.names import plain, words_of

#: Жанр каталога → слово, по которому мелодию попросят. Остальные жанры ни о чём не говорят.
_GENRES = {
    "classical": "классическая",
    "soundtrack": "саундтрек",
    "movie": "из кино",
    "film_theme": "из кино",
    "tv": "из сериала",
    "tv_theme": "из сериала",
    "game": "из игры",
    "game_theme": "из игры",
    "rock": "рок",
    "metal": "метал",
    "pop": "поп",
    "disco": "диско",
    "electronic": "электронная",
    "hiphop": "хип-хоп",
    "rbfunksoul": "соул",
    "reggaeska": "регги",
    "country": "кантри",
    "jazz": "джаз",
    "blues": "блюз",
    "folk": "народная",
    "worldmusic": "народная",
    "religiousmusic": "церковная",
    "anthem": "гимн",
    "christmas": "новогодняя",
}
#: То же по названию: каталог жанров половины записей не знает.
_TITLES = (
    ("новогодняя", r"christmas|\bxmas\b|\bcarols?\b|\bnoel\b|jingle|santa claus|frosty the|rudolph|reindeer"
     r"|holy night|silent night|feliz navidad|let it snow|winter wonderland|deck the hall|first noel|новогод|елочк"
     r"|elochk|рождеств"),
    ("из игры", r"undertale|deltarune|\bzelda\b|\bmario\b|pokemon|minecraft|final fantasy|kirby|\bsonic\b|skyrim"
     r"|\bhalo\b|touhou|\bdoom\b|terraria|tetris|hollow knight|kingdom hearts|\bfnaf\b|five nights|chrono trigger"
     r"|earthbound|animal crossing|persona \d|castlevania|mega ?man|metroid|cuphead|stardew|assassin|genshin|witcher"
     r"|nier"),
    ("из кино", r"star wars|harry potter|lord of the rings|pirates of the caribbean|jurassic|titanic|indiana jones"
     r"|james bond|godfather|interstellar|hobbit|amelie|from the movie|film version"),
    ("из мультфильма", r"\bdisney|frozen|lion king|aladdin|little mermaid|beauty and the beast|toy story|\bmoana\b"
     r"|shrek|spirited away|totoro|howl|ghibli|mulan|pocahontas|\bcoco\b|simpsons|spongebob|mononoke|kiki"),
    ("колыбельная", r"lullaby|wiegenlied|berceuse|cradle song|колыбельн"),
    ("детская", r"nursery|twinkle|old macdonald|baby shark|itsy bitsy|mary had a little|london bridge|row your boat"
     r"|\babc\b|детск"),
    ("гимн", r"national anthem|\bhymne? national|state anthem|\bгимн\b|marseillaise|star spangled"),
)  # fmt: skip
_TITLES = tuple((word, re.compile(pattern)) for word, pattern in _TITLES)
#: Музыка, под которую не топают: ей нужно гудение, а не битбокс. Но под весёлую — топают, хоть она и народная.
_CALM = {"классическая", "церковная", "гимн", "колыбельная", "народная", "романс", "грустная", "лирическая"}
_LIVELY = {"весёлая", "танец"}
#: А под эту не вальсируют, хоть она и на три: «Священная война».
_SOLEMN = {"гимн", "военная", "церковная"}
_MANLY = {"рок", "метал", "хип-хоп", "гимн", "блюз"}
#: Чей голос, можно сказать и прямо — среди слов о мелодии.
_SAID = {"мужской голос": "male", "женский голос": "female", "детский голос": "child"}
#: Доля записей пьесы, с которой слово о ней верно, и сколько таких слов держим.
_SHARE, _WORDS = 0.3, 2


def genres_by_author(sources) -> dict:
    """Чем известен автор: жанр его пьес, которых каталог не разметил."""
    votes = defaultdict(Counter)
    for source in sources:
        author = frozenset(words_of(source.author))
        for tag in source.tags:
            if tag in _GENRES and author:
                votes[author][_GENRES[tag]] += 1
    return {author: count.most_common(1)[0][0] for author, count in votes.items()}


def words_about(sources, by_author: dict, known: str = "") -> tuple:
    """Слова о мелодии: сказанное нами, приметы названия, жанр каталога."""
    votes = Counter()
    for source in sources:
        genres = {_GENRES[tag] for tag in source.tags if tag in _GENRES}
        title = plain(source.title)
        named = {word for word, pattern in _TITLES if pattern.search(title)}
        if not genres | named:
            genres = {by_author.get(frozenset(words_of(source.author)), "")} - {""}
        votes.update(genres)
        votes.update({word: 1.5 for word in named})
    heard = [word for word, count in votes.most_common(_WORDS + 1) if count >= _SHARE * len(sources)]
    if "саундтрек" in heard and any(word.startswith("из ") for word in heard):
        heard.remove("саундтрек")
    ours = [word.strip() for word in known.split(",") if word.strip()]
    return tuple(dict.fromkeys((*ours, *(heard[:_WORDS] if not ours else ()))))


def voice_of(verse: Verse, words: tuple) -> str:
    """Чей голос: гимн и рок — мужчина, ёлочка — ребёнок, если ему хватит размаха. Остальное — женщина."""
    heights = verse.heights
    for word in words:
        if word in _SAID:
            return _SAID[word]
    if set(words) & _MANLY or statistics.median(heights) < 60:
        return "male"
    if set(words) & {"детская", "новогодняя", "из мультфильма"} and max(heights) - min(heights) <= 14:
        return "child"
    return "female"


def told(words: tuple) -> tuple:
    """Слова, по которым мелодию просят: «женский голос» к ним не относится."""
    return tuple(word for word in words if word not in _SAID)


def style_of(verse: Verse, words: tuple) -> tuple:
    """``(вид сопровождения, долей на аккорд)``: «b» — битбокс и бас, «w» — вальс, «c» — гудение."""
    second, bar = verse.second, verse.per_bar
    if bar % 3 == 0:
        if verse.sure and second >= 0.27 and ("вальс" in words or not set(words) & _SOLEMN):
            return "w", 3.0
        return "c", 3.0 if 3 * second >= 0.9 or bar == 3 else 6.0
    if bar != 4:
        return "c", bar
    lively = bool(set(words) & _LIVELY)  # быстрая «Летка-енка» в 157 ударов записана здесь как 78
    if verse.sure and verse.bpm >= (70 if lively else 80) and (lively or not set(words) & _CALM):
        return "b", 2.0
    return "c", 2.0 if 2 * second >= 1.0 else 4.0

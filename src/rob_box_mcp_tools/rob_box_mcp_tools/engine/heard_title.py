"""Название заказа на слух: «раннинг ап дэд хилл» — «Running Up That Hill» (#4016, #3609).

Распознавание пишет английские названия русскими буквами и режет их не по словам («с тейрвой ту хэвон»), поэтому вся
фраза сверяется по звукам с именами архива (:mod:`..core.title_sound`). Здесь — какие имена сверять
(:func:`archive_names`), какие слова заказа звучат (:func:`_spoken`) и насколько верить находке:

* **уверенная** (:attr:`Heard.sure`) — почти без правок: это она и есть, модель не нужна;
* **догадка** — правок больше (до :data:`GUESS`), а слов архив не понял больше, чем понял: решает модель, а пока она
  молчит — играет догадка (``engine.request_slots``). Исполнитель догадкой не бывает.

Напев и повтор слога — не название (#4159): «там там там» звучит как «Dam Dam» чем угодно, кроме смысла. На слух не
проверяется и понятое: одно слово, которое архив знает («валькирии») или которое называет род пьесы («полонез»), или
имя, которое само называет мелодию или автора («что-то похожее на **марио**»).
"""

from __future__ import annotations

import re
import threading
from collections import Counter
from dataclasses import dataclass, replace
from typing import Any, Callable, Iterator, List, Optional, Tuple

from rob_box_music.instruments import instrument_word

from ..core.rtttl_library import signed_titles
from ..core.title_sound import Sounding, SoundName, TitleSounds, name_sound
from .search import (ASK_WORDS, FORMS, _STOP, _WORD_RE, Term, names_itself, rarely_named, stem, title_span,
                     title_word)

#: Правок на звук, с которыми находка ещё годится в догадки, и сколько звуков для этого должно прозвучать: коротких
#: слов, похожих друг на друга, слишком много.
GUESS = 0.16
GUESS_SOUNDS = 9
#: Звуков в повторяемом слове меньше — это напев, а не название.
WORD_SOUNDS_MIN = 4
#: Партитуру открывали столько раз — её название могут назвать.
VIEWS_MIN = 300
#: Слов в названии партитуры больше — это уже подпись, а не название.
WORDS_MAX = 9
_CYRILLIC_RE = re.compile(r"[а-яё]", re.IGNORECASE)
_BRACKETS_RE = re.compile(r"[(\[{].*?[)\]}]")
_PARTS_RE = re.compile(r"\s+[-–—|/]\s+|:\s+|\s{2,}")


@dataclass(frozen=True)
class Heard:
    """Название заказа на слух. ``words`` — слова названия так, как их записало распознавание (без служебных, слов
    просьбы и инструмента); ``known`` и ``unknown`` — сколько слов названия архив знает и не знает
    (:func:`.search.title_span`); ``found`` — имя архива, которое звучит как заказ, ``sure`` — уверенно; ``rare`` —
    понятые слова редкие и сами называют мелодию (:func:`.search.rarely_named`: «черная жемчужина пиратов»); ``named`` —
    понятое слово само называет мелодию или автора (:func:`.search.names_itself`: «без сета, просто Баха»)."""

    words: Tuple[str, ...] = ()
    known: int = 0
    unknown: int = 0
    found: Optional[SoundName] = None
    sure: bool = False
    rare: bool = False
    named: bool = False

    @property
    def unclear(self) -> bool:
        """Непонятых слов названия больше, чем понятых."""
        return self.unknown > self.known

    @property
    def truncated(self) -> bool:
        """Поиск по одним понятым словам молча потерял бы название: «абырвалг шмабырвалг хилл» → «хилл» (слово полусотни
        записей). Понятых нет — ищется фраза целиком; понятые редкие (``rare``) или сами называют мелодию или автора
        (``named``) — они и есть название; урезания нет."""
        return self.unclear and self.known > 0 and not (self.rare or self.named)

    @property
    def name(self) -> str:
        """Исполнитель и название находки, как в архиве; не нашлось — «»."""
        return f"{self.found.artist} {self.found.title}".strip() if self.found else ""


def _spoken(text: str) -> str:
    """Слова, которые звучат названием: без слов просьбы и инструмента с его предлогом («на балалайке и гуслях»);
    служебные остаются — «он» и «ин» бывают английскими."""
    out: List[str] = []
    for word in _WORD_RE.findall(text.lower().replace("ё", "е")):
        if instrument_word(word):
            while out and out[-1] in _STOP:
                out.pop()
        elif word not in ASK_WORDS:
            out.append(word)
    return " ".join(out)


def _hum(spoken: str) -> bool:
    """Напев: повтор короткого слога («там там там», «бум бум»). «Мани мани мани» — уже название."""
    first, *rest = spoken.split()
    return bool(rest) and set(rest) == {first} and len(name_sound(first)) < WORD_SOUNDS_MIN


def _nearest(sounds: TitleSounds, text: str, said: str) -> Optional[Sounding]:
    """Имя архива, ближе всего звучащее как название ``text`` — и вместе со словом, которое стоит перед ним в словах
    человека ``said``: грамматика снимает «рок» и «бит» как род музыки, а в «Rock Around The Clock» и «Beat It» они —
    первые слова названия."""
    title = text.lower().replace("ё", "е")
    before, found, _after = said.lower().replace("ё", "е").partition(title)
    lead = before.split()[-1:] if found and title.strip() else []
    forms = dict.fromkeys(_spoken(form) for form in (title, " ".join((*lead, title))))
    near = [hit for form in forms if form and not _hum(form) if (hit := sounds.nearest(form)) is not None]
    return min(near, key=lambda hit: hit.edits, default=None)


def _by_sound(heard: Heard, text: str) -> bool:
    """Сверять ли название на слух: оно записано по-русски и ещё не понято — ни словом, которое само называет мелодию
    или автора, ни единственным словом, которое архив знает или которое называет род пьесы."""
    if heard.named or not _CYRILLIC_RE.search(text):
        return False
    return len(heard.words) > 1 or heard.unknown > 0 and stem("".join(heard.words)) not in FORMS


def _trusted(near: Optional[Sounding], unclear: bool) -> Optional[Sounding]:
    """Находка, которой верим: уверенная — всегда, похожая — догадкой, если непонятых слов больше, чем понятых."""
    if near is None or near.sure:
        return near
    guess = unclear and near.name.title and near.edits <= GUESS and near.sounds >= GUESS_SOUNDS
    return near if guess else None


def heard_title(library: Any, text: str, said: str = "",
                sounds: Callable[[], Optional[TitleSounds]] = lambda: None) -> Heard:
    """Название заказа на слух. ``text`` — название от грамматики, ``said`` — слова человека целиком (по умолчанию —
    ``text``), ``sounds`` — указатель имён архива (:func:`title_sounds`); нет — только счёт понятых слов."""
    span = title_span(library, text)
    known: List[Term] = [term for found in span for term in found]
    count = sum(map(bool, span))
    words = tuple(filter(title_word, _WORD_RE.findall(text.lower().replace("ё", "е"))))
    heard = Heard(words, count, len(span) - count, named=any(map(names_itself, known)))
    index = sounds() if _by_sound(heard, text) else None
    if index is None:
        return heard
    near = _trusted(_nearest(index, text, said or text), heard.unclear)
    if near is not None:
        return replace(heard, found=near.name, sure=near.sure)
    return replace(heard, rare=heard.unclear and bool(known) and bool(rarely_named(library, known)))


def _parts(title: str) -> List[str]:
    """Части записи каталога, каждая из которых может быть названием: «Moonlight Sonata - Beethoven (easy)»."""
    return [part.strip() for part in _PARTS_RE.split(_BRACKETS_RE.sub(" ", title)) if part.strip()]


def archive_names(library: Any, scores: Any) -> Iterator[SoundName]:
    """Имена, которые узнаются на слух: у рингтонов — названия, исполнители (записей больше одной) и «исполнитель +
    название»; у партитур, которые открывали не меньше :data:`VIEWS_MIN` раз, — части названия."""
    signed = [(part, artist) for title, artist in signed_titles(library) for part in _parts(title)[:1]]
    titles, artists = Counter(title.lower() for title, _a in signed), Counter(artist.lower() for _t, artist in signed)
    for title, artist in signed:
        yield SoundName(title, known=titles[title.lower()])
        if artist and artists[artist.lower()] > 1:
            yield SoundName(artist=artist, known=artists[artist.lower()])
            yield SoundName(title, artist, titles[title.lower()])
    for row in scores.rows() if hasattr(scores, "rows") else ():
        if (row.get("n_views") or 0) >= VIEWS_MIN:
            yield from (SoundName(part) for part in _parts(str(row.get("title") or ""))
                        if len(part.split()) <= WORDS_MAX and len(name_sound(part)) > 2)


_LOCK = threading.Lock()
_BUILT: List[Tuple[Any, Any, TitleSounds]] = []


def title_sounds(library: Any, scores: Any) -> Optional[TitleSounds]:
    """Указатель имён архива по звучанию: строится один раз — прогревом при старте, без него первым заказом. Архива
    нет — ``None``."""
    if library is None:
        return None
    with _LOCK:
        if not (_BUILT and _BUILT[0][0] is library and _BUILT[0][1] is scores):
            _BUILT[:] = [(library, scores, TitleSounds(archive_names(library, scores)))]
        return _BUILT[0][2]


__all__ = ["GUESS", "Heard", "archive_names", "heard_title", "title_sounds"]

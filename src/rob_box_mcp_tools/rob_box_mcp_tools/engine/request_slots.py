"""Фраза заказа одиночной пьесы → слоты, проверенные каталогом (#3609; ADR-0157 §2.1, ADR-0148).

Тот же путь, что у тем сетов (``engine.theme_links``): прямой разбор кодом → только непонятое — LLM по узкой схеме
(``rob_box_music.request_slots``) → **каждое поле проверяет код каталогом** → проверенное кешируется (вопрос, проверка
и кэш — :mod:`.slot_answers`).

1. **Код первым.** Название берёт грамматика заказа (``MediaCommand``: инструмент, стиль, настроение — её слоты),
   слова названия — словарь поиска (``search.terms``: семена реестра, алиасы, слова архива RTTTL, исправление
   безударной гласной #3602). Все слова известны — LLM не зовётся (``source=code``): «сыграй к Элизе».
2. **Название каталога словами человека.** Русская песня библиотеки (:meth:`Catalog.own`: «голубой вагон»), любая из
   группы (:meth:`Catalog.group`: «новогоднюю песню», «из мультфильма») и любая исполнителя, если назван он один
   (:meth:`Catalog.artist`: «Queen», «песню группы Kiss»), дальше не разбираются — как и частый заказ, ответ на
   который готов заранее (:meth:`RequestSlotParser.ready`: «полёт шмеля»). Слово архиву RTTTL не
   знакомо, а пьеса с таким названием есть (``named``: ``piece.whole_title``) — «на сопках маньчжурии»; или знакомо
   каждое, но вместе они — одно название («happy new year» — не «Happy»). Она и играет: LLM перевела бы название («в
   лесу родилась ёлочка» — «The Little Fir Tree») на пьесу, которая не собралась (живой заказ 24.12).
3. **Непонятые слова** (нет написания в архиве: «полет», «ебанем») — в строку поиска не идут (на них
   ``theme_search`` тратил 1.8 с на сегментацию, #3608); ответ на эту фразу уже есть — в кэше разборов или в памяти
   прошлых запусков (:mod:`.slot_memory`) — он (``source=cache``); иначе LLM, ждём не дольше
   :data:`knowledge.REQUEST_SLOTS_WAIT_MS` (провайдер — LLM-ступени выбора, ``llm_harness``).
   Так же спрашивается заказ, из которого поиск выбросил короткое слово названия («кристмас **три**»), заказ с
   обращением («доктор марио» — не «Doctor Jones») и заказ, чьи слова стоят в каталоге только порознь
   (:meth:`Catalog.apart`: «Massive Attack» — не «Massive»).
4. **Проверка каталогом**: композитор — поле «композитор» индекса партитур или ``artist`` записей RTTTL (имя целиком:
   «Massive Attack» — не «Rush 'n Attack»); произведение — записи RTTTL со всеми словами названия
   (``theme_links.verify``) или партитуры с полным совпадением названия;
   инструмент, стиль, настроение, режим — перечни ``knowledge`` (схема). Не подтвердилось — поле пустое, в лог
   «отброшено». Подтверждённое произведение играется само: свежесть его не вытесняет (``piece.levels``).
5. **Второй вопрос.** Первый — без рассуждения модели (0,8 с против 2,8; 187 фраз, 24.12): его хватает, когда название
   названо. Ничего не подтвердилось («карлу зэ бэлс», «баха такату») — тот же вопрос с рассуждением: ждём, пока есть
   что играть, до :data:`THINK_PLAY_S`, а вместо переспроса — до :data:`THINK_DOUBT_S` от начала заказа.
6. LLM не ответила вовремя, а понятых слов хватает, чтобы назвать пьесу (:meth:`Catalog.tells`), — играет код-разбор;
   не хватает («доктор дре **стил**» — не любой «Doctor») — ждём до :data:`THINK_DOUBT_S` и переспрашиваем (п. 8).
   Опоздавший ответ проверяется и ложится в кэш в фоне — следующий такой заказ без LLM.
7. **На слух** (:mod:`.heard_title`): английское название записано русскими буквами («с тейрвой ту хэвон») — вся фраза
   сверяется по звукам с именами архива. Нашлось уверенно — это оно, модель не нужна (``source=sound``,
   ``work_confirmed``). Нашлось похожее («раннинг ап дэд хилл» — «Running Up That Hill») — догадка: кэш и LLM
   спрашиваются; назвали другое — решают они, молчат или опоздали — играет догадка (без ``work_confirmed``).
8. **Переспрос** (:func:`_lost`). Не нашлось, а LLM не подтвердила ни произведение, ни автора или промолчала — заказ
   не урезается молча до понятых слов: ``RequestSlots.doubt`` и фраза кода :func:`doubt_text` («не уверен, что это за
   песня — «…»?»).
9. **Ноты названной пьесы не собрались** — следующее прочтение (:meth:`RequestSlotParser.readings`): название словами
   человека, затем ответ LLM с рассуждением («щедрик» в 3/4 → «Carol of the Bells»). Не собралось ничего — отказ с
   названием (``engine_tools.UNBUILT_TEXT``), а не чужая пьеса.

Одна строка лога на заказ: ``[request-slots] «…» source=code|llm|cache|sound ms=… <слоты> → «запрос» (или
``не уверен: «…»``); llm=a/n think=t cache=b p50/p95``. Решение «что играть» — дальше, у ``PieceChain`` (кандидаты по
``RequestSlots.query``).
"""

from __future__ import annotations

import asyncio
import logging
import threading
import time
from dataclasses import dataclass, replace
from functools import partial
from types import SimpleNamespace
from typing import Any, Callable, Iterator, Mapping, Optional, Sequence, Tuple

from rob_box_harness.decision.health import CircuitBreaker, DecisionMetrics
from rob_box_music import knowledge as kn
from rob_box_music import request_slots as rs
from rob_box_music.works import WorkRef, WorkWord

from ..core.rtttl_library import artist_named, named_records
from ..core.ru_song_groups import group_words, ru_group
from ..core.ru_song_names import ru_song
from ..core.title_kind import bare_title
from ..core.title_sound import SoundName
from ..core.translit_ru import strip_version_tail
from .full_names import address, artist_only, called, same_artist
from .piece import work_word
from .heard_title import Heard, heard_title, title_sounds
from .search import (FORMS, RARE_MAX, SEARCH_LIMIT, Term, names_alias, names_itself, ranked, said_title, short_words,
                     stem, terms, title_key)
from .slot_answers import ASK_MAX_TOKENS, Answered, SlotAnswers, Terms, beyond, unknown, wish
from .slot_memory import SlotMemory
from .theme_links import Ask, verify

_LOG = logging.getLogger(__name__)
BREAKER_FAILURES = 3
BREAKER_RESET_S = 300.0
#: Второй вопрос LLM, с рассуждением: до скольких секунд от начала заказа ждать ответа, когда играть есть что и без
#: него, и когда иначе — переспрос. Срок самого заказа — 10 с (``rob_box_dialog.knowledge``), поиск и сборка — 1–2 с.
THINK_PLAY_S = 3.0
THINK_DOUBT_S = 5.0
#: Сколько ждать другого прочтения, когда ноты названной пьесы не собрались.
ANOTHER_WAIT_S = 4.0
#: Слово имени композитора короче — не фамилия («j», «s», «von»).
_NAME_MIN = 4
#: Слово не длиннее пьесу без LLM не называет: «день победы» — не «Den Blomstertid Nu Kommer».
_SHORT_WORD = 4


def _author(term: Term) -> bool:
    """Понятое слово — фамилия композитора («баха», «шопена»)."""
    return any(alt in kn.COMPOSER_RU for alt in term.alts)


class Catalog:
    """Проверка слотов LLM каталогом: архив RTTTL (``library``) и индекс партитур (``scores``)."""

    def __init__(self, library: Callable[[], Any], scores: Any) -> None:
        self._library = library
        self._scores = scores

    def composer(self, name: str) -> str:
        """Фамилия композитора, если каталог её знает (поле «композитор» партитур или ``artist`` RTTTL), иначе «». Имя
        из одних коротких слов («Dr. Dre», «AC/DC», «U2») — целиком, если так подписана запись RTTTL."""
        parts = "".join(ch if ch.isalnum() else " " for ch in name.lower()).split()
        if all(len(part) < _NAME_MIN for part in parts):
            return artist_named(self._library(), name)
        words = [w for w in name.lower().replace(".", " ").split() if len(w) >= _NAME_MIN]
        found = next((word for word in reversed(words) if self._signs(word, name)), "")
        if "-" in found:  # «Saint-Saens»: «saint» каталог фамилией не считает и искал бы в названии
            found = "-".join(part for part in found.split("-") if self._signs(part, name))
        return found.capitalize()

    def _signs(self, word: str, name: str) -> bool:
        """Слово — имя автора ``name``. «Paganini» чаще стоит в названиях («Rhapsody on a Theme of Paganini»), чем в
        поле «композитор»: у композитора из :data:`knowledge.COMPOSER_RU` довольно, что поле его знает. Подпись RTTTL
        сверяется с именем целиком: «Attack» стоит и в чужом имени, а названы «Massive Attack»."""
        spelled, scores = WorkWord((word,), (word,)), self._scores
        if scores is not None and (scores.composer_role(spelled) or (
                any(part in kn.COMPOSER_RU for part in word.split("-")) and scores.composer_core((spelled,)))):
            return True
        return any(same_artist(name, r.get("artist") or "") for r in self._found(word))

    def artist(self, name: str) -> str:
        """Исполнитель архива, если ``name`` — его имя и больше ничего («Dr. Dre», «Mister President»), иначе «»:
        названия у него может и не быть, искать его записи надо по всему имени («Iron Maiden», а не «Maiden»)."""
        return artist_only(self._library(), name)

    def beside(self, author: str, words: Sequence[Term]) -> Tuple[str, ...]:
        """Слова, которые стоят хоть в одной пьесе автора ``author``. Остальные рядом с ним не ищутся: Queen и «дон ти
        **стоп** ми нау» — «Ice Queen» чужой группы."""
        name = [(part,) for part in title_key(author).split()]
        by = (WorkWord((author.lower(),), (author.lower(),)),)

        def stands(term: Term) -> bool:
            found = named_records(self._library(), [*name, term.alts])
            if any(same_artist(author, record.get("artist") or "") for record in found):
                return True
            scores = self._scores.work_candidates(WorkRef(by, (work_word(term),))) if self._scores is not None else ()
            return any(score.title_match > 0 for score in scores)

        return tuple(term.word for term in words if term.alts and stands(term))

    def called(self, words: Sequence[Term]) -> bool:
        """Есть запись, которая зовётся или подписана ровно словами ``words`` (:func:`.full_names.called`)."""
        full = (record for share, record, _query in ranked(self._library(), list(words)) if share >= 1.0)
        return bool(words) and any(called(words, record) for record in full)

    def _found(self, text: str) -> Sequence[Mapping[str, Any]]:
        return self._library().search(text, limit=SEARCH_LIMIT, include_rtttl=True)

    def tells(self, order: "_Order") -> bool:
        """Понятых слов хватает, чтобы назвать пьесу и без LLM; иначе остаток названия сыграл бы чужую («доктор дре
        стил» — «Doctor Gradus ad Parnassum», живой заказ 24.12). Хватает автора с пожеланием («просто баха»), имени
        исполнителя из коротких слов («что-нибудь из доктора дре»), имени реестра («что-то похожее на марио») и редкого
        слова названия («полёт **валькирий**»)."""
        if artist_only(self._library(), order.code.work):
            return True
        known = order.known
        if not known:
            return False
        if all(map(_author, known)):
            return all(map(wish, order.code.unknown))
        full = sum(share >= 1.0 for share, _record, _query in ranked(self._library(), list(known)))
        naming = [t for t in known if not _author(t) and stem(t.word) not in FORMS]
        if full and any(map(names_itself, naming)) and all(map(wish, order.gaps)):
            return True
        rare = 0 < full <= RARE_MAX and any(len(t.word) > _SHORT_WORD for t in naming)
        return rare and not order.dropped and len(order.gaps) <= len(known)

    def apart(self, order: "_Order") -> bool:
        """Каждое слово заказа каталог знает, а вместе они не стоят нигде — ни в записи RTTTL, ни в названии
        партитуры: «Мэри Поппинс» играла «Merry Christmas», «Massive Attack» — «Massive» чужой группы. Пожелание
        («красивый тетрис») и слово о группе песен («из **фильма** Титаник») не в счёт; автор, алиас библиотеки
        среди слов («марио и тетрис») или имя исполнителя — заказ понятен и так."""
        kinds = group_words([t.word for t in order.known])
        naming = [t for place, t in enumerate(order.known) if place not in kinds and not wish(t.word)]
        if len(naming) < 2 or any(_author(t) or names_alias((t,)) for t in naming) or self.artist(order.code.work):
            return False
        if any(share >= 1.0 for share, _record, _query in ranked(self._library(), naming)):
            return False
        return self._scores is None or not self._scores.work_candidates(WorkRef((), tuple(map(work_word, naming))))

    def heard(self, text: str, said: str = "") -> Heard:
        """Название заказа на слух (:mod:`.heard_title`): слова названия ``text``, сколько из них архив знает, и имя
        архива, которое звучит ими (с жанровым словом перед названием в словах человека ``said``)."""
        return heard_title(self._library(), text, said, self._sounds)

    def _sounds(self) -> Any:
        return title_sounds(self._library(), self._scores)

    def warm(self) -> int:
        """Указатель имён архива по звучанию — заранее; сколько в нём имён."""
        return len(self._sounds() or ())

    def own(self, work: str) -> bool:
        """Заказ назвал русскую песню библиотеки (:mod:`..core.ru_song_names`)."""
        return ru_song(self._library(), work) is not None

    def group(self, work: str) -> bool:
        """Заказ просит любую песню группы: «новогоднюю», «из мультфильма» (:mod:`..core.ru_song_groups`)."""
        return bool(ru_group(self._library(), work))

    def work(self, title: str, composer: str) -> bool:
        """Произведение есть в каталоге: русская песня, запись RTTTL со всеми словами названия или партитура с полным
        совпадением."""
        if self.own(title) or verify(self._library(), title):
            return True
        title_words = tuple(work_word(t) for t in terms(None, title))
        ref = WorkRef((WorkWord((composer.lower(),), (composer.lower(),)),) if composer else (), title_words)
        scores = self._scores.work_candidates(ref) if self._scores is not None and title_words else ()
        return any(c.title_match >= kn.TITLE_EXACT for c in scores)


@dataclass(frozen=True)
class _Order:
    """Название заказа, разобранное кодом: слова ``words``, слоты ``code`` и название на слух ``heard``; ``told`` —
    пьесу называют и одни понятые слова (:meth:`Catalog.tells`), ``apart`` — вместе они не стоят нигде
    (:meth:`Catalog.apart`), ``film`` — назван фильм, сериал или игра, а записи с таким именем нет
    (:meth:`Catalog.called`)."""

    words: Tuple[Term, ...]
    code: rs.RequestSlots
    heard: Heard
    told: bool = False
    apart: bool = False
    film: bool = False

    @property
    def known(self) -> Tuple[Term, ...]:
        """Слова названия, которые архив знает; обращение пьесу не называет («мистер вэйн» — не «Mister DJ»)."""
        return tuple(t for t in self.words if t.alts and not address(t.word))

    @property
    def gaps(self) -> Tuple[str, ...]:
        """Непонятые слова до последнего понятого: дальше — пояснение («имперский марш **дарта вейдера**»)."""
        last = max((i for i, t in enumerate(self.words) if t in self.known), default=-1)
        return tuple(t.word for t in self.words[:last + 1] if not t.alts)

    @property
    def dropped(self) -> Tuple[str, ...]:
        """Слова названия, которые поиск бросил за краткость: «кристмас **три**»."""
        return tuple(w for w in short_words(self.code.work) if w in self.heard.words)

    @property
    def unclear(self) -> bool:
        """Названия код не понял: есть непонятое слово или понятно каждое, а название — нет (на слух оно другое, «ап» и
        «си» отброшены как короткие, брошено слово названия, есть обращение: «доктор марио», слова стоят только
        порознь)."""
        vague = self.apart or self.heard.found is not None or self.heard.truncated or self.dropped
        return bool(self.code.unknown or vague or any(address(t.word) for t in self.words))

    @property
    def wished(self) -> bool:
        """Непонятые слова — пожелание («красивый вальс»), а не название; «Зачарованные» — имя сериала."""
        return not self.film and all(map(wish, self.code.unknown))

    @property
    def asked(self) -> Tuple[str, ...]:
        """О каких словах спросить LLM: непонятые; понятно каждое, а название — нет (:attr:`unclear`), или назван фильм
        («из фильма супермен» — не «Starlight» группы Supermen Lovers) — обо всех услышанных."""
        if self.code.unknown or not (self.unclear or self.film):
            return self.code.unknown
        return self.heard.words

    def settled(self, answer: Optional[Mapping[str, Any]], source: str) -> Tuple[rs.RequestSlots, str]:
        """``(слоты, источник)`` с ответом LLM ``answer`` (``None`` — ответа нет). Слова, которые каталог знает
        только порознь, рядом с автором не ищутся: Weezer и «my name is **jonas**» — «Jonas Myrin»."""
        words = () if self.apart else self.words
        merged = _merge(self.code, answer, words) if answer is not None else self.code
        return _settle(self, merged, answer, source)


class RequestSlotParser:
    """Код-разбор → кэш → LLM с проверкой каталогом; метрики (доля LLM, кэш, p50/p95) — в строку лога."""

    def __init__(self, words: Terms, catalog: Catalog, *, ask: Optional[Ask] = None,
                 named: Callable[[str], bool] = lambda work: False, memory: Optional[SlotMemory] = None,
                 wait_s: float = kn.REQUEST_SLOTS_WAIT_MS / 1000.0, log: Callable[[], Any] = lambda: _LOG,
                 clock: Callable[[], float] = time.perf_counter,
                 spawn: Callable[[Callable[[], None]], None] = lambda fn: threading.Thread(
                     target=fn, name="rbx-request-slots", daemon=True).start()) -> None:
        self._words = words
        self._catalog = catalog
        self._named = named  # «в каталоге есть пьеса с таким названием» (``piece.whole_title``)
        self._wait_s = wait_s
        self._log = log
        self._clock = clock
        self.metrics = DecisionMetrics()
        self._answers = SlotAnswers(self.words, catalog, ask, self.metrics, memory=memory or SlotMemory(ready=dict),
                                    log=log, clock=clock, spawn=spawn)

    def parse(self, text: str, work: str, command: Any = None, wait_s: Optional[float] = None, *,
              think: bool = True) -> rs.RequestSlots:
        """Слоты заказа: ``work`` — название от грамматики (без глагола и тональности), ``text`` — слова человека,
        ``command`` — ``MediaCommand`` (инструмент, стиль, настроение грамматики). Название, узнанное на слух уверенно,
        решает сразу; похожее (``Catalog.heard``) — догадка кода, а не подтверждение (ревью #4124, круг 2): кэш
        разборов и LLM спрашиваются как обычно; назвали произведение или автора — решают они (проверенные каталогом),
        молчат или не успели — играет догадка, ``work_confirmed`` у неё нет. Не нашлось, а LLM не подтвердила ни
        произведение, ни автора — ``doubt``: слова, как услышаны, вместо поиска по одним понятым.
        ``wait_s`` — сколько ждать LLM этому заказу (хору спешить некуда, #5542); ``None`` — как всем. ``think`` —
        можно ли переспросить LLM с рассуждением (:data:`THINK_PLAY_S`, :data:`THINK_DOUBT_S`)."""
        started, wait_s = self._clock(), self._wait_s if wait_s is None else wait_s
        words = self.words(work)
        if self.own(work):
            return self._done(work, _by_words(_code(work, words, command)), "code", started)
        if self.group(work) or self.artist(work):  # пьеса не названа: ``work_confirmed`` нет, выберет ``Chooser``
            return self._done(work, replace(_code(work, words, command), query=work), "code", started)
        title, ask = bare_title(work), partial(self._answers.about, text, work)
        code = _code(title, words, command)
        ready = self._answers.ready(work)
        if ready is not None:
            return self._done(work, _prepared(code, ready, words), "cache", started)
        heard, film = self._catalog.heard(title, text), title != work and not self._catalog.called(words)
        if heard.sure and not film:  # песня с именем фильма бывает и не из него
            return self._done(work, _sounded(code, heard), "sound", started)
        quick = ask(code.unknown)
        order = _Order(words, code, heard, film=film)
        slots, source, again = self._read(ask, order, quick, started + wait_s,
                                          started + max(wait_s, THINK_DOUBT_S if think else 0.0))
        if think and again is not None:
            until = started + max(wait_s, THINK_DOUBT_S if slots.doubt else THINK_PLAY_S)
            answer, found = ask(again.asked, think=True)(until)
            if answer is not None:
                slots, source = again.settled(answer, found)
        return self._done(work, slots, source, started)

    def _done(self, work: str, slots: rs.RequestSlots, source: str, started: float) -> rs.RequestSlots:
        """Разбор готов: откуда он и за сколько мс — в слоты и в лог."""
        slots = replace(slots, source=source, ms=(self._clock() - started) * 1000.0)
        self._note(work, slots, source)
        return slots

    def _read(self, ask: Callable[[Sequence[str]], Answered], order: _Order, quick: Answered, until: float,
              doubt_until: float) -> Tuple[rs.RequestSlots, str, Optional[_Order]]:
        """Первое прочтение: ``(слоты, источник, о каком заказе спросить LLM ещё раз)``. ``ask`` — спросить о словах,
        ``quick`` — вопрос о непонятых, уже заданный; ответа ждём до ``until``, а когда без него сыграла бы чужая
        пьеса — до ``doubt_until``.
        Название каталога из нескольких слов решает код, не дожидаясь ответа, — и когда архив знает каждое слово
        («happy new year» — не «Happy»); из одного — только если LLM ничего не назвала («щедрик», :func:`_first`)."""
        work, several = order.code.work, len(order.words) + len(order.dropped) > 1
        whole = (several or bool(order.asked)) and self.whole(work)
        if whole and several:
            return _by_words(order.code), "code", None
        order = replace(order, film=order.film and not whole)
        if several and not order.unclear:
            order = replace(order, apart=self._catalog.apart(order))
        asked = order.asked
        if asked and not order.code.unknown:
            quick = ask(asked)
        if asked and not whole:
            order = replace(order, told=self._catalog.tells(order))
        clear = whole or order.told or order.heard.found is not None
        return _first(order, whole, *quick(until if clear else doubt_until))

    def readings(self, slots: rs.RequestSlots, text: str, work: str, command: Any = None) -> Iterator[rs.RequestSlots]:
        """Прочтения заказа по очереди: разбор ``slots``, а если ноты названной пьесы не собрались — название словами
        человека и ответ LLM с рассуждением. Следующее ищется, только когда до него дошло."""
        yield slots
        if not slots.work_confirmed:
            return
        words, title = self.words(work), bare_title(work)
        code = _code(title, words, command)
        if slots.query not in (work, title) and self.whole(title):
            yield _by_words(code)
        asked = code.unknown or tuple(t.word for t in words)
        answer, source = self._answers.about(text, work, asked, think=True)(self._clock() + ANOTHER_WAIT_S)
        other = replace(_merge(code, answer, words), source=source) if answer is not None else None
        if other is not None and other.work_confirmed and other.query not in (slots.query, title):
            yield other

    def own(self, work: str) -> bool:
        """Заказ назвал русскую песню библиотеки: слова его разбирать незачем, архив их и не знает. Готовый ответ на
        всю фразу важнее: «ветер перемен скорпионс» — «Wind of Change», а не песня из «Мэри Поппинс»."""
        return self._catalog.own(work) and not self.ready(work)

    def group(self, work: str) -> bool:
        """Заказ просит любую песню группы — разбирать в нём тоже нечего (:meth:`Catalog.group`)."""
        return self._catalog.group(work)

    def artist(self, work: str) -> bool:
        """Заказ назвал исполнителя архива и больше ничего («Queen», «песню группы Kiss»): играть можно любую его пьесу,
        спрашивать модель не о чем (:meth:`Catalog.artist`)."""
        return bool(self._catalog.artist(work))

    def ready(self, work: str) -> bool:
        """Ответ на этот заказ готов заранее (:meth:`.slot_answers.SlotAnswers.ready`)."""
        return self._answers.ready(work) is not None

    def called(self, words: Sequence[Term]) -> bool:
        """Запись архива зовётся или подписана ровно словами ``words`` (:meth:`Catalog.called`)."""
        return self._catalog.called(words)

    def words(self, work: str) -> Tuple[Term, ...]:
        """Слова названия с написаниями в архиве — без слов «из фильма» (:func:`..core.title_kind.bare_title`)."""
        return tuple(self._words(bare_title(work)))

    def plain(self, text: str, work: str) -> Tuple[Term, ...]:
        """Слова названия ``work`` (``text`` — реплика), если архив знает каждое, ни одно не брошено за краткость и на
        слух оно не спорно: такой заказ модели не ждёт (:mod:`.known_piece`). Иначе — пусто."""
        words, title = self.words(work), bare_title(work)
        if not words or unknown(words):
            return ()
        heard = self._catalog.heard(title, text)
        order = _Order(words, _code(title, words, None), heard)
        return () if heard.unknown or heard.found is not None or order.dropped else words

    def warm(self) -> float:
        """Прогрев разбора на слух (#4016): указатель звучаний архива строится при старте в фоне
        (``RequestMusicTool.warm``), а не в первом заказе с непонятым названием (там 0.15–1 с); мс — в лог."""
        started = self._clock()
        count = self._catalog.warm()
        ms = (self._clock() - started) * 1000.0
        self._log().info(f"🧩 [request-slots] прогрев: указатель звучаний ({count}) {ms:.0f} мс")
        return ms

    def whole(self, work: str) -> bool:
        """Человек произнёс название пьесы каталога целиком (``named``). Каталог не ответил — нет: спросим LLM."""
        try:
            return bool(self._named(work))
        except Exception as exc:  # noqa: BLE001 — разбор не роняет заказ
            self._log().warning(f"⚠️ [request-slots] «{work}»: каталог не ответил: {type(exc).__name__}: {exc}")
            return False

    def _note(self, work: str, slots: rs.RequestSlots, source: str) -> None:
        self.metrics.count("parse")
        self.metrics.count(f"source_{slots.source}")
        self.metrics.observe_latency("parse", slots.ms)
        counts, lat, llm = self.metrics.counters(), self.metrics.latency("parse"), self.metrics.latency("llm")
        thought = self.metrics.latency("think")
        tail = (f"llm={counts.get('llm', 0)}/{counts.get('parse', 0)} think={counts.get('think', 0)} "
                f"late={counts.get('late', 0)} cache={counts.get('source_cache', 0)} p50={_ms(lat.p50_ms)} "
                f"p95={_ms(lat.p95_ms)} llm_p50={_ms(llm.p50_ms)} llm_p95={_ms(llm.p95_ms)} "
                f"think_p50={_ms(thought.p50_ms)}")
        target = f"не уверен: «{slots.doubt}»" if slots.doubt else f"«{slots.query}»"
        self._log().info(f"🧩 [request-slots] «{work}» source={slots.source} ms={slots.ms:.0f} {slots.describe()} "
                         f"непонятые={list(slots.unknown)} отброшено={list(slots.rejected)} → {target}; "
                         f"{tail}")


def _code(work: str, words: Sequence[Term], command: Any) -> rs.RequestSlots:
    """Код-разбор: известные слова — строка поиска (непонятые в ней не нужны: каталог их не знает, обращение без
    остального названия нашло бы чужое: «доктор марио» — «Doctor Jones»), слоты грамматики как есть. Известных нет —
    фраза целиком (как до #3609)."""
    missing = unknown(words)
    known = [t.word for t in words if t not in missing and not address(t.word)]
    query = " ".join(known) if known and len(known) < len(words) else work
    return rs.RequestSlots(query, work=work, instrument=getattr(command, "instrument", "") or "",
                           style=getattr(command, "style", "") or "", mood=getattr(command, "mood", "") or "",
                           unknown=tuple(t.word for t in missing))


def _by_words(code: rs.RequestSlots) -> rs.RequestSlots:
    """Слоты заказа, чьё название стоит в каталоге словами человека: ищется оно само, непонятые слова тоже."""
    return replace(code, query=code.work, work_confirmed=True)


def _merge(code: rs.RequestSlots, answer: Mapping[str, Any], words: Sequence[Term]) -> rs.RequestSlots:
    """Слоты грамматики важнее (инструмент «на органе» назван словами); пустые — из проверенного ответа LLM.
    Строка поиска — подтверждённые композитор и произведение; неподтверждённое — известные слова кода
    (:func:`_left`)."""
    composer, work = answer["composer"], answer["work"]
    query = " ".join(p for p in (composer, work or _left(code, answer, words)) if p) or code.query
    return replace(code, query=query, composer=composer, work=work or code.work,
                   work_confirmed=bool(answer["work_confirmed"]),
                   instrument=code.instrument or answer["instrument"], style=code.style or answer["style"],
                   mood=code.mood or answer["mood"], mode=answer["mode"], rejected=answer["rejected"])


def _prepared(code: rs.RequestSlots, answer: Mapping[str, Any], words: Sequence[Term]) -> rs.RequestSlots:
    """Слоты заказа, ответ на который готов заранее; ничего не названо — такой музыки в архиве нет: переспрос."""
    slots = _merge(code, answer, words)
    return slots if _names(answer) else replace(slots, doubt=said_title(code.work))


def _left(code: rs.RequestSlots, answer: Mapping[str, Any], words: Sequence[Term]) -> str:
    """Известные слова заказа, кроме обращения и слов имени: «мистер президент коко джамбо» — «коко». Назван автор —
    только слова из его пьес (:meth:`Catalog.beside`)."""
    known = [t for t in words if t.word not in code.unknown and not address(t.word)]
    if answer["composer"]:
        known = [t for t in beyond(known, answer["composer"]) if t.word in answer["beside"]]
    return " ".join(t.word for t in known)


def _first(order: _Order, whole: bool, answer: Optional[Mapping[str, Any]],
           source: str) -> Tuple[rs.RequestSlots, str, Optional[_Order]]:
    """Первое прочтение по ответу LLM ``answer``: ``(слоты, источник, о каком заказе спросить ещё раз)``. Она ничего не
    назвала, а название есть в каталоге (``whole``) — оно и играет. Ещё раз спрашивается модель, ответившая без
    рассуждения и ничего не назвавшая."""
    slots, source = order.settled(answer, source)
    if not order.asked or _clear(slots, source, order.heard):
        return slots, source, None
    if whole:
        return _by_words(order.code), "code", None
    return slots, source, order if answer is not None and not answer["thought"] else None


def _clear(slots: rs.RequestSlots, source: str, heard: Heard) -> bool:
    """Второго вопроса не нужно: произведение подтверждено, назван один автор, есть находка на слух или понятые слова
    сами называют мелодию (:class:`.heard_title.Heard`: ``named``, ``rare``), и заказ не потерян (:func:`_lost`)."""
    author = bool(slots.composer) and not any(r.startswith("work=") for r in slots.rejected)
    own = (heard.named or heard.rare) and not slots.doubt
    return slots.work_confirmed or author or source == "sound" or own


def _lost(order: _Order, answer: Optional[Mapping[str, Any]]) -> bool:
    """Заказ так и не ясен — поиск по остатку сыграл бы случайную пьесу. LLM не ответила — понятых слов на пьесу не
    хватает (:meth:`Catalog.tells`). Ничего не назвала — остались непонятые слова названия («пять минут», «мистер
    **вэйн**»; «красивый вальс» — пожелание, не потеря) или поиск выбросил короткие («сам **41**», «ар и эм»). Назвала
    то, чего в каталоге нет («алые паруса»), — потеря, если понятые слова не называют мелодию сами
    или названо не то (:func:`_another`)."""
    heard = order.heard
    if answer is None:
        return order.unclear and not (order.told or order.known and all(map(_author, order.known)))
    if not _names(answer):
        left = (heard.unknown > 0 or not order.known) and not order.wished
        return (left or bool(order.dropped)) and not (heard.named or order.told)
    if heard.named or heard.rare or order.told:
        return heard.unknown > 0 and _another(order, answer["said"])
    return True


def _another(order: _Order, title: str) -> bool:
    """LLM назвала не то, что понял код: слово, которое само называет мелодию, в её названии ``title`` не звучит —
    «гимн северной кореи» это «Aegukka», а «гимн» — soviet anthem; «Super Mario Bros» — то же «марио»."""
    naming = [t for t in order.known if names_itself(t)] or order.known
    return bool(title_key(title)) and bool(beyond(naming, title))


def _ms(value: Optional[float]) -> str:
    return "-" if value is None else f"{value:.0f}"


def _sounded(code: rs.RequestSlots, heard: Heard) -> rs.RequestSlots:
    """Слоты по имени архива, узнанному на слух: строка поиска — оно само. Уверенная находка произведение подтверждает;
    догадку — нет: запись в каталоге есть, но что человек назвал именно её, модель ещё не сказала (ревью #4124)."""
    name = heard.found or SoundName()
    return replace(code, query=heard.name, work=name.title or code.work, composer=name.artist,
                   work_confirmed=heard.sure and bool(name.title))


def _settle(order: _Order, merged: rs.RequestSlots, answer: Optional[Mapping[str, Any]],
            source: str) -> Tuple[rs.RequestSlots, str]:
    """Слоты заказа (``(слоты, источник)``) из разбора кодом ``order``, разбора LLM/кэша, проверенного каталогом
    (``merged``, поля ответа — ``answer``), и находки на слух ``order.heard`` (ревью #4124, круг 2): LLM назвала то же
    произведение (:func:`_agrees`) — находка подтверждена; LLM молчит о произведении и авторе или не успела — догадка
    (``source=sound``); LLM назвала другое — решает её разбор; не нашлось, урезано, потеряно (:func:`_lost`) или слова
    стоят в каталоге только порознь (:meth:`Catalog.apart`) и ничего не подтверждено — переспрос (``doubt``)."""
    heard = order.heard
    if heard.found is not None and _agrees(heard.found, answer):
        return replace(merged, query=heard.name, work=heard.found.title, work_confirmed=True), source
    if heard.found is not None and not _names(answer):
        return _sounded(order.code, heard), "sound"
    if not (merged.work_confirmed or merged.composer) and (heard.truncated or order.apart or _lost(order, answer)):
        return replace(merged, doubt=said_title(order.code.work)), source
    return merged, source


def _agrees(found: SoundName, answer: Optional[Mapping[str, Any]]) -> bool:
    """LLM (или кэш) назвала то же произведение, что нашлось на слух: все слова названия находки (без хвоста версии)
    — в её названии («Running Up That Hill» в «Running Up That Hill (A Deal with God)»: полного названия LLM в архиве
    может не быть — запись находки в нём есть). Автор LLM записи не отменяет: «Kate Bush» при кавере Within
    Temptation на develop кончался отказом «Пьес автора «Bush hill» у меня не нашлось»."""
    words = set(title_key(strip_version_tail(found.title)).split())
    return answer is not None and bool(words) and words <= set(title_key(answer.get("said") or answer["work"]).split())


def _names(answer: Optional[Mapping[str, Any]]) -> bool:
    """LLM (или кэш её разборов) назвала произведение или автора — подтверждённых каталогом или отброшенных: тогда
    решает её разбор, а не находка на слух («тико тико» — «Tico Tico no Fuba», которого в архиве нет, а не «Tick Tick»).
    Молчит о них (только инструмент, стиль, режим) — находке не возражает."""
    return answer is not None and bool(answer["work"] or answer["composer"] or answer["rejected"])


def missing_title(slots: rs.RequestSlots) -> str:
    """Название словами человека, когда автора заказа каталог знает, а названной пьесы в нём нет: сыграет другая
    пьеса автора, и голос так и скажет («My Name Is Jonas» — Weezer). Иначе — пусто."""
    absent = any(reason.startswith("work=") for reason in slots.rejected)
    return said_title(slots.work) if slots.composer and absent and not slots.work_confirmed else ""


def doubt_text(heard: str) -> str:
    """Фраза кода, когда непонятно, что названо (``RequestSlots.doubt``, #4016): слова — как услышаны."""
    return kn.REQUEST_SLOTS_DOUBT_TEXT.format(heard=heard)


class HarnessAsk:
    """``Ask`` (контракт ``SetReasoner.ask``: ``(system, user, tool, deadline_s, max_tokens) -> (outcome, ответ,
    detail)``) над провайдером LLM-ступени выбора (``llm_harness``: DeepSeek, ``json_object``) — ответ по схеме тула
    без ``<think>`` MiniMax. ``think=False`` — модель отвечает сразу, без рассуждения (#3609: медиана 0,8 с против 2,8).
    Свой circuit breaker: 3 ошибки/опоздания подряд — 5 мин без LLM; рассуждение, не уложившееся в срок, — не ошибка."""

    def __init__(self, provider: Any, breaker: Optional[CircuitBreaker] = None) -> None:
        self.provider = provider
        self._breaker = breaker or CircuitBreaker(failure_threshold=BREAKER_FAILURES, reset_after_s=BREAKER_RESET_S)

    def __call__(self, system: str, user: str, tool: Mapping[str, Any], deadline_s: float,
                 max_tokens: int = ASK_MAX_TOKENS, think: bool = True) -> Tuple[str, Any, str]:
        if not self._breaker.allow():
            return "circuit_open", None, "llm_harness пропускается после ошибок подряд"
        fn = tool["function"]
        try:
            asked = self.provider.complete_json(system, user, fn["parameters"], think=think)
            args = _run(asyncio.wait_for(asked, deadline_s))
        except asyncio.TimeoutError:
            if not think:
                self._breaker.record_failure()
            return "late", None, f"нет ответа за {deadline_s:g} с"
        except Exception as exc:  # noqa: BLE001 — провайдер не роняет заказ
            self._breaker.record_failure()
            return "error", None, f"{type(exc).__name__}: {exc}"
        self._breaker.record_success()
        call = SimpleNamespace(name=fn["name"], arguments=dict(args))
        return "ok", SimpleNamespace(tool_calls=(call,), truncated_tool_args=False), ""


def _run(coro: Any) -> Any:
    from .chooser_model import run_sync

    return run_sync(coro)


def harness_ask(env: Optional[Mapping[str, str]] = None, log: Callable[[], Any] = lambda: _LOG) -> Optional[Ask]:
    """``Ask`` разбора слотов из env LLM-ступени выбора (``LLM_HARNESS_*``, по умолчанию DeepSeek); нет ключа —
    ``None`` (только код-разбор) и одна строка в лог."""
    from .chooser_model import build_provider

    provider = build_provider("llm_harness", env, timeout_s=kn.REQUEST_SLOTS_CALL_MS / 1000.0)
    if provider is None:
        log().warning("🧩 [request-slots] LLM выключена: нет ключа/конфига llm_harness — только код-разбор")
        return None
    log().info(f"🧩 [request-slots] LLM: llm_harness {getattr(provider, 'model', '')}, ждём "
               f"{kn.REQUEST_SLOTS_WAIT_MS} мс")
    return HarnessAsk(provider)


__all__ = ["Catalog", "HarnessAsk", "RequestSlotParser", "Terms", "doubt_text", "harness_ask", "unknown"]

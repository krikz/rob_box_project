"""Фраза заказа одиночной пьесы → слоты, проверенные каталогом (#3609; ADR-0157 §2.1, ADR-0148).

Тот же путь, что у тем сетов (``engine.theme_links``): прямой разбор кодом → только непонятое — LLM по узкой схеме
(``rob_box_music.request_slots``) → **каждое поле проверяет код каталогом** → проверенное кешируется.

1. **Код первым.** Название берёт грамматика заказа (``MediaCommand``: инструмент, стиль, настроение — её слоты),
   слова названия — словарь поиска (``search.terms``: семена реестра, алиасы, слова архива RTTTL, исправление
   безударной гласной #3602). Все слова известны — LLM не зовётся (``source=code``): «сыграй к Элизе».
2. **Название каталога словами человека** (``named``: ``piece.whole_title``): слово архиву RTTTL не знакомо, а пьеса с
   таким названием есть — «в лесу родилась ёлочка» это «V Lesu Rodilas' Elochka»; или знакомо каждое, но вместе они —
   одно название («happy new year» — не «Happy»). Она и играет: LLM перевела бы название («The Little Fir Tree») на
   пьесу, которая не собралась (живой заказ 24.12).
3. **Непонятые слова** (нет написания в архиве: «полет», «ебанем», «утят») — в строку поиска не идут (на них
   ``theme_search`` тратил 1.8 с на сегментацию, #3608); есть кэш разборов этой фразы — он (``source=cache``);
   иначе LLM, ждём не дольше :data:`knowledge.REQUEST_SLOTS_WAIT_MS` (провайдер — LLM-ступени выбора, ``llm_harness``).
   Так же спрашивается заказ, из которого поиск выбросил короткое слово названия («кристмас **три**»).
4. **Проверка каталогом**: композитор — поле «композитор» индекса партитур или ``artist`` записей RTTTL; произведение
   — записи RTTTL со всеми словами названия (``theme_links.verify``) или партитуры с полным совпадением названия;
   инструмент, стиль, настроение, режим — перечни ``knowledge`` (схема). Не подтвердилось — поле пустое, в лог
   «отброшено». Подтверждённое произведение играется само: свежесть его не вытесняет (``piece.levels``).
5. **Второй вопрос.** Первый — без рассуждения модели (0,8 с против 2,8; 187 фраз, 24.12): его хватает, когда название
   названо. Ничего не подтвердилось («карлу зэ бэлс», «баха такату») — тот же вопрос с рассуждением: ждём, пока есть
   что играть, до :data:`THINK_PLAY_S`, а вместо переспроса — до :data:`THINK_DOUBT_S` от начала заказа.
6. LLM не ответила вовремя — код-разбор (известные слова), честная строка лога; опоздавший ответ проверяется и
   ложится в кэш в фоне — следующий такой заказ без LLM.
7. **На слух** (#4016, живой прогон 24.10: «раннинг ап дэд хилл» → «хилл» → «King Of The Hill»): непонятых слов
   названия больше понятых, а понятое само ничего не называет (не «что-то похожее на **марио**», не «просто **Баха**»)
   — код ищет запись архива, чьё название звучит этими словами (``search.heard_title``): «Running Up That Hill».
   Находка — догадка, не подтверждение: кэш и LLM спрашиваются; назвали другое — решают они, молчат или опоздали —
   играет находка (``source=sound``, без ``work_confirmed``). Напев и повтор слога («там там там», «тико тико») находкой
   не бывают — это решает сам поиск на слух (``search.heard_title``, #4159), а не молчание LLM.
8. **Переспрос.** Не нашлось, а LLM не подтвердила ни произведение, ни автора — заказ не урезается молча до понятых
   слов: ``RequestSlots.doubt`` и фраза кода :func:`doubt_text` («не уверен, что это за песня — «…»?»).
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
from collections import OrderedDict
from dataclasses import dataclass, replace
from types import SimpleNamespace
from typing import Any, Callable, Dict, Iterator, List, Mapping, Optional, Sequence, Tuple

from rob_box_harness.decision.health import CircuitBreaker, DecisionMetrics
from rob_box_music import knowledge as kn
from rob_box_music import request_slots as rs
from rob_box_music.theme_queries import QueriesInvalid
from rob_box_music.works import WorkRef, WorkWord, theme_phrase

from ..core.translit_ru import strip_version_tail
from .piece import work_word
from .search import (Heard, Term, heard_title, names_itself, phonetic_key, said_title, short_words, terms, title_key,
                     warm_heard)
from .theme_links import Ask, later, tool_payload, verify

_LOG = logging.getLogger(__name__)
#: Слова фразы: ``текст -> Term`` (``search.terms`` по словарю архива).
Terms = Callable[[str], Sequence[Term]]
#: Заданный вопрос: функция ждёт ответа — ``(проверенный разбор или None, источник)``.
Answered = Callable[[], Tuple[Optional[Dict[str, Any]], str]]
#: Фраз в кэше разборов (в памяти процесса; после рестарта пуст).
CACHE_SIZE = 256
ASK_MAX_TOKENS = 200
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
#: Окончания прилагательных: непонятое «красивый» в «красивый вальс» — пожелание, а не название.
_ADJECTIVE_ENDS = ("ый", "ий", "ой", "ая", "яя", "ое", "ее", "ые", "ие", "ую", "юю", "ого", "его", "ым", "им", "ых",
                   "их")


def unknown(words: Sequence[Term]) -> List[Term]:
    """Слова, которых каталог не знает: у русского слова нет написания в архиве (латиница — сама себе написание)."""
    return [t for t in words if not t.alts]


class Catalog:
    """Проверка слотов LLM каталогом: архив RTTTL (``library``) и индекс партитур (``scores``)."""

    def __init__(self, library: Callable[[], Any], scores: Any) -> None:
        self._library = library
        self._scores = scores

    def composer(self, name: str) -> str:
        """Фамилия композитора, если каталог её знает (поле «композитор» партитур или ``artist`` RTTTL), иначе «»."""
        for word in reversed([w for w in name.lower().replace(".", " ").split() if len(w) >= _NAME_MIN]):
            spelled = WorkWord((word,), (word,))
            if (self._scores is not None and self._scores.composer_role(spelled)) or any(
                    spelled.named_in(r.get("artist")) for r in self._library().search(word, limit=50,
                                                                                      include_rtttl=True)):
                return word.capitalize()
        return ""

    def heard(self, text: str, said: str = "") -> Heard:
        """Название заказа на слух (``search.heard_title``, #4016): слова названия ``text``, сколько из них архив
        знает, и запись, чьё название звучит ими (с жанровым словом перед названием в словах человека ``said``), когда
        непонятых больше."""
        return heard_title(self._library(), text, said)

    def warm(self) -> int:
        """Указатель звучаний архива для разбора на слух — заранее (``search.warm_heard``)."""
        return warm_heard(self._library())

    def work(self, title: str, composer: str) -> bool:
        """Произведение есть в каталоге: запись RTTTL со всеми словами названия или партитура с полным совпадением."""
        if verify(self._library(), title):
            return True
        title_words = tuple(work_word(t) for t in terms(None, title))
        ref = WorkRef((WorkWord((composer.lower(),), (composer.lower(),)),) if composer else (), title_words)
        scores = self._scores.work_candidates(ref) if self._scores is not None and title_words else ()
        return any(c.title_match >= kn.TITLE_EXACT for c in scores)


@dataclass(frozen=True)
class _Order:
    """Название заказа, разобранное кодом: слова ``words``, слоты ``code`` и название на слух ``heard``."""

    words: Tuple[Term, ...]
    code: rs.RequestSlots
    heard: Heard

    @property
    def dropped(self) -> Tuple[str, ...]:
        """Слова названия, которые поиск бросил за краткость: «кристмас **три**»."""
        return tuple(w for w in short_words(self.code.work) if w in self.heard.words)

    @property
    def asked(self) -> Tuple[str, ...]:
        """О каких словах спросить LLM: непонятые. Понятно каждое, а название — нет (на слух оно другое, «ап» и «си»
        отброшены как короткие, брошено слово названия) — обо всех услышанных."""
        if self.code.unknown or not (self.heard.record is not None or self.heard.truncated or self.dropped):
            return self.code.unknown
        return self.heard.words

    def settled(self, answer: Optional[Mapping[str, Any]], source: str) -> Tuple[rs.RequestSlots, str]:
        """``(слоты, источник)`` с ответом LLM ``answer`` (``None`` — ответа нет)."""
        merged = _merge(self.code, answer, self.words) if answer is not None else self.code
        return _settle(self, merged, answer, source)


class RequestSlotParser:
    """Код-разбор → кэш → LLM с проверкой каталогом; метрики (доля LLM, кэш, p50/p95) — в строку лога."""

    def __init__(self, words: Terms, catalog: Catalog, *, ask: Optional[Ask] = None,
                 named: Callable[[str], bool] = lambda work: False,
                 wait_s: float = kn.REQUEST_SLOTS_WAIT_MS / 1000.0, log: Callable[[], Any] = lambda: _LOG,
                 clock: Callable[[], float] = time.perf_counter,
                 spawn: Callable[[Callable[[], None]], None] = lambda fn: threading.Thread(
                     target=fn, name="rbx-request-slots", daemon=True).start()) -> None:
        self._words = words
        self._catalog = catalog
        self._ask = ask
        self._named = named  # «в каталоге есть пьеса с таким названием» (``piece.whole_title``)
        self._wait_s = wait_s
        self._log = log
        self._clock = clock
        self._spawn = spawn
        self._cache: "OrderedDict[str, Dict[str, Any]]" = OrderedDict()
        self._lock = threading.Lock()
        self.metrics = DecisionMetrics()

    def parse(self, text: str, work: str, command: Any = None, wait_s: Optional[float] = None, *,
              think: bool = True) -> rs.RequestSlots:
        """Слоты заказа: ``work`` — название от грамматики (без глагола и тональности), ``text`` — слова человека,
        ``command`` — ``MediaCommand`` (инструмент, стиль, настроение грамматики). Непонятых слов названия больше
        понятых (#4016; пояснение после названия — «дарта вейдера», «только быстрее» — не в счёт; понятое слово само
        называет мелодию или автора — «что-то похожее на марио» — тоже) — название по звучанию (``Catalog.heard``).
        Находка на слух — догадка кода, а не подтверждение (ревью #4124, круг 2: «уи вил рок ю» → «Rock With You»):
        кэш разборов и LLM спрашиваются как обычно; назвали произведение или автора — решают они (проверенные
        каталогом), молчат или не успели — играет находка, ``work_confirmed`` у неё нет. Не нашлось, а LLM не
        подтвердила ни произведение, ни автора — ``doubt``: слова, как услышаны, вместо поиска по одним понятым.
        ``wait_s`` — сколько ждать LLM этому заказу (хору спешить некуда, #5542); ``None`` — как всем. ``think`` —
        можно ли переспросить LLM с рассуждением (:data:`THINK_PLAY_S`, :data:`THINK_DOUBT_S`)."""
        started, wait_s = self._clock(), self._wait_s if wait_s is None else wait_s
        words = self.words(work)
        code = _code(work, words, command)
        quick = self._answer(text, work, code.unknown, wait_s)  # LLM думает, пока код слушает (#4124)
        order = _Order(words, code, self._catalog.heard(work, text))
        slots, source, again = self._read(text, order, quick, wait_s)
        if think and again:
            limit = max(wait_s, THINK_DOUBT_S if slots.doubt else THINK_PLAY_S)
            answer, found = self._answer(text, work, order.asked, limit - (self._clock() - started), think=True)()
            if answer is not None:
                slots, source = order.settled(answer, found)
        slots = replace(slots, source=source, ms=(self._clock() - started) * 1000.0)
        self._note(work, slots, source)
        return slots

    def _read(self, text: str, order: _Order, quick: Answered,
              wait_s: float) -> Tuple[rs.RequestSlots, str, bool]:
        """Первое прочтение: ``(слоты, источник, спросить ли LLM ещё раз)``. ``quick`` — вопрос о непонятых словах,
        уже заданный. Название каталога из нескольких слов решает код, не дожидаясь ответа, — и когда архив знает
        каждое слово («happy new year» — не «Happy»); из одного — только если LLM ничего не назвала («ёлочку»). Ещё раз
        спрашивается модель, ответившая без рассуждения и ничего не назвавшая."""
        work, asked = order.code.work, order.asked
        several = len(order.words) + len(order.dropped) > 1
        whole = (several or bool(asked)) and self.whole(work)
        if whole and several:
            return _by_words(order.code), "code", False
        if asked and not order.code.unknown:
            quick = self._answer(text, work, asked, wait_s)
        answer, source = quick()
        slots, source = order.settled(answer, source)
        if not asked or _clear(slots, source, order.heard):
            return slots, source, False
        if whole:
            return _by_words(order.code), "code", False
        return slots, source, answer is not None and not answer["thought"]

    def readings(self, slots: rs.RequestSlots, text: str, work: str, command: Any = None) -> Iterator[rs.RequestSlots]:
        """Прочтения заказа по очереди: разбор ``slots``, а если ноты названной пьесы не собрались — название словами
        человека и ответ LLM с рассуждением. Следующее ищется, только когда до него дошло."""
        yield slots
        if not slots.work_confirmed:
            return
        words = self.words(work)
        code = _code(work, words, command)
        if slots.query != work and self.whole(work):
            yield _by_words(code)
        asked = code.unknown or tuple(t.word for t in words)
        answer, source = self._answer(text, work, asked, ANOTHER_WAIT_S, think=True)()
        other = replace(_merge(code, answer, words), source=source) if answer is not None else None
        if other is not None and other.work_confirmed and other.query not in (slots.query, work):
            yield other

    def words(self, work: str) -> Tuple[Term, ...]:
        """Слова названия с написаниями в архиве."""
        return tuple(self._words(work))

    def plain(self, text: str, work: str) -> Tuple[Term, ...]:
        """Слова названия ``work`` (``text`` — реплика), если архив знает каждое, ни одно не брошено за краткость и на
        слух оно не спорно: такой заказ модели не ждёт (:mod:`.known_piece`). Иначе — пусто."""
        words = self.words(work)
        if not words or unknown(words):
            return ()
        heard = self._catalog.heard(work, text)
        order = _Order(words, _code(work, words, None), heard)
        return () if heard.unknown or heard.record is not None or order.dropped else words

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

    def _answer(self, text: str, work: str, asked: Sequence[str], wait_s: float, think: bool = False) -> Answered:
        """Проверенный каталогом разбор слов ``asked``: кэш разборов этой фразы или LLM (вопрос уходит сразу, в фоне;
        ``think`` — с рассуждением). Вернувшаяся функция — ``(ответ, источник)``; спрашивать не о чем, LLM нет, не
        успела или ответ не по схеме — ``(None, "code")``."""
        answer = self._cached(theme_phrase(work), think) if asked else None
        if answer is not None:
            return lambda: (answer, "cache")
        if not asked or self._ask is None:
            return lambda: (None, "code")
        return self._llm(text, theme_phrase(work), list(asked), wait_s, think)

    def _cached(self, key: str, think: bool) -> Optional[Dict[str, Any]]:
        """Разбор фразы из памяти; ``think`` — годится только ответ с рассуждением."""
        with self._lock:
            answer = self._cache.get(key)
            if answer is None or (think and not answer["thought"]):
                return None
            self._cache.move_to_end(key)
            return answer

    def _store(self, key: str, answer: Dict[str, Any]) -> None:
        """Запомнить разбор; ответ без рассуждения обдуманного не заменяет."""
        with self._lock:
            if answer["thought"] or not self._cache.get(key, {}).get("thought"):
                self._cache[key] = answer
            self._cache.move_to_end(key)
            while len(self._cache) > CACHE_SIZE:
                self._cache.popitem(last=False)

    def _llm(self, text: str, key: str, asked: List[str], wait_s: float, think: bool) -> Answered:
        """Спросить LLM (сразу, в фоне) и проверить ответ каталогом; вернувшаяся функция ждёт ответа не дольше
        ``wait_s`` от вопроса — ``(ответ, "llm")``, опоздал или ошибка — ``(None, "code")``; опоздавший ответ ложится
        в кэш."""
        kind = "think" if think else "llm"

        def run() -> Optional[Dict[str, Any]]:
            started = self._clock()
            try:
                answer = self._checked(text, key, asked, think)
            except Exception as exc:  # noqa: BLE001 — разбор не роняет заказ: остаётся код-разбор
                self._log().warning(f"⚠️ [request-slots] «{key}»: {type(exc).__name__}: {exc}")
                return None
            self.metrics.observe_latency(kind, (self._clock() - started) * 1000.0)
            if answer is not None:
                self._store(key, answer)
            return answer

        self.metrics.count(kind)
        started, waiter = self._clock(), later(self._spawn, run)

        def wait() -> Tuple[Optional[Dict[str, Any]], str]:
            done, answer = waiter(max(0.0, wait_s - (self._clock() - started)))
            if not done:
                self.metrics.count("late")
                self._log().warning(f"⚠️ [request-slots] «{key}»: LLM не ответила за {wait_s:.3g} с — код-разбор, "
                                    "ответ допишется в кэш")
                return None, "code"
            return (answer, "llm") if answer is not None else (None, "code")

        return wait

    def _checked(self, text: str, key: str, asked: List[str], think: bool) -> Optional[Dict[str, Any]]:
        """Ответ LLM по схеме и проверка каталогом: ``{поле: значение, work_confirmed, rejected, said, thought}`` или
        ``None`` (``said`` — название от LLM как есть: сверка с находкой на слух, :func:`_agrees`; ``thought`` — ответ
        с рассуждением). Название из одного слова на заказ из нескольких (:func:`_thin`) годится только с автором,
        которого знает каталог, или когда модель, подумав, автора не назвала."""
        system, user = rs.prompt(text, asked)
        outcome, response, detail = self._ask(system, user, rs.tool(), kn.REQUEST_SLOTS_CALL_MS / 1000.0,
                                              ASK_MAX_TOKENS, think=think)
        if outcome != "ok":
            self._log().info(f"🧩 [request-slots] LLM {outcome} {detail}".rstrip())
            return None
        try:
            fields = rs.validate(tool_payload(response, rs.SUBMIT_TOOL))
        except QueriesInvalid as exc:
            self._log().info(f"🧩 [request-slots] ответ LLM не по схеме: {exc}")
            return None
        rejected = []
        composer = self._catalog.composer(fields["composer"]) if fields["composer"] else ""
        if fields["composer"] and not composer:
            rejected.append(f"composer={fields['composer']}")
        thin = not composer and (not think or bool(fields["composer"])) and _thin(fields["work"], self.words(key))
        confirmed = bool(fields["work"]) and not thin and self._catalog.work(fields["work"], composer)
        if fields["work"] and not confirmed:
            rejected.append(f"work={fields['work']}")
        return {**fields, "composer": composer, "work": fields["work"] if confirmed else "",
                "work_confirmed": confirmed, "rejected": tuple(rejected), "said": fields["work"], "thought": think}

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
    """Код-разбор: известные слова — строка поиска (непонятые в ней не нужны: каталог их не знает), слоты
    грамматики как есть. Известных нет — фраза целиком (как до #3609)."""
    missing = unknown(words)
    known = [t.word for t in words if t not in missing]
    query = " ".join(known) if missing and known else work
    return rs.RequestSlots(query, work=work, instrument=getattr(command, "instrument", "") or "",
                           style=getattr(command, "style", "") or "", mood=getattr(command, "mood", "") or "",
                           unknown=tuple(t.word for t in missing))


def _by_words(code: rs.RequestSlots) -> rs.RequestSlots:
    """Слоты заказа, чьё название стоит в каталоге словами человека: ищется оно само, непонятые слова тоже."""
    return replace(code, query=code.work, work_confirmed=True)


def _merge(code: rs.RequestSlots, answer: Mapping[str, Any], words: Sequence[Term]) -> rs.RequestSlots:
    """Слоты грамматики важнее (инструмент «на органе» назван словами); пустые — из проверенного ответа LLM.
    Строка поиска — подтверждённые композитор и произведение; неподтверждённое — известные слова кода."""
    composer, work = answer["composer"], answer["work"]
    known = " ".join(t.word for t in words if t.word not in code.unknown)
    query = " ".join(p for p in (composer, work or known) if p) or code.query
    return replace(code, query=query, composer=composer, work=work or code.work,
                   work_confirmed=bool(answer["work_confirmed"]),
                   instrument=code.instrument or answer["instrument"], style=code.style or answer["style"],
                   mood=code.mood or answer["mood"], mode=answer["mode"], rejected=answer["rejected"])


def _thin(title: str, words: Sequence[Term]) -> bool:
    """Название от LLM — одно слово, а в заказе ``words`` их больше: «зима эдуард хиль» → «Winter». Слово, звучащее так
    же («шедрик» — «Shchedryk»), и повтор заказа потерей не считаются."""
    named = [t.word for t in terms(None, title)]
    return len(named) == 1 and sum(phonetic_key(t.word) != phonetic_key(named[0]) for t in words) > 1


def _clear(slots: rs.RequestSlots, source: str, heard: Heard) -> bool:
    """Второго вопроса не нужно: произведение подтверждено, назван один автор, есть находка на слух или понятые слова
    сами называют мелодию (:class:`.search.Heard`: ``named``, ``rare``), и заказ не потерян (:func:`_lost`)."""
    author = bool(slots.composer) and not any(r.startswith("work=") for r in slots.rejected)
    own = (heard.named or heard.rare) and not slots.doubt
    return slots.work_confirmed or author or source == "sound" or own


def _lost(order: _Order, answer: Optional[Mapping[str, Any]]) -> bool:
    """LLM ответила, а заказ так и не ясен — поиск по остатку сыграл бы случайную пьесу. Ничего не назвала — остались
    непонятые слова названия («пять минут»; «красивый вальс» — пожелание, не потеря). Назвала то, чего в каталоге нет
    («маленькой ёлочке холодно зимой»), — потеря, если понятые слова не называют мелодию сами или названо не то
    (:func:`_another`)."""
    code, heard = order.code, order.heard
    if answer is None or not code.unknown:
        return False
    if not _names(answer):
        return heard.unknown > 0 and not heard.named and not all(w.endswith(_ADJECTIVE_ENDS) for w in code.unknown)
    if heard.named or heard.rare:
        return heard.unknown > 0 and _another(order, answer["said"])
    return not heard.known or any(r.startswith("work=") for r in answer["rejected"])


def _another(order: _Order, title: str) -> bool:
    """LLM назвала не то, что понял код: слово, которое само называет мелодию, в её названии ``title`` не звучит —
    «гимн северной кореи» это «Aegukka», а «гимн» — soviet anthem; «Super Mario Bros» — то же «марио»."""
    known = [t for t in order.words if t.word not in order.code.unknown]
    naming = [t for t in known if names_itself(t)] or known
    said = {phonetic_key(w) for w in title_key(title).split()}
    return bool(said) and not all(said & {phonetic_key(w) for w in (t.word, *t.alts)} for t in naming)


def _ms(value: Optional[float]) -> str:
    return "-" if value is None else f"{value:.0f}"


def _sounded(code: rs.RequestSlots, heard: Heard) -> rs.RequestSlots:
    """Слоты по названию, найденному на слух (#4016): название записи — произведение и строка поиска; совпал
    исполнитель («роллинг стоунз») — автор, строка поиска — его имя. ``work_confirmed`` нет: запись в каталоге есть, но
    что человек назвал именно её — догадка по звучанию (ревью #4124, круг 2), её не подтвердили ни LLM, ни кэш."""
    if heard.field == "artist":
        return replace(code, query=heard.name, composer=heard.name)
    return replace(code, query=heard.name, work=heard.name)


def _settle(order: _Order, merged: rs.RequestSlots, answer: Optional[Mapping[str, Any]],
            source: str) -> Tuple[rs.RequestSlots, str]:
    """Слоты заказа (``(слоты, источник)``) из разбора кодом ``order``, разбора LLM/кэша, проверенного каталогом
    (``merged``, поля ответа — ``answer``), и находки на слух ``order.heard`` (ревью #4124, круг 2): LLM назвала то же
    произведение (:func:`_agrees`) — находка подтверждена; LLM молчит о произведении и авторе или не успела — догадка
    (``source=sound``); LLM назвала другое — решает её разбор; не нашлось, урезано или потеряно (:func:`_lost`) и ничего
    не подтверждено — переспрос (``doubt``)."""
    heard = order.heard
    if heard.record is not None and _agrees(heard, answer):
        return replace(merged, query=heard.name, work=heard.name, work_confirmed=True), source
    if heard.record is not None and not _names(answer):
        return _sounded(order.code, heard), "sound"
    if not (merged.work_confirmed or merged.composer) and (heard.truncated or _lost(order, answer)):
        return replace(merged, doubt=said_title(order.code.work)), source
    return merged, source


def _agrees(heard: Heard, answer: Optional[Mapping[str, Any]]) -> bool:
    """LLM (или кэш) назвала то же произведение, что нашлось на слух: все слова названия находки (без хвоста версии)
    — в её названии («Running Up That Hill» в «Running Up That Hill (A Deal with God)»: полного названия LLM в архиве
    может не быть — запись находки в нём есть). Автор LLM записи не отменяет: «Kate Bush» при кавере Within
    Temptation на develop кончался отказом «Пьес автора «Bush hill» у меня не нашлось»."""
    if answer is None or heard.field != "title":
        return False
    found = set(title_key(strip_version_tail(heard.name)).split())
    return bool(found) and found <= set(title_key(answer.get("said") or answer["work"]).split())


def _names(answer: Optional[Mapping[str, Any]]) -> bool:
    """LLM (или кэш её разборов) назвала произведение или автора — подтверждённых каталогом или отброшенных: тогда
    решает её разбор, а не находка на слух («тико тико» — «Tico Tico no Fuba», которого в архиве нет, а не «Tick Tick»).
    Молчит о них (только инструмент, стиль, режим) — находке не возражает."""
    return answer is not None and bool(answer["work"] or answer["composer"] or answer["rejected"])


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


__all__ = ["CACHE_SIZE", "Catalog", "HarnessAsk", "RequestSlotParser", "Terms", "doubt_text", "harness_ask", "unknown"]

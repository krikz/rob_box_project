"""Что LLM ответила о словах заказа одиночной пьесы — проверено каталогом (#3609; ADR-0157 §2.1).

Половина разбора слотов: ``engine.request_slots`` решает, о каких словах спросить и до какого срока ждать, а здесь — сам
вопрос.

1. Вопрос уходит сразу, в фоне: пока модель отвечает, код слушает название (#4124). Опоздавший ответ проверяется и
   ложится в кэш — следующий такой заказ без LLM.
2. Каждое поле ответа проверяет каталог (``request_slots.Catalog``): не подтвердилось — поле пустое, в лог «отброшено».
3. Спросить можно без рассуждения модели (0,8 с) и с ним (2,8 с); в кэше обдуманный ответ простым не заменяется.
4. Ответ, который решил заказ (:func:`_settles`), помнится и после перезапуска, а на частые заказы готов заранее
   (:meth:`SlotAnswers.ready`, :mod:`.slot_memory`).
"""

from __future__ import annotations

import threading
from collections import OrderedDict
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from rob_box_harness.decision.health import DecisionMetrics
from rob_box_music import knowledge as kn
from rob_box_music import request_slots as rs
from rob_box_music.theme_queries import QueriesInvalid
from rob_box_music.works import theme_phrase

from ..core.title_kind import ADJECTIVE_ENDS, title_forms
from .search import Term, phonetic_key, terms, title_key
from .slot_memory import Kept, SlotMemory
from .theme_links import Ask, later, tool_payload

#: Слова фразы: ``текст -> Term`` (``search.terms`` по словарю архива).
Terms = Callable[[str], Sequence[Term]]
#: Заданный вопрос: функция ждёт ответа до срока (по часам разбора) — ``(проверенный разбор или None, источник)``.
Answered = Callable[[float], Tuple[Optional[Dict[str, Any]], str]]
#: Фраз в кэше разборов (в памяти процесса; между запусками помнит ``slot_memory``).
CACHE_SIZE = 256
ASK_MAX_TOKENS = 200
#: Слова-пожелания и связки: «просто баха», «моцарта погромче», «какую-нибудь штуку вроде мурки».
_WISHES = frozenset({"просто", "только", "опять", "снова", "громче", "погромче", "тише", "потише", "нибудь", "вроде",
                     "типа", "штуку", "штука", "вещь", "вещи"})


def unknown(words: Sequence[Term]) -> List[Term]:
    """Слова, которых каталог не знает: у русского слова нет написания в архиве (латиница — сама себе написание)."""
    return [t for t in words if not t.alts]


def wish(word: str) -> bool:
    """Непонятое слово — пожелание, а не название: «красивый вальс», «просто баха»."""
    return word.endswith(ADJECTIVE_ENDS) or word in _WISHES


def beyond(words: Sequence[Term], name: str) -> List[Term]:
    """Слова ``words``, которых в имени или названии ``name`` нет — ни написанием, ни на слух."""
    said = {phonetic_key(w) for w in title_key(name).split()}
    return [t for t in words if not said & {phonetic_key(w) for w in (t.word, *t.alts)}]


def _thin(title: str, words: Sequence[Term]) -> bool:
    """Название от LLM — одно слово, а в заказе ``words`` их больше: «зима эдуард хиль» → «Winter». Слово, звучащее так
    же («шедрик» — «Shchedryk»), и повтор заказа потерей не считаются."""
    named = [t.word for t in terms(None, title)]
    return len(named) == 1 and sum(phonetic_key(t.word) != phonetic_key(named[0]) for t in words) > 1


def _settles(answer: Mapping[str, Any]) -> bool:
    """Ответ решил заказ, второго вопроса не будет: модель подумала и что-то назвала или каталог подтвердил
    произведение либо одного автора."""
    if answer["thought"]:
        return bool(answer["work"] or answer["composer"] or answer["rejected"])
    return answer["work_confirmed"] or bool(answer["composer"]) and not answer["rejected"]


class SlotAnswers:
    """Кэш разборов → память прошлых запусков → LLM в фоне → проверка каталогом. ``words`` — слова фразы, ``catalog`` —
    ``request_slots.Catalog``, ``metrics`` — счётчики разбора, ``memory`` — :class:`.slot_memory.SlotMemory`."""

    def __init__(self, words: Terms, catalog: Any, ask: Optional[Ask], metrics: DecisionMetrics, *,
                 memory: SlotMemory, log: Callable[[], Any], clock: Callable[[], float],
                 spawn: Callable[[Callable[[], None]], None]) -> None:
        self._words = words
        self._catalog = catalog
        self._ask = ask
        self._metrics = metrics
        self._memory = memory
        self._log = log
        self._clock = clock
        self._spawn = spawn
        self._cache: "OrderedDict[str, Dict[str, Any]]" = OrderedDict()
        self._lock = threading.Lock()

    def about(self, text: str, work: str, asked: Sequence[str], think: bool = False) -> Answered:
        """Проверенный каталогом разбор слов ``asked``: кэш разборов этой фразы, память или LLM (вопрос уходит сразу, в
        фоне; ``think`` — с рассуждением). Вернувшаяся функция ждёт до срока — ``(ответ, источник)``; спрашивать не о
        чем, LLM нет, не успела или ответ не по схеме — ``(None, "code")``."""
        key = theme_phrase(work)
        answer = (self._cached(key, think) or self._recalled(work, key, think)) if asked else None
        if answer is not None:
            return lambda until: (answer, "cache")
        if not asked or self._ask is None:
            return lambda until: (None, "code")
        return self._llm(text, work, list(asked), think)

    def _cached(self, key: str, think: bool) -> Optional[Dict[str, Any]]:
        """Разбор фразы из памяти; ``think`` — годится только ответ с рассуждением."""
        with self._lock:
            answer = self._cache.get(key)
            if answer is None or (think and not answer["thought"]):
                return None
            self._cache.move_to_end(key)
            return answer

    def ready(self, work: str) -> Optional[Dict[str, Any]]:
        """Готовый ответ на частый заказ. Нет его, или каталог названного не знает, — ``None``: заказ как все."""
        key = theme_phrase(work)
        answer = self._known(key, lambda: self._memory.ready(work))
        if answer is None or answer["rejected"]:
            return None
        self._store(key, answer)
        return answer

    def _recalled(self, work: str, key: str, think: bool) -> Optional[Dict[str, Any]]:
        """Ответ, полученный в прошлые запуски."""
        answer = self._known(key, lambda: self._memory.recall(work, think))
        if answer is not None:
            self._store(key, answer)
        return answer

    def _known(self, key: str, told: Callable[[], Optional[Kept]]) -> Optional[Dict[str, Any]]:
        """Ответ из памяти ``told``: каталог проверяет его заново — архив за это время мог смениться."""
        def run() -> Optional[Dict[str, Any]]:
            kept = told()
            return self._checked(key, *kept) if kept is not None else None

        return self._guarded(key, run)

    def _store(self, key: str, answer: Dict[str, Any]) -> None:
        """Запомнить разбор; ответ без рассуждения обдуманного не заменяет."""
        with self._lock:
            if answer["thought"] or not self._cache.get(key, {}).get("thought"):
                self._cache[key] = answer
            self._cache.move_to_end(key)
            while len(self._cache) > CACHE_SIZE:
                self._cache.popitem(last=False)

    def _guarded(self, key: str, run: Callable[[], Optional[Dict[str, Any]]]) -> Optional[Dict[str, Any]]:
        try:
            return run()
        except Exception as exc:  # noqa: BLE001 — разбор не роняет заказ: остаётся код-разбор
            self._log().warning(f"⚠️ [request-slots] «{key}»: {type(exc).__name__}: {exc}")
            return None

    def _llm(self, text: str, work: str, asked: List[str], think: bool) -> Answered:
        """Спросить LLM (сразу, в фоне) и проверить ответ каталогом; вернувшаяся функция ждёт ответа до срока —
        ``(ответ, "llm")``, опоздал или ошибка — ``(None, "code")``; опоздавший ответ ложится в кэш и в память."""
        kind, key = "think" if think else "llm", theme_phrase(work)

        def told() -> Optional[Dict[str, Any]]:
            started = self._clock()
            fields = self._fields(text, asked, think)
            answer = self._checked(key, fields, think) if fields is not None else None
            self._metrics.observe_latency(kind, (self._clock() - started) * 1000.0)
            if answer is not None:
                self._store(key, answer)
                if _settles(answer):
                    self._memory.keep(work, fields, think)
            return answer

        def run() -> Optional[Dict[str, Any]]:
            return self._guarded(key, told)

        self._metrics.count(kind)
        started, waiter = self._clock(), later(self._spawn, run)

        def wait(until: float) -> Tuple[Optional[Dict[str, Any]], str]:
            done, answer = waiter(max(0.0, until - self._clock()))
            if not done:
                self._metrics.count("late")
                self._log().warning(f"⚠️ [request-slots] «{key}»: LLM не ответила за {until - started:.3g} с — "
                                    "код-разбор, ответ допишется в кэш")
                return None, "code"
            return (answer, "llm") if answer is not None else (None, "code")

        return wait

    def _fields(self, text: str, asked: List[str], think: bool) -> Optional[Dict[str, Any]]:
        """Ответ LLM по схеме; ошибка, опоздание или ответ не по схеме — ``None`` и строка лога."""
        system, user = rs.prompt(text, asked)
        outcome, response, detail = self._ask(system, user, rs.tool(), kn.REQUEST_SLOTS_CALL_MS / 1000.0,
                                              ASK_MAX_TOKENS, think=think)
        if outcome != "ok":
            self._log().info(f"🧩 [request-slots] LLM {outcome} {detail}".rstrip())
            return None
        try:
            return rs.validate(tool_payload(response, rs.SUBMIT_TOOL))
        except QueriesInvalid as exc:
            self._log().info(f"🧩 [request-slots] ответ LLM не по схеме: {exc}")
            return None

    def _checked(self, key: str, fields: Mapping[str, Any], think: bool) -> Dict[str, Any]:
        """Проверка каталогом ответа LLM ``fields``: ``{поле: значение, work_confirmed, rejected, said, beside,
        thought}`` (``said`` — название от LLM как есть: сверка с находкой на слух, ``request_slots``; ``beside`` —
        слова заказа, которые есть в пьесах автора, когда названной среди них нет; ``thought`` — ответ с
        рассуждением)."""
        answer = self._artist(fields, key) or self._piece(fields, key, think)
        alone = bool(answer["composer"]) and not answer["work"]
        beside = self._catalog.beside(answer["composer"], self._words(key)) if alone else ()
        return {**answer, "beside": beside, "thought": think}

    def _artist(self, fields: Mapping[str, Any], key: str) -> Optional[Dict[str, Any]]:
        """LLM записала исполнителя архива в поле «произведение» («доктора дре» — work «Dr. Dre», «битлов» — «Beatles»):
        это автор, а названия она не сказала. ``None`` — не тот случай; одним словом зовётся и пьеса («Rocky») — каталог
        её знает. Остались непонятые слова не из имени («доктор дре **абырвалг**») — они и есть название: спросить ещё
        раз."""
        title, words = fields["work"], self._words(key)
        if fields["composer"] or not title or (len(terms(None, title)) == 1 and self._catalog.work(title, "")):
            return None
        name = self._catalog.artist(title)
        if not name:
            return None
        rest = [t for t in beyond(unknown(words), name) if not wish(t.word)] if len(words) > 1 else []
        return {**fields, "composer": name, "work": "", "work_confirmed": False, "said": "",
                "rejected": (f"work={title}",) if rest else ()}

    def _piece(self, fields: Mapping[str, Any], key: str, think: bool) -> Dict[str, Any]:
        """Автор и произведение ответа, подтверждённые каталогом (название — как оно там записано:
        :func:`..core.title_kind.title_forms`). Название из одного слова на заказ из нескольких (:func:`_thin`) годится
        только с автором, которого знает каталог, или когда модель, подумав, автора не назвала. Название не
        подтвердилось — искать автора по имени, как оно записано в архиве."""
        author = self._catalog.composer(fields["composer"]) if fields["composer"] else ""
        thin = not author and (not think or bool(fields["composer"])) and _thin(fields["work"], self._words(key))
        forms = () if thin else title_forms(fields["work"])
        work = next((form for form in forms if self._catalog.work(form, author)), "")
        if author and not work:
            author = self._catalog.artist(fields["composer"]) or author
        known = {"composer": author, "work": work}
        return {**fields, **known, "work_confirmed": bool(work), "said": fields["work"],
                "rejected": tuple(f"{slot}={fields[slot]}" for slot in known if fields[slot] and not known[slot])}


__all__ = ["ASK_MAX_TOKENS", "Answered", "CACHE_SIZE", "SlotAnswers", "Terms", "beyond", "unknown", "wish"]

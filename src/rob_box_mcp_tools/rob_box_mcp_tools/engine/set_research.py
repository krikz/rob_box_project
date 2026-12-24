"""Образ сета до его начала: кого и что назвал человек, поиск в интернете, звук и речь (#3609).

Слово Шифу 23.12: «ты диджей такой-то, сет по такому-то фильму» — робот сам в начале ищет, кто это, в каком темпе и
тональности играет и чем знаменито начало сета. Вопросы модели и разбор ответов — ``rob_box_music.set_image``, здесь —
кто и когда спрашивает. Музыку это не держит:

* имена спрашиваются сразу у двух моделей: быстрая за пару секунд даёт черновик — с ним сет заиграет; точная думает
  дольше и поправляет (после распознавания речи имена искажены);
* поиск идёт по быстрым именам; точная назвала другое — ищем заново;
* по найденному модель решает образ: темп, тональность, описание звука, речь начала.

Нет сети или модели — образа нет, сет идёт как без него, причина — строкой лога ``[dj-image]``, вслух о ней ни слова.
"""

from __future__ import annotations

import logging
import threading
import time
from functools import partial
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Sequence, Tuple

from rob_box_music.set_image import (MAX_FINDINGS, MAX_SEARCHES, Asked, Finding, ImageInvalid, SetImage, SetNames,
                                     SetSound, image_prompt, image_tool, names_prompt, names_tool, validate_image,
                                     validate_names)
from rob_box_music.theme_queries import QueriesInvalid
from rob_box_music.works import norm

from .reasoner import HEAVY_MODEL, SetReasoner, deepseek_provider
from .theme_links import Ask, later, tool_payload

_LOG = logging.getLogger(__name__)

#: ``запрос -> найденное``: поиск в интернете (тул ``search_web`` робота).
Search = Callable[[str], Sequence[Finding]]


class Limits(NamedTuple):
    """Срок и длина ответа модели."""

    deadline_s: float
    max_tokens: int


#: Быстрые имена: звук ждёт их, дольше — сет идёт без образа.
QUICK_NAMES = Limits(4.0, 600)
#: Точные имена думает тяжёлая модель (проба 23.12: 3–15 с); не успела — остаются быстрые.
EXACT_NAMES = Limits(12.0, 2000)
#: Образ по найденному (проба 23.12: 2,2 с).
IMAGE = Limits(9.0, 1200)
#: Общий срок всех запросов поиска (проба 23.12: четыре запроса сразу — 1,4 с).
SEARCH_S = 7.0
#: Отрывков на запрос: все запросы вместе — столько, сколько берёт вопрос об образе.
RESULTS = MAX_FINDINGS // MAX_SEARCHES


class SetResearch:
    """Вопросы об образе сета: ``quick`` и ``exact`` — быстрая и точная модель, ``search`` — поиск в интернете."""

    def __init__(self, quick: Ask, exact: Ask, search: Search, *, logger: Any = None,
                 clock: Callable[[], float] = time.monotonic,
                 spawn: Callable[[Callable[[], None]], None] = lambda fn: threading.Thread(
                     target=fn, name="rbx-set-research", daemon=True).start()) -> None:
        self._quick = quick
        self._exact = exact
        self._search = search
        self._log = logger or _LOG
        self._clock = clock
        self._spawn = spawn

    def begin(self, asked: Asked) -> "SetStory":
        """Узнавать образ заказа ``asked``: всё в своих потоках, сет берёт готовое."""
        return SetStory(self, asked, self._spawn)

    def names(self, asked: Asked, exact: bool) -> Optional[SetNames]:
        """Кого и что назвал человек; модель не ответила — ``None``."""
        stage, ask, limits = ("точные", self._exact, EXACT_NAMES) if exact else ("быстрые", self._quick, QUICK_NAMES)
        names = self._answer(f"{stage} имена", ask, limits, names_prompt(asked), names_tool(),
                             partial(validate_names, ask=asked.sound))
        if names is not None:
            self._log.info(f"🎧 [dj-image] {stage} имена: «{names.title}» ({names.work_kind}), "
                           f"{_sound_text(names.sound)}, запросы={list(names.searches)}")
        return names

    def search(self, queries: Sequence[str]) -> Callable[[], Tuple[Finding, ...]]:
        """Запросы — все сразу; вернувшаяся функция собирает найденное к общему сроку (:data:`SEARCH_S`)."""
        until = self._clock() + SEARCH_S
        waits = [later(self._spawn, partial(self._search, query)) for query in queries]

        def collect() -> Tuple[Finding, ...]:
            found: List[Finding] = []
            for wait in waits:
                found += list(wait(max(0.0, until - self._clock()))[1] or ())[:RESULTS]
            self._log.info(f"🔎 [dj-image] поиск: запросов {len(waits)}, отрывков {len(found)}")
            return tuple(found)

        return collect

    def image(self, names: SetNames, asked: Asked, findings: Sequence[Finding]) -> SetImage:
        """Образ по найденному; модель не ответила — звук из ``names``, речи нет."""
        made = self._answer("образ", self._quick, IMAGE, image_prompt(names, asked, findings), image_tool(),
                            partial(validate_image, names=names, ask=asked.sound))
        image = SetImage(names, names.sound) if made is None else made
        self._log.info(f"🎧 [dj-image] образ «{names.title}»: {_sound_text(image.sound)}, теги «{image.tags}», "
                       f"произведения={list(image.works)}, речь {len(image.speech.split())} слов")
        return image

    def _answer(self, stage: str, ask: Ask, limits: Limits, prompt: Tuple[str, str], tool: Dict[str, Any],
                validate: Callable[[Any], Any]) -> Any:
        """Ответ модели вызовом ``tool``, разобранный ``validate``; не вышло — ``None`` и причина в логе."""
        outcome, response, detail = ask(*prompt, tool, *limits)
        if outcome != "ok":
            self._log.warning(f"⚠️ [dj-image] {stage}: ответа нет ({outcome}: {detail})")
            return None
        try:
            return validate(tool_payload(response, tool["function"]["name"]))
        except (QueriesInvalid, ImageInvalid) as exc:
            self._log.warning(f"⚠️ [dj-image] {stage}: ответ не разобран ({exc})")
            return None


class SetStory:
    """Что узнаётся об одном заказе; каждый ответ берут к своему сроку, опоздавший дорабатывает в фоне."""

    def __init__(self, research: SetResearch, asked: Asked, spawn: Callable[[Callable[[], None]], None]) -> None:
        self._research = research
        self._asked = asked
        self._quick = later(spawn, partial(research.names, asked, False))
        self._exact = later(spawn, partial(research.names, asked, True))
        self._image = later(spawn, self._find_image)

    def draft(self, wait_s: float) -> Optional[SetNames]:
        """Быстрые имена; к сроку нет или никого не узнали — ``None``: сет идёт без образа."""
        names = self._quick(wait_s)[1]
        return names if names is not None and names.known else None

    def image(self, wait_s: float) -> Optional[SetImage]:
        """Образ, если готов к сроку."""
        return self._image(wait_s)[1]

    def _find_image(self) -> Optional[SetImage]:
        quick = self._quick(QUICK_NAMES.deadline_s)[1]
        found = self._research.search(quick.searches) if quick is not None and quick.known else None
        names = self._exact(EXACT_NAMES.deadline_s)[1] or quick
        if names is None or not names.known:
            return None
        if found is None or norm(names.title) != norm(quick.title):
            found = self._research.search(names.searches)
        return self._research.image(names, self._asked, found())


def _sound_text(sound: SetSound) -> str:
    return f"{'/'.join(sound.styles)} {sound.bpm} BPM {sound.key or 'без тональности'}"


def web_search(tool: Callable[[], Any]) -> Search:
    """Поиск образа тулом ``search_web`` робота; ``tool`` берёт его в момент вопроса — узел заводит его после сета."""
    def search(query: str) -> Sequence[Finding]:
        found = tool().execute(query=query, max_results=RESULTS)
        rows = (found.data or {}).get("results") or () if found.success else ()
        return [Finding(query, str(row.get("title") or ""), str(row.get("body") or "")) for row in rows]

    return search


def build_research(reasoner: SetReasoner, tool: Callable[[], Any], logger: Any = None) -> SetResearch:
    """Образ сета на моделях робота: точные имена — тяжёлая модель провайдера ``reasoner`` (его ключ, параметр
    ``music_reasoner`` и предохранитель), быстрые имена и образ — DeepSeek со своим предохранителем."""
    quick = SetReasoner(deepseek_provider(IMAGE.deadline_s), name="deepseek", enabled=reasoner.enabled, logger=logger)
    exact = partial(reasoner.ask, model=HEAVY_MODEL, extra={"reasoning_effort": "low"})
    return SetResearch(quick.ask, exact, web_search(tool), logger=logger)


__all__ = ["EXACT_NAMES", "IMAGE", "QUICK_NAMES", "RESULTS", "SEARCH_S", "Limits", "Search", "SetResearch", "SetStory",
           "build_research", "web_search"]

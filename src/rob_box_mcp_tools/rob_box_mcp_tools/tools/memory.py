#!/usr/bin/env python3
"""
memory.py — MCP tools for accessing VoiceMemory from the LLM agent.

Tools:
  - MemorySaveTool:    Save a user fact / preference to persistent memory.
  - MemoryForgetTool:  Erase what is recorded about the person who speaks (#7152).
  - MemorySearchTool:  Hybrid search (FTS5 + optional vector) over conversation history.
  - MemoryContextTool: Retrieve recent conversation turns from previous sessions.

The tools read `node.voice_memory` (a VoiceMemory instance set on MCPServer).
If voice_memory is not initialised yet, all tools return an informative error
instead of crashing.

Память о людях - всегда чья-то (#1770, #4023), и чья - говорит только ``speaker_id``
вызова: диалог кладёт туда собеседника хода (``rob_box_dialog.memory.bind_person``). Нет
его - отказ ``rejected{no_person}`` (:func:`_no_person`): общих фактов не пишем, по
памяти всех людей не ищем и контекст всех не отдаём. Чат Telegram и ТАРС собеседника по
голосу не имеют и получают отказ всегда. До 27.12.2026 сервер вместо отказа подставлял
того, кто последние 30 с говорил рядом с роботом: чат читал его факты и писал ему свои.
"""

from __future__ import annotations

import inspect
import re
import time
from typing import Any, Callable, List, Mapping, Optional, Sequence, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog_host.fact_forget import count_facts, forget_facts

from ..base import MCPTool, MCPToolParameter, MCPToolResult
from . import face_notes
from .confirm_question import DeleteConfirmation
from .forget_person import Owners, forget_person, ros_owners

#: Отказ тула памяти без собеседника (#4023): в вызове нет ``speaker_id``. Раньше запись шла в общие факты, а поиск и
#: контекст - по памяти ВСЕХ людей (#1770: Telegram и оператор получали чужие факты).
NO_PERSON_MESSAGE = "Не знаю, кто говорит: память о людях без собеседника не читаю и не пишу."


def _person(kwargs: Mapping[str, Any]) -> Optional[str]:
    """Чья память: ``speaker_id`` вызова (диалог кладёт собеседника снимка, #3705). ``None`` - собеседника нет: тул
    отвечает :func:`_no_person` и в память не идёт."""
    return kwargs.get("speaker_id") or None


def _no_person() -> MCPToolResult:
    """Отказ без собеседника (#4023): «всем» не пишем и по всей памяти не ищем; причина - ключ диалога
    ``knowledge.NO_PERSON_REASON`` (фраза отказа - у диалога, ``*.rejected.no_person``)."""
    return MCPToolResult(success=False, data={"status": "rejected", "reason": kn.NO_PERSON_REASON},
                         message=NO_PERSON_MESSAGE)


#: Подсказка при пустом ответе на многословный запрос (#3890). Тул ничего не
#: подгоняет под запрос: честно говорит «пусто» и называет общее правило.
EMPTY_MULTIWORD_HINT = (
    "Ничего не найдено по запросу из нескольких слов. Ищи 1–2 ключевыми "
    "словами в начальной форме, без перечислений и описаний; пусто — "
    "попробуй другое одно слово."
)
#: Слово короче этого — не «значимое» (предлоги, частицы), общее правило длины.
_MIN_SIGNIFICANT_WORD_LEN = 3


def search_memory(
    memory: object, query: str, limit: int, speaker_id: Optional[str]
) -> Tuple[Sequence[Mapping[str, Any]], bool]:
    """Поиск с каталогом фактов, устойчивый к ядру без флага (#4961).

    Каталог просит только инструмент, и только у ядра, чей ``search`` принимает
    ``browse_when_empty`` (v0.7.11+). Ядро v0.7.10 аргумента не знает и бросало
    ``TypeError`` на любой запрос — живой ``memory_search`` отвечал
    ``success=false``. Решение здесь, по сигнатуре, а не в промпте: старое ядро
    ищется без флага, и второй элемент ``False`` честно говорит, что каталог
    этому ядру недоступен.
    """
    search = memory.search
    if "browse_when_empty" in inspect.signature(search).parameters:
        return search(query, limit=limit, speaker_id=speaker_id, browse_when_empty=True), True
    return search(query, limit=limit, speaker_id=speaker_id), False


def _empty_result_hint(query: str, found: int) -> Optional[str]:
    """Hint для пустой выдачи при запросе из >= 2 значимых слов, иначе None."""
    if found:
        return None
    words = [w for w in re.findall(r"\w+", query) if len(w) >= _MIN_SIGNIFICANT_WORD_LEN]
    return EMPTY_MULTIWORD_HINT if len(words) >= 2 else None


class MemorySaveTool(MCPTool):
    """
    Сохранить факт о пользователе в долгосрочную память.

    Используй, когда узнаёшь что-то важное о пользователе:
    предпочтения, привычки, имена близких, настройки.
    """

    #: saved{fact_id} - ответ VoiceMemory.save_fact
    event_source = "inproc:voice_memory"

    def __init__(self, node: Any = None, deeds: Optional[face_notes.DeedChannel] = None) -> None:
        super().__init__(node)
        # Канал «дела -> лицо» (слово владельца 18.12.2026 13:38Z): факт ``about`` уходит и владельцу лиц.
        self._deeds = deeds if deeds is not None else face_notes.DeedChannel(node)

    @property
    def name(self) -> str:
        return "memory_save"

    @property
    def description(self) -> str:
        return (
            "Сохранить факт или предпочтение пользователя в долгосрочную память. "
            "Используй после того как узнал что-то важное: имя, предпочтение, привычку. "
            "Данные сохраняются между сессиями и помогут лучше обслуживать пользователя в будущем."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="fact",
                type="string",
                description=(
                    "Текст факта для сохранения. "
                    "Пример: 'Пользователя зовут Алексей', 'Предпочитает краткие ответы'."
                ),
                required=True,
            ),
            MCPToolParameter(
                name="category",
                type="string",
                description="Категория факта для организации памяти.",
                required=False,
                enum=["preference", "habit", "name", "general"],
            ),
            MCPToolParameter(
                name="speaker_id",
                type="string",
                description=(
                    "Опционально: voice-biometric id текущего спикера (из "
                    "<system_context>/<speaker_id>). Факт сохраняется ТОЛЬКО "
                    "этому пользователю; без speaker_id и без узнанного "
                    "собеседника факт не сохраняется (общих фактов нет)."
                ),
                required=False,
            ),
            MCPToolParameter(
                name="about",
                type="string",
                description=(
                    "Опционально: id лица (8 знаков 0-9a-f из faces в get_perception_context), если факт - о "
                    "человеке, которого ты видишь камерой: что он делал, как себя вёл. Факт ляжет и к этому лицу: "
                    "при следующей встрече он будет в faces рядом с его id (notes). Имя или кличку пиши в тексте "
                    "факта, id - только здесь."
                ),
                required=False,
            ),
        ]

    def execute(self, **kwargs) -> MCPToolResult:
        memory = getattr(self.node, "voice_memory", None)
        if memory is None:
            return MCPToolResult(
                success=False,
                data=None,
                message="VoiceMemory не инициализирована (MCPServer ещё не запустился).",
            )

        fact = kwargs.get("fact", "").strip()
        category = kwargs.get("category", "general")
        # Issue #1770/#4023 — факт только конкретному человеку (``_person``); некому - не пишем вовсе.
        speaker_id = _person(kwargs)

        if not fact:
            return MCPToolResult(success=False, data=None, message="Параметр fact не может быть пустым.")
        if speaker_id is None:
            return _no_person()

        try:
            fact_id = memory.save_fact(fact, category=category, speaker_id=speaker_id)
            if not fact_id:  # saved{fact_id} без id - не запись: «Запомнил» по нему не говорится (ADR-0148)
                return MCPToolResult(success=False, data=None, message="Память не вернула id записи.")
            self.log_info(f"[memory_save] Saved fact #{fact_id} speaker={speaker_id}: {fact[:60]}...")
            data = {"event": "saved", "fact_id": fact_id, "fact": fact, "category": category,
                    "speaker_id": speaker_id}
            data.update(self._about(memory, kwargs.get("about"), fact, category))
            return MCPToolResult(
                success=True,
                data=data,
                message=f"Факт сохранён (id={fact_id}).",
            )
        except Exception as e:
            self.log_error(f"[memory_save] Error: {e}")
            return MCPToolResult(success=False, data=None, message=f"Ошибка сохранения: {e}")

    def _about(self, memory: Any, about: Any, fact: str, category: str) -> dict:
        """Факт о человеке в кадре (``about`` - id его лица): копия под владельцем лица и дело владельцу лиц.

        Поле не id лица - факт записан как обычно, лицу ничего (``about_ignored``): что записать о ком, решает
        модель, код только кладёт запись туда, куда она указала."""
        if about in (None, ""):
            return {}
        face_id = face_notes.face_ref(about)
        if face_id is None:
            self.log_info(f"[memory_save] about={str(about)[:20]!r} - не id лица, к лицу не кладу")
            return {"about_ignored": str(about)[:20]}
        face_fact_id = memory.save_fact(fact, category=category, speaker_id=face_notes.face_owner(face_id))
        sent = self._deeds.send(face_id, fact)
        self.log_info(f"[memory_save] к лицу {face_id}: факт #{face_fact_id}, дело владельцу лиц: {sent}")
        return {"about": face_id, "face_fact_id": face_fact_id, "deed_sent": sent}


#: Сколько стёртых записей фраза «Забыл: …» называет подряд; остальные - числом.
FORGOT_NAMED_MAX = 3


def _listed(forgot: Sequence[str]) -> str:
    """Стёртые записи одной строкой для фразы «Забыл: …»: первые три, остальные - «и ещё N»."""
    named = "; ".join(fact.rstrip(" .") for fact in forgot[:FORGOT_NAMED_MAX])
    rest = len(forgot) - FORGOT_NAMED_MAX
    return f"{named} и ещё {rest}" if rest > 0 else named


def _forget_refused(reason: str, message: str, count: int = 0) -> MCPToolResult:
    """Отказ тула стирания: ничего не стёрто, причину называет фраза диалога ``memory.forget.<причина>``."""
    return MCPToolResult(success=False, data={"status": "rejected", "reason": reason, "count": count}, message=message)


class MemoryForgetTool(MCPTool):
    """«Забудь, что я люблю чай», «сотри всё, что знаешь обо мне», «забудь меня»: стереть память о собеседнике (#7152).

    Стирает только записи того, кто говорит (:func:`_person`); чужие и общие - никогда. Всё разом - после согласия:
    тул отвечает ``needs_forget_confirmation`` с числом записей, а вопрос и «да, забудь» - дело диалога
    (``knowledge.TOOL_QUESTIONS``); ``confirm=true`` без вопроса этому же человеку не засчитывается
    (:class:`DeleteConfirmation`): модель одним вызовом память не сотрёт. Что стёрто, говорит код по ``forgot`` -
    списку, который вернула память. «Забудь меня» (``me``, ADR-0123 §11) - имя, голос, лицо и записи у всех хозяев
    (``forget_person``), с тем же вопросом.
    """

    #: forgot[...] - ответ fact_forget.forget_facts
    event_source = "inproc:voice_memory"

    def __init__(self, node: Any = None, clock: Callable[[], float] = time.time,
                 owners: Optional[Owners] = None) -> None:
        super().__init__(node)
        self._question = DeleteConfirmation(clock)
        self._owners = owners

    @property
    def name(self) -> str:
        return "memory_forget"

    @property
    def description(self) -> str:
        return (
            "Стереть из долгосрочной памяти записанное о собеседнике: «забудь, что я люблю чай», «сотри всё, что "
            "знаешь обо мне». Стирает только записи того, кто говорит. Одна запись - fact, по вызову на запись; всё - "
            "everything=true; «забудь меня» - me=true, вместе с именем, голосом и лицом. Согласие «да, забудь» тул "
            "спросит сам. Что стёрто, скажет код - сам «забыл» не говори. «Не забудь, …» - это memory_save."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="fact",
                type="string",
                description=(
                    "Запись, которую стереть: дословно из speaker_memory.facts или из memory_search. Там её нет - "
                    "одно-два слова, о чём она."
                ),
                required=False,
                default="",
            ),
            MCPToolParameter(
                name="everything",
                type="boolean",
                description="Стереть всё, что записано о собеседнике.",
                required=False,
                default=False,
            ),
            MCPToolParameter(
                name="me",
                type="boolean",
                description=(
                    "Забыть самого собеседника: имя, голос и лицо вместе с записями - «забудь меня», «забудь моё имя», "
                    "«удали моё лицо»."
                ),
                required=False,
                default=False,
            ),
            MCPToolParameter(
                name="confirm",
                type="boolean",
                description="Ставит код после «да, забудь» человека.",
                required=False,
                default=False,
            ),
            MCPToolParameter(
                name="speaker_id",
                type="string",
                description="Ставит код: чьи записи стирать.",
                required=False,
            ),
        ]

    def execute(self, **kwargs) -> MCPToolResult:
        memory = getattr(self.node, "voice_memory", None)
        if memory is None:
            return MCPToolResult(success=False, data=None, message="VoiceMemory не инициализирована.")
        speaker_id = _person(kwargs)
        if speaker_id is None:
            return _no_person()
        if kwargs.get("me"):
            return self._forget_me(memory, speaker_id, bool(kwargs.get("confirm")))
        fact = str(kwargs.get("fact") or "").strip()
        everything = bool(kwargs.get("everything"))
        if not fact and not everything:
            return MCPToolResult(success=False, data=None, message="Назови запись (fact) или поставь everything=true.")

        try:
            count = count_facts(memory, speaker_id) if everything else 0
            if count and not self._question.settle(speaker_id, bool(kwargs.get("confirm"))):
                return _forget_refused(kn.FORGET_CONFIRM_REASON, f"Стереть все записи о собеседнике ({count})?", count)
            forgot = forget_facts(memory, speaker_id, None if everything else fact)
        except Exception as e:
            self.log_error(f"[memory_forget] Error: {e}")
            return MCPToolResult(success=False, data=None, message=f"Ошибка стирания: {e}")
        # Тексты стёртого в журнал не пишем: человек просил их забыть.
        self.log_info(f"[memory_forget] speaker={speaker_id} всё={everything} стёрто={len(forgot)}")
        if not forgot:
            reason = kn.NOTHING_RECORDED_REASON if everything else kn.NOTHING_TO_FORGET_REASON
            return _forget_refused(reason, "Стирать нечего: такой записи нет.")
        return MCPToolResult(
            success=True,
            data={"event": "forgot", "forgot": forgot, "fact": _listed(forgot), "everything": everything,
                  "count": len(forgot), "speaker_id": speaker_id},
            message=f"Стёрто записей: {len(forgot)}.",
        )

    def _forget_me(self, memory: Any, speaker_id: str, confirm: bool) -> MCPToolResult:
        """«Забудь меня»: спросить, затем стереть у всех хозяев; кто не ответил, назван в ``left``."""
        if not self._question.settle(f"me:{speaker_id}", confirm):
            return _forget_refused(kn.FORGET_ME_CONFIRM_REASON, "Забыть собеседника совсем: имя, голос, лицо и записи?")
        if self._owners is None:
            self._owners = ros_owners(self.node)
        try:
            done = forget_person(memory, speaker_id, self._owners)
        except Exception as e:
            self.log_error(f"[memory_forget] Error: {e}")
            return MCPToolResult(success=False, data=None, message=f"Ошибка стирания: {e}")
        self.log_info(f"[memory_forget] speaker={speaker_id} весь человек: стёрто={done.erased} осталось={done.left}")
        if not done.erased:
            return _forget_refused("owner_unavailable" if done.left else kn.NOTHING_RECORDED_REASON,
                                   "Стереть не вышло: владельцы памяти не ответили." if done.left else "Стирать нечего.")
        return MCPToolResult(success=True, data={**done.data(), "speaker_id": speaker_id},
                             message=f"Человек забыт: {', '.join(done.erased)}.")


class MemorySearchTool(MCPTool):
    """
    Гибридный поиск по истории разговоров (FTS5 + семантический поиск).

    Помогает вспомнить что обсуждалось ранее — даже в прошлых сессиях.
    При наличии Ollama использует векторный поиск для смысловых запросов.
    """

    @property
    def name(self) -> str:
        return "memory_search"

    @property
    def description(self) -> str:
        return (
            "Поиск по долгосрочной памяти: сохранённые факты о пользователе "
            "(memory_save) И история разговоров со всех сессий. "
            "Используй когда нужно вспомнить что-то про пользователя "
            "('что я говорил про...', 'что ты обо мне знаешь') или сверить "
            "факт, который только что сохранил через memory_save — включая "
            "в этом же разговоре, сразу после сохранения. "
            "Возвращает и факты, и фрагменты прошлых разговоров, помечая "
            "каждый результат полем kind: 'fact' | 'turn'. "
            "Если ни факт, ни реплика не совпали, в результатах каталог "
            "фактов говорящего с source=\"fact_browse\"."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="query",
                type="string",
                description=(
                    "Поисковый запрос на русском или английском: 1–2 ключевых "
                    "слова в начальной форме, без перечислений и описаний."
                ),
                required=True,
            ),
            MCPToolParameter(
                name="limit",
                type="integer",
                description="Максимальное количество результатов (по умолчанию 5, максимум 20).",
                required=False,
            ),
            MCPToolParameter(
                name="speaker_id",
                type="string",
                description=(
                    "Опционально: voice-biometric id текущего спикера (из "
                    "<system_context>/<speaker_id>). Ищется только память "
                    "этого человека; без speaker_id и без узнанного "
                    "собеседника поиск не идёт (по всей памяти не ищем)."
                ),
                required=False,
            ),
        ]

    def execute(self, **kwargs) -> MCPToolResult:
        memory = getattr(self.node, "voice_memory", None)
        if memory is None:
            return MCPToolResult(
                success=False,
                data=None,
                message="VoiceMemory не инициализирована.",
            )

        query = kwargs.get("query", "").strip()
        limit = min(int(kwargs.get("limit", 5)), 20)
        # Issue #1770/#4023 — поиск только по памяти конкретного человека (``_person``); по всей памяти - никогда.
        speaker_id = _person(kwargs)

        if not query:
            return MCPToolResult(success=False, data=None, message="Параметр query не может быть пустым.")
        if speaker_id is None:
            return _no_person()

        try:
            # #4956: каталог фактов — только от инструмента. Прямой search()
            # без флага остаётся пустым на несовпадении (#3890). #4961: флаг
            # уходит лишь ядру, которое его принимает, иначе поиск падает.
            results, catalog_available = search_memory(memory, query, limit, speaker_id)
            self.log_info(
                f"[memory_search] query={query[:40]!r} speaker={speaker_id} "
                f"→ {len(results)} results "
                f"(vec={'yes' if memory.embedder.is_available() else 'no'})"
            )

            # Format for LLM readability. Issue #2793 — ``kind`` tells the
            # LLM (and any test) whether a hit is a saved fact
            # (``memory_save``, source="fact") or a historical conversation
            # line (source="fts"/"vec"/"hybrid"); ``.get`` defaults keep this
            # compatible with any ``VoiceMemory`` stand-in that only ever
            # returned turns (no "kind"/"category" keys).
            formatted = []
            for r in results:
                entry = {
                    "kind": r.get("kind", "turn"),
                    "role": r["role"],
                    "content": r["content"],
                    "session": r.get("session_id"),
                    "score": round(r.get("score", 0), 4),
                    "source": r.get("source", "fts"),
                }
                if r.get("kind") == "fact":
                    entry["category"] = r.get("category")
                formatted.append(entry)

            data = {
                "results": formatted,
                "total": len(formatted),
                "query": query,
                "limit": limit,
                "speaker_id": speaker_id,
                "has_more": len(formatted) == limit,
                "next_offset": limit if len(formatted) == limit else None,
            }
            hint = _empty_result_hint(query, len(formatted))
            if hint:
                data["hint"] = hint
            if not catalog_available:
                data["catalog"] = "unavailable"
            return MCPToolResult(
                success=True,
                data=data,
                message=f"Найдено {len(formatted)} результатов.",
            )
        except Exception as e:
            self.log_error(f"[memory_search] Error: {e}")
            return MCPToolResult(success=False, data=None, message=f"Ошибка поиска: {e}")


class MemoryContextTool(MCPTool):
    """
    Получить контекст из предыдущих сессий для инжекции в разговор.

    Возвращает последние реплики из прошлых сессий + сохранённые факты.
    Используй в начале разговора чтобы восстановить контекст.
    """

    @property
    def name(self) -> str:
        return "memory_context"

    @property
    def description(self) -> str:
        return (
            "Получить контекст памяти из предыдущих сессий: "
            "последние реплики + известные факты о пользователе. "
            "Используй в начале разговора для восстановления контекста, "
            "или чтобы напомнить себе что знаешь о пользователе."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="limit",
                type="integer",
                description="Количество последних реплик для загрузки (по умолчанию 10).",
                required=False,
            ),
            MCPToolParameter(
                name="query",
                type="string",
                description=(
                    "Опциональный поисковый запрос — если задан, возвращает релевантные "
                    "реплики вместо хронологических последних."
                ),
                required=False,
            ),
            MCPToolParameter(
                name="speaker_id",
                type="string",
                description=(
                    "Опционально: voice-biometric id текущего спикера (из "
                    "<system_context>/<speaker_id>). Контекст только этого "
                    "человека; без speaker_id и без узнанного собеседника "
                    "контекста нет (реплики и факты всех не отдаём)."
                ),
                required=False,
            ),
        ]

    def execute(self, **kwargs) -> MCPToolResult:
        memory = getattr(self.node, "voice_memory", None)
        if memory is None:
            return MCPToolResult(
                success=False,
                data=None,
                message="VoiceMemory не инициализирована.",
            )

        limit = min(int(kwargs.get("limit", 10)), 30)
        query = kwargs.get("query", "").strip() or None
        # Issue #1770/#4023 — контекст только конкретного человека (``_person``): реплики и факты всех - никогда.
        speaker_id = _person(kwargs)
        if speaker_id is None:
            return _no_person()

        try:
            ctx = memory.get_context(limit=limit, query=query, speaker_id=speaker_id)
            facts_block = memory.format_facts_for_prompt(speaker_id=speaker_id)
            stats = memory.get_stats()

            self.log_info(
                f"[memory_context] turns={len(ctx['recent_turns'])} facts={len(ctx['facts'])} "
                f"speaker={speaker_id} "
                f"total_sessions={ctx['sessions']} vec={ctx['vec_enabled']}"
            )

            return MCPToolResult(
                success=True,
                data={
                    "recent_turns": [
                        {
                            "role": t["role"],
                            "content": t["content"],
                            "session": t["session_id"],
                        }
                        for t in ctx["recent_turns"]
                    ],
                    "facts_block": facts_block,
                    "facts": ctx["facts"],
                    "stats": {
                        "total_turns": ctx["total_turns"],
                        "total_sessions": ctx["sessions"],
                        "vec_enabled": ctx["vec_enabled"],
                        "db_size_kb": stats["db_size_kb"],
                    },
                    "current_session": ctx["current_session"],
                    "speaker_id": speaker_id,
                },
                message=(
                    f"Контекст: {len(ctx['recent_turns'])} реплик из прошлых сессий, "
                    f"{len(ctx['facts'])} фактов о пользователе."
                ),
            )
        except Exception as e:
            self.log_error(f"[memory_context] Error: {e}")
            return MCPToolResult(success=False, data=None, message=f"Ошибка получения контекста: {e}")


# ---------------------------------------------------------------------------
# FaqSearchTool — event FAQ retrieval
# ---------------------------------------------------------------------------


class FaqSearchTool(MCPTool):
    """Search the active event's FAQ for answers to visitor questions.

    Uses ``node.faq_store`` (a :class:`FAQStore` instance set on MCPServer
    during ``_init_faq_store``). When event mode is not active or the FAQ
    file was not loaded, returns a clear "FAQ not available" message so the
    LLM can fall back gracefully.
    """

    @property
    def name(self) -> str:
        return "faq_search"

    @property
    def description(self) -> str:
        return (
            "Поиск по FAQ активного мероприятия. "
            "Используй когда пользователь спрашивает о программе, локации, "
            "поступлении, организации или других деталях мероприятия. "
            "Возвращает вопрос-ответные пары из загруженного FAQ-файла."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="query",
                type="string",
                description="Поисковый запрос — вопрос или ключевые слова о мероприятии.",
                required=True,
            ),
            MCPToolParameter(
                name="limit",
                type="integer",
                description="Максимальное количество результатов (по умолчанию 3, максимум 10).",
                required=False,
            ),
        ]

    @property
    def execution_type(self):
        from ..base import ToolExecutionType
        return ToolExecutionType.FAST

    @property
    def read_only(self) -> bool:
        return True

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, query: str, limit: int = 3) -> MCPToolResult:
        faq_store = getattr(self.node, "faq_store", None)
        if faq_store is None:
            return MCPToolResult(
                success=False,
                error="FAQ-хранилище не инициализировано. Режим мероприятия не активен или FAQ-файл не загружен.",
            )

        event_profile = getattr(self.node, "event_profile", None)
        event_id = None
        if event_profile is not None:
            event_id = getattr(event_profile, "event_id", None)

        if not event_id:
            return MCPToolResult(
                success=False,
                error="Не задан event_id — профиль мероприятия не загружен.",
            )

        limit = max(1, min(int(limit), 10))
        try:
            results = faq_store.search(query=query.strip(), event_id=event_id, limit=limit)
        except Exception as exc:
            self.log_error(f"[faq_search] search failed: {exc}")
            return MCPToolResult(
                success=False,
                error=f"Ошибка поиска по FAQ: {exc}",
            )

        if not results:
            return MCPToolResult(
                success=True,
                data={"query": query, "event_id": event_id, "found": 0},
                message=f"По запросу '{query}' в FAQ мероприятия ничего не найдено.",
            )

        self.log_info(f"[faq_search] query={query!r} event={event_id} → {len(results)} matches")
        formatted = []
        for r in results:
            formatted.append({
                "question": r.get("question", ""),
                "answer": r.get("answer", ""),
                "category": r.get("category", ""),
            })

        return MCPToolResult(
            success=True,
            data={
                "query": query,
                "event_id": event_id,
                "found": len(results),
                "results": formatted,
            },
            message=f"Найдено {len(results)} совпадений в FAQ мероприятия.",
        )

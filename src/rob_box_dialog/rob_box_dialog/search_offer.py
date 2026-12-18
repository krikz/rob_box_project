"""Подъезд к знакомому, которого нет в кадре, - вопросом «Поискать?» (rob_box_project#6159; договорённость с vector
17.12.2026 23:39Z).

``approach_person`` подъезжает только к тому, кто в кадре: на «подъедь к Петру Сергеевичу», когда он в холле, тул
отказывает ``person_not_in_view``, и звучало «Пётр Сергеевич сейчас не в кадре.» - на этом всё. Поиск знакомого
(``knowledge.FIND_TOOL``) едет туда, где человека встречали, но глагол «подъедь» его в срез не ставит (срез ставит его
по «найди …» и словам доклада). Теперь на такой отказ одиночного подъезда по имени, когда поиск у агента есть, код
спрашивает «Пётр Сергеевич сейчас не в кадре. Поискать?» - с последней встречей, если её дал тул (поля поиска
``knowledge.FIND_SEEN_WORDS_FIELD``, ``FIND_SEEN_PLACE_FIELD``), - и кладёт кадр предложения ``trip_ask`` с командой
поиска, когда вопрос отдан в речь (:func:`arm`). «Да» («поищи», «найди его») исполняет поиск КОД, как «да» на
«Поехать: …?» (``turn.answer_trip``); «нет» - «Хорошо, не ищу.» (``trip_ask.declined``).

Не спрашивает: ход остановки (исход подъезда там идёт модели, ``stop_move``), команда не из одного подъезда (вереница,
подъезд рядом с другими действиями - фразу исхода строит код по всем), подъезд без имени, другой отказ, агент без
поиска. Решает код (ADR-0148). Чистый модуль: сессия - у вызывающего.
"""

from __future__ import annotations

from types import MappingProxyType
from typing import Optional, Sequence, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog import trip_ask
from rob_box_dialog.agents import agent_spec, tools_for
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session, SessionSnapshot

#: Эмоция вопроса: не грусть провала подъезда.
_ASK_EMOTION = "neutral"


def offered(snap: SessionSnapshot, source: str, results: Sequence[ActionResult]) -> Optional[Tuple[str, Command]]:
    """Вопрос «… Поискать?» и команда поиска или ``None`` (см. модуль: когда не спрашивает)."""
    if source in kn.STOP_SOURCES or len(results) != 1:
        return None
    result = results[0]
    name = _missed(result)
    if not name or kn.FIND_TOOL not in tools_for(agent_spec(snap.agent), snap.owners):
        return None
    search = Command(actions=(ToolCall(kn.FIND_TOOL, MappingProxyType({kn.APPROACH_NAME_FIELD: name})),))
    return phrases.text(_key(result), **_slots(result, name)), search


def ask(snap: SessionSnapshot, source: str, results: Sequence[ActionResult], outcome: Optional[str],
        emotion: Optional[str]) -> Tuple[Optional[str], Optional[str], Optional[Command]]:
    """Фраза исхода хода, её эмоция и команда поиска для кадра: на отказ подъезда «не в кадре» - вопрос
    (:func:`offered`) вместо фразы провала, эмоцией вопроса; иначе - как было, без поиска."""
    found = offered(snap, source, results)
    if found is None:
        return outcome, emotion, None
    return found[0], _ASK_EMOTION, found[1]


def arm(session: Session, search: Optional[Command], speech_id: Optional[str]) -> None:
    """Кадр предложения поиска (``trip_ask.offer``), когда вопрос отдан в речь; окно ответа откроется, когда он
    отзвучит (``trip_ask.spoken``). Не отдан (тишина, эпоха ушла) - кадра нет."""
    if search is not None and speech_id:
        trip_ask.offer(session, search, speech_id)


def _missed(result: ActionResult) -> str:
    """Имя знакомого из отказа подъезда «не в кадре» или ``""``: другой тул, исход или подъезд без имени."""
    if result.tool != kn.APPROACH_TOOL or result.status != "rejected":
        return ""
    if result.data.get(kn.NAV_OUTCOME_FIELD) != kn.APPROACH_NOT_IN_VIEW:
        return ""
    return str(result.data.get(kn.APPROACH_NAME_FIELD) or "").strip()


def _seen(result: ActionResult) -> Tuple[str, str]:
    """Последняя встреча из данных отказа: когда (слова тула) и у какой точки; нет - ``""``."""
    words = str(result.data.get(kn.FIND_SEEN_WORDS_FIELD) or "").strip()
    place = str(result.data.get(kn.FIND_SEEN_PLACE_FIELD) or "").strip()
    return words, place


def _key(result: ActionResult) -> str:
    words, place = _seen(result)
    if words and place:
        return kn.SEARCH_OFFER_SEEN_AT
    return kn.SEARCH_OFFER_SEEN if words else kn.SEARCH_OFFER


def _slots(result: ActionResult, name: str) -> dict:
    words, place = _seen(result)
    return {kn.APPROACH_NAME_FIELD: name, kn.FIND_SEEN_WORDS_FIELD: words, kn.FIND_SEEN_PLACE_FIELD: place}


__all__ = ["arm", "ask", "offered"]

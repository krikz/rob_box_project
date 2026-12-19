"""Поездка, которой человек не просил глаголом движения, - вопросом (rob_box_project#6159).

База едет только по глаголу человека («съезди», «поезжай»): тулов поездки без него в срезе хода нет
(``tools_view.available_tools``). Стенд HIL 17.12.2026 18:25Z: «из санузла сигаретами тянет - разберись и доложи
начальнику» - план модели «загляну в санузел, потом доложу» был верный, а ехать было нечем: «ехать не могу». Слово
владельца в ТГ 18:51Z: «думаю да, но лучше в таком случае он переспросит и ждёт подтверждения».

Модель позвала поездку к цели (``knowledge.TRIP_ASK_TOOLS``) вне среза - мост команд (``command_bridge.trip_offer``)
не повторяет запрос с нарушением, а отдаёт ходу команду с пометкой ``Command.unasked``. Ход её не исполняет, а
предлагает (:func:`question`, ``turn.offer_trip``): «Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду.» -
и кладёт кадр ``TRIP_ASK_SCENE`` с командой (:func:`offer`). Вопрос отзвучал - окно ответа (:func:`spoken`); не
прозвучал - кадра нет. Следующая реплика человека из :data:`ANSWER_SOURCES` (:func:`reply`):

* «да» (и «давай», «поезжай», «да, в санузел» - закрытая грамматика :func:`answer`) - ту же команду целиком (поездки,
  поручения по приезде, слова плана) исполняет КОД, без LLM;
* «нет» - фраза кода ``TRIP_ASK_DECLINED``, робот не едет;
* другая реплика - предложение не принято: кадр снят, ход идёт к LLM как обычно.

Кадр снимают и срок, новый вопрос робота, тишина, оператор (``knowledge.TOOL_ASK_CLOSED_BY``), вопрос тула и вопрос
модели, стоп (``Session.replace_epoch``), новая сессия. Решает код (ADR-0148), окно - кадр сессии с TTL (ADR-0150
§7.2). Чистый модуль: часы - у сессии.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, replace
from typing import FrozenSet, Optional, Sequence, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import ALONE_PHRASE, PERFORM_ANSWER, VOICE
from rob_box_dialog.command import Command, ToolCall, parse, to_args
from rob_box_dialog.session import Session
from rob_box_dialog.words import strip_wake_word

_TOKEN = re.compile(r"\w+")
#: Поля данных кадра (``SceneFrame.payload``; ``/dialog/session`` отдаёт их JSON-ом): команда в полях схемы
#: (``command.to_args``), цели вопроса, id реплики вопроса, начало окна ответа и слова просьбы, на которую робот
#: предложил поехать.
_COMMAND, _TARGETS, _SPEECH_ID, _ASKED_AT, _WORDS = "command", "targets", "speech_id", "asked_at", "words"
#: Кто отвечает на предложение: голос с вейком, «да»/«нет» без вейка в окне вопроса (``address``), фраза режима
#: «наедине». Не отвечают ответы на другие вопросы робота (имя, приветствие), ход на остановке маршрута, подхват
#: бэклога и голый вейк.
ANSWER_SOURCES: Tuple[str, ...] = (VOICE, PERFORM_ANSWER, ALONE_PHRASE)
#: Основа слова цели в ответе: слово без двух последних букв, но не короче этого («санузел» → «сануз»: «в санузле»).
_STEM_MIN = 4


def _norm(word: str) -> str:
    return word.lower().replace("ё", "е")


def _forms(words: Sequence[str]) -> FrozenSet[str]:
    return frozenset(_norm(w) for w in words)


_YES, _NO = _forms(kn.TOOL_ANSWER_YES), _forms(kn.TOOL_ANSWER_NO)
_LINKS = _forms(kn.TOOL_ANSWER_FILLER + kn.TRIP_ASK_LINKS)
_VERBS = tuple(_norm(stem) for stem in kn.TRIP_ASK_VERBS)


@dataclass(frozen=True)
class Reply:
    """Ответ человека на предложение поехать: команда предложения, ``yes`` - согласие и ``words`` - слова просьбы, на
    которую робот предложил поехать (ход продолжения просьбы после её вереницы видит их, а не «да»)."""

    command: Command
    yes: bool
    words: str = ""


def target_of(call: ToolCall) -> str:
    """Чем назвать цель поездки в вопросе: точка - её имя, человек - имя или кличка; без имени - слова кода
    (``TRIP_ASK_PERSON`` / ``TRIP_ASK_PLACE``)."""
    name = call.args.get("waypoint" if call.tool == "navigate_to_waypoint" else "name")
    if isinstance(name, str) and name.strip():
        return name.strip()
    return kn.TRIP_ASK_PERSON if call.tool in (kn.APPROACH_TOOL, kn.FIND_TOOL) else kn.TRIP_ASK_PLACE


def targets(cmd: Command) -> Tuple[str, ...]:
    """Цели поездок команды по порядку."""
    return tuple(target_of(call) for call in cmd.actions if call.tool in kn.TRIP_ASK_TOOLS)


def question(cmd: Command) -> str:
    """Вопрос кода: «Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду.»"""
    return phrases.text(kn.TRIP_ASK_QUESTION, targets=kn.TRIP_ASK_JOIN.join(targets(cmd)))


def offer(session: Session, cmd: Command, speech_id: str, words: str = "") -> None:
    """Кадр предложения: команда без пометки ``unasked`` (её исполнит «да»), цели, id реплики вопроса и слова просьбы
    ``words``. Окна ответа ещё нет - вопрос звучит; срок - ожидание конца вопроса и окно."""
    session.pop_scene(kn.TRIP_ASK_SCENE)
    session.push_scene(kn.TRIP_ASK_SCENE, "code", ttl_s=kn.TRIP_ASK_QUESTION_WAIT_S + kn.REPLY_WINDOW_S,
                       payload={_COMMAND: to_args(replace(cmd, unasked=())), _TARGETS: list(targets(cmd)),
                                _SPEECH_ID: speech_id, _ASKED_AT: None, _WORDS: words})


def spoken(session: Session, speech_id: str, spoken_chars: int) -> None:
    """Реплика отзвучала (``TurnEngine.speech_ended``). Это вопрос предложения: прозвучал хоть частью - окно ответа от
    его конца (``asked_at`` - конец + грейс микрофона); не прозвучал - кадр снят. Кадр живёт грейс и
    ``TRIP_ASK_KEEP_S``: столько на вопрос отвечают с вейком («Роббокс, да»), а «да» без вейка - только в окне
    ``REPLY_WINDOW_S`` (``address``)."""
    frame = session.snapshot.top(kn.TRIP_ASK_SCENE)
    if frame is None or frame.payload.get(_SPEECH_ID) != speech_id or frame.payload.get(_ASKED_AT) is not None:
        return
    if spoken_chars <= 0:
        session.pop_scene(kn.TRIP_ASK_SCENE)
        return
    session.arm_scene(kn.TRIP_ASK_SCENE, kn.IDENTITY_MIC_GRACE_S + kn.TRIP_ASK_KEEP_S,
                      {_ASKED_AT: session.now() + kn.IDENTITY_MIC_GRACE_S})


def pending(session: Session) -> Optional[Command]:
    """Предложенная команда или ``None``: кадра нет, срок вышел (кадр снимает ``Session.expire`` хоста раз в секунду,
    срок здесь проверяется сам) или команда в кадре не разбирается."""
    frame = session.snapshot.top(kn.TRIP_ASK_SCENE)
    if frame is None or (frame.ttl_until is not None and frame.ttl_until <= session.now()):
        return None
    cmd = parse(dict(frame.payload.get(_COMMAND) or {}))
    return cmd if isinstance(cmd, Command) and cmd.actions else None


def close(session: Session) -> None:
    """Снять кадр предложения."""
    session.pop_scene(kn.TRIP_ASK_SCENE)


def answer(text: str, cmd: Command, wake_words: Optional[Sequence[str]] = None) -> Optional[bool]:
    """Ответ на предложение по закрытой грамматике (``knowledge.TRIP_ASK_VERBS``): реплика без вейка целиком из «да» /
    «нет», согласия ехать, связок и слов целей вопроса. Есть «нет» - ``False``; иначе «да» или глагол - ``True``; лишнее
    слово или ни «да», ни глагола - ``None`` (не ответ). У предложения одного поиска (:func:`search_only`, «Поискать?»)
    согласие и глагол поиска (``knowledge.TRIP_ASK_SEARCH_VERBS``: «поищи», «найди его»)."""
    stems, verbs = _target_stems(cmd), _verbs(cmd)
    kinds = [_kind(_norm(w), stems, verbs) for w in _TOKEN.findall(strip_wake_word(text or "", wake_words))]
    if not kinds or None in kinds:
        return None
    if "no" in kinds:
        return False
    return True if "yes" in kinds else None


def search_only(cmd: Command) -> bool:
    """Предложение - один поиск знакомого («Поискать?», ``search_offer``), а не поездка."""
    return bool(cmd.actions) and all(call.tool == kn.FIND_TOOL for call in cmd.actions)


def declined(cmd: Command) -> str:
    """Ключ фразы на «нет»: «Хорошо, не ищу.» у предложения поиска, иначе «Хорошо, не еду.»."""
    return kn.TRIP_ASK_DECLINED_SEARCH if search_only(cmd) else kn.TRIP_ASK_DECLINED


def _verbs(cmd: Command) -> Tuple[str, ...]:
    search = tuple(_norm(stem) for stem in kn.TRIP_ASK_SEARCH_VERBS) if search_only(cmd) else ()
    return _VERBS + search


def _target_stems(cmd: Command) -> Tuple[str, ...]:
    """Основы слов целей вопроса: «Пётр Сергеевич» - «петр», «сергееви» (ответ «к Петру Сергеевичу»)."""
    words = (_norm(w) for target in targets(cmd) for w in _TOKEN.findall(target))
    return tuple(w[:max(_STEM_MIN, len(w) - 2)] for w in words if len(w) >= _STEM_MIN)


def _kind(word: str, stems: Sequence[str], verbs: Tuple[str, ...] = _VERBS) -> Optional[str]:
    """Роль слова в ответе: ``no``, ``yes`` (согласие или глагол езды), ``filler`` (связка, слово цели) или ``None``."""
    if word in _NO:
        return "no"
    if word in _YES or word.startswith(verbs):
        return "yes"
    if word in _LINKS or word.startswith(tuple(stems)):
        return "filler"
    return None


def reply(session: Session, text: str, source: str) -> Optional[Reply]:
    """Ответ человека на открытое предложение (:func:`pending`, :func:`answer`) или ``None``. Реплика из
    :data:`ANSWER_SOURCES` при открытом предложении его снимает: «да»/«нет» - :class:`Reply`, другая реплика - ``None``
    (предложение не принято, ход идёт как обычно). Реплика из других источников кадр не трогает."""
    cmd = pending(session) if source in ANSWER_SOURCES else None
    if cmd is None:
        return None
    frame = session.snapshot.top(kn.TRIP_ASK_SCENE)
    words = str(frame.payload.get(_WORDS) or "") if frame is not None else ""
    close(session)
    verdict = answer(text, cmd, session.snapshot.wake_words)
    return Reply(cmd, verdict, words) if verdict is not None else None


def describe(cmd: Command) -> str:
    """Строка лога предложения: тулы и цели поездок."""
    trips = [f"{call.tool}:{target_of(call)}" for call in cmd.actions if call.tool in kn.TRIP_ASK_TOOLS]
    return f"{' '.join(trips)} действий={len(cmd.actions)}"


__all__ = ["ANSWER_SOURCES", "Reply", "answer", "close", "declined", "describe", "offer", "pending", "question",
           "reply", "search_only", "spoken", "target_of", "targets"]

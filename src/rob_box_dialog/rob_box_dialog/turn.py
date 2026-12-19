"""Ход диалога v2 без ROS: адресованная реплика → Tier-1 или команда LLM → исполнение → фраза кода (ADR-0150 §3, §4.1,
§7.3, §8; PR-8 ч.8d).

:class:`TurnEngine` — весь ход в одном месте и только вызовами модулей пакета: грамматика Tier-1 (``grammar.match``,
0 вызовов LLM), снимок хода (``context.build_context``) и окно истории (``turn_log``: озвученное, исходы действий и
метки кода), срез тулов
(``tools_view.available_tools``), команда модели, исполнение действий владельцам, фраза об исходе из события
(``respond``), дедлайн хода (``deadline``), e2e-события (``e2e_events``). Транспорт — :class:`Ports` снаружи (ROS-хост
``dialog_node``, ч.8e): вызов LLM с разбором и повтором по нарушениям, исполнитель действий (тот же MCP-провайдер
тулов, что у v1, — одна дорога исполнения), речь, стадии хода (``TurnEvent`` + рефлексы), отмена речи, интент.

Правила хода (ADR-0148: решает код):

* голое «робот» без бэклога — только рефлекс ``addressed``, 0 вызовов LLM, 0 речи (§7.3 п.1); с подхватом бэклога
  (В12″) — модель получает подхваченные фразы каждую со своим автором (``[говорит: …]`` на момент фразы, не
  того, кто сказал «робот»), и они остаются в окне прошлыми репликами;
* Tier-1 — исполняет код (стоп, тишина, громкость, голос, новая сессия, очередь показа лица «покажи по очереди
  радость, грусть и удивление» — ``play_animation`` на сцену, лицо итога и его очередь; «повтори, я не
  расслышал» — последняя озвученная реплика робота дословно, ``TurnLog.last_spoken``: модель не зовётся и
  идущее выступление не правит), спорный стоп (В19) идёт в LLM;
* вопрос тула («Удалить «X»? Скажи «да, удаляй».», ``knowledge.TOOL_QUESTIONS``) — окно ответа в сессии
  (``tool_ask``): ответ «да, удаляй» исполняет код подтверждённым вызовом, фраза — из результата тула; «нет» —
  фраза кода; другие слова — к LLM с тулом вопроса в срезе. Вопрос — не провал: фраза и лицо не грустят
  (``respond.failed``);
* невалидная команда (после повтора моста) — допустимые действия исполняются, итог (или честное «не понял») говорит
  код, ход ``done`` (Шифу 23.10); спасённый ``query`` возвращает данные модели, пока есть итерации, иначе код
  говорит по данным; ``speech`` рядом с тихими действиями (``knowledge.QUIET_WITH_SPEECH_TOOLS``) законен;
  ``passed`` — тихо;
* форма команды хода (:func:`command_form`): ``passed`` есть в схеме только при подхвате бэклога (адресованную
  реплику модель молчанием не закрывает — нарушение и повтор моста), голос реплики — только по просьбе о голосе,
  подложка сказки, анекдота и стиха — только по просьбе о музыке в этой реплике (``Form.backing``);
  путь пения решает хост до модели (:func:`sing_route`: ``live:song`` — поёт сам, ``perform`` обязателен,
  генерация и трек вне среза; ``generate:…`` — ``generate_music`` обязателен, песня выступлением — нарушение);
* голый неслышимый ответ (``play_animation`` без слов) на адресованную реплику, где анимацию не просили
  (``tools_view.needs_words``), не исполняется: модель получает нарушение ``VIOLATION_SILENT_ANSWER``
  следующей итерацией (≤ ``COMMAND_RETRIES_MAX`` повторов); повтор кончился — анимация и фраза кода, не молчание;
  команда из одной ``expression`` — тот же класс: по прямой просьбе («покажи, как тебе грустно») лицо молча,
  иначе повтор; человек сам просил без слов («молча», «без слов», ``tools_view.silent_asked``) — лицом и
  анимацией одинаково без речи и без нарушения;
* агент чата: человек просит сделать роботом («покекай роботом», «через робота», «вслух» —
  ``knowledge.CHAT_ROBOT_ASK_FORMS``; вопрос с теми же словами — справка, ``words.asks_question``), а команда — только
  текст в чат (:func:`robot_owed`): тот же путь — нарушение ``VIOLATION_REMOTE_OWED`` и повтор, повтор
  кончился — слова модели уходят в чат, а рядом код говорит факт «На роботе ничего не сделал.» (ответ не подменяется);
* выступление рядом с музыкой, запущенной той же командой («агитируй толпу под Калинку-Малинку»), идёт поверх неё
  (:func:`over_ordered_music`, ``knowledge.PERFORM_OVER_TOOLS``); голос, о котором просил человек («спой голосом
  Алисы», поле ``voice`` открыто формой), — голос всех его сегментов один раз (:func:`asked_voice`);
* экспрессия команды (эмоция, жест, сцена лица LLM) красит рефлекс итога ``done`` (:func:`done_expression` →
  ``Ports.stage(..., expression=)`` → ``expression.merge``), отдельного запроса лицу нет; исполненный ``play_animation``
  красит его своей сценой, сценой лица и временем (:func:`shown_face`: тул лицо не трогает); в тишине и у
  отменённого хода — рефлекс как есть; показ по просьбе держится ``expression.show_seconds`` (≥
  ``FACE_SHOW_MIN_S``, а не 3 с рефлекса), пачка ``play_animation`` — очередью (``Shown.then``); лица команды
  нет, а код сказал грустную фразу (провал, отказ чтения памяти) — итог грустный, а не рефлекс ``happy``;
* действия — владельцам; ``speech`` при действиях не звучит (§4.1), звучит фраза кода об исходе и ``perform``;
* ``query`` — данные обратно модели, не больше ``knowledge.LLM_QUERY_ITERATIONS_MAX`` итераций, и рядом с действиями
  тоже (``[play_animation, music_library list]`` — действия исполнены, об их исходе говорит код, модели уходят
  данные ``query``); действие, уже исполненное в этом ходе, следующая итерация не повторяет (:func:`unrepeated`,
  ``music_library play`` не перезапускает трек), сцены ``play_animation`` прошлой итерации лицо модели не
  перекрывает (``command_face(earlier=)``); последний вызов модели идёт без query-тулов в схеме (читать нечем —
  остаётся сказать итог), а если она всё же просит query (или только повторяет сделанное) и её слов не слышно — ход
  ``done`` с фразой кода по данным (``query_fallback``: у списка библиотеки — число треков и названия, п.3), а не
  молчащий ``failed`` (В21); чтение памяти,
  отклонённое кодом без собеседника, на вопрос о памяти о самом человеке — фраза кода (``memory.voiced_refusals``), на остальные реплики — данные модели, и она отвечает на вопрос;
* ход ведётся до конца, пока провайдер жив, но не дольше ``TURN_CEILING_S`` (В31): ~``PROGRESS_AFTER_S`` тишины —
  одна промежуточная фраза кода (``understand.progress``/``media.progress``); потолок в ожидании LLM — фраза с именем
  провайдера, в ожидании действия — фраза его класса о таймауте (не «не понял»); цепочка провайдеров отказала —
  фраза сразу, без ожидания потолка; строка ``provider_latency``;
* ясный стоп — перебивание (``interrupt.py``, PR-9): речь и выступление гаснут по слову («стой» — сразу, «хватит» —
  на границе предложения), эпоха + 1; отменённый ход старой эпохи — ``cancelled``, а доживший до ответа модели —
  молчит и ничего не исполняет (``stale_epoch``).
"""

from __future__ import annotations

import functools
import inspect
import json
import logging
import random
import time
import unicodedata
import uuid
from dataclasses import dataclass, field, fields, replace
from types import MappingProxyType
from typing import (Any, Awaitable, Callable, Collection, Dict, FrozenSet, Iterable, List, Mapping, Optional, Protocol,
                    Sequence, Tuple)

from rob_box_core.speaker_wire import NAME_CONFIRMED
from rob_box_core.tool_catalog import get_tool
from rob_box_core.utterance import Sink, Utterance
from rob_box_dialog import alone
from rob_box_dialog import ask_reply
from rob_box_dialog import counting
from rob_box_dialog import fact_dictation
from rob_box_dialog import face_group
from rob_box_dialog import face_scene
from rob_box_dialog import foreign_name
from rob_box_dialog import identity_ask
from rob_box_dialog import knowledge as kn
from rob_box_dialog import memory
from rob_box_dialog import pickup_parties
from rob_box_dialog import siren_ask
from rob_box_dialog import speech_show
from rob_box_dialog.voice_warmth import no_warm_voices
from rob_box_dialog import state_claim
from rob_box_dialog import stop_move
from rob_box_dialog import stop_talk
from rob_box_dialog import theme_switch
from rob_box_dialog import phrases
from rob_box_dialog import tool_ask
from rob_box_dialog import track_ref
from rob_box_dialog import search_offer, trip_ask
from rob_box_dialog import action_chain
from rob_box_dialog.address import GREETING_REPLY, GREETING_WAKE, VOICE, WORDLESS, Addressed
from rob_box_dialog.agents import agent_spec, allows_tier1, tools_for
from rob_box_dialog.command import (Command, Expression, Form, Goal, Invalid, Performance, Result, ToolCall,
                                    current_form, explain, fit_speech, loud_actions, plans_trip, turn_form)
from rob_box_dialog.context import build_context
from rob_box_dialog.deadline import TIMEOUT_PHRASE, DeadlineExpired, ProviderFailed, TurnDeadline, latency_line
from rob_box_dialog.execute import end_wait_s, full_wait, promising, wait_s
from rob_box_dialog.expression import face_label, show_seconds, shown_scene, shows
from rob_box_dialog.given_words import sung_as_given
from rob_box_dialog.grammar import Tier1Command, Voices, match, own_voices
from rob_box_dialog.heard import (HEARD_MARK, STOP_REASK_REASON, should_reask_stop,
                                  stop_reask_phrase)
from rob_box_dialog.interrupt import Interrupt, interrupt_for, stop_music_calls, stops_music
from rob_box_dialog.music_state import after_stop
from rob_box_dialog.respond import (ActionResult, asks, audible, classed, failed, join, outcome_emotion,
                                    phrase_from_result, reconcile_stops)
from rob_box_dialog.session import Session, SessionSnapshot, SpeakerRef
from rob_box_dialog.speaker_adapter import asks_recognized, known_voice_registers, recognition_reply, speaker_block
from rob_box_dialog.window_reset import WindowGuard, reset_if_idle, reset_window
from rob_box_dialog.words import (asks_own_memory_condition, asks_question, asks_to_listen, has_form,
                                  music_stop_claimed, same_stop_rest)
from rob_box_dialog.tools_view import (abilities_asked, asked_trip_tools, available_tools, catalogs_asked,
                                       find_named, library_asked, music_asked, needs_words, report_named, robot_asked,
                                       show_asked, speech_asked, stop_slice, voice_asked, voice_named)
from rob_box_dialog.turn_log import (PERFORM_STARTED, SPEECH_OVER, SPEECH_SOUNDING, TOOL, USER, TurnAggregate,
                                     TurnLog, note_started, pending_fillers, phrase_label, results_of, speaker_label,
                                     speech_state)

_LOG = logging.getLogger(__name__)
#: Строка лога хода v2 (вход, решение, итог).
LOG_MARK = "🧭 [turn-v2]"
_QUERY = "query"
_FAILED = ("rejected", "timeout")
#: Ход закрыт, но принятый тул не вызван (ADR-0148). Речь без старта судит отчёт e2e, не эта отметка.
UNKEPT = "unkept"
#: Строка лога подхвата бэклога голым «робот».
PICKUP_MARK = "🗒️ [backlog] pickup"
#: Метка строк лога окна вопроса тула: «открыт» после вопроса, «ответ» на реплику в окне.
ASK_MARK = "❓ [tool-ask]"
#: Метка строк лога предложения поехать (``trip_ask``, rob_box_project#6159): вопрос, ответ, задание оператора.
TRIP_ASK_MARK = "❓ [trip-ask]"
#: ``_Turn.reason`` хода с предложением поехать и ходов-ответов на него.
TRIP_ASKED, TRIP_CONFIRMED, TRIP_DECLINED = "trip_ask:asked", "trip_ask:confirmed", "trip_ask:declined"
#: Раздел снимка с исходами действий прошлых ходов (окно ``turn_log``: ``tool`` — структурой, не в тексте реплик).
RECENT_ACTIONS = "recent_actions"
#: Раздел снимка хода с фразой: фоновая фраза того же собеседника (``Backlog.recent_unaddressed``, §7.3).
RECENT_UNADDRESSED = "recent_unaddressed"
#: Раздел снимка хода с фразой: все фоновые фразы всех авторов за последние ``BACKGROUND_WINDOW_S`` (В23, 23.10).
BACKGROUND_SINCE_REPLY = "background_since_reply"
#: Раздел снимка: сводка фона кодом - число голосов, кто узнан, сколько безымянных (``backlog.voices_summary``, #4212).
BACKGROUND_SUMMARY = "background_summary"
#: Раздел снимка: робот в пути и куда (:func:`trip_view`, rob_box_project#5524).
TRIP = "trip"


def trips_in_flight(ports: Any) -> Tuple[Any, ...]:
    """Поездки агента в пути - запросы тулов поездки, итог которых ещё не пришёл (``execute.Executor.trips``), по
    необязательному порту ``trips_in_flight``. Порта нет (чат, пульт оператора) - ``()``: признака «в пути» у такого
    хоста нет, ход идёт, как раньше."""
    ask = getattr(ports, "trips_in_flight", None)
    return tuple(ask()) if callable(ask) else ()


def trip_view(trips: Sequence[Any]) -> Optional[Mapping[str, Any]]:
    """Раздел ``trip`` снимка хода: робот в пути и куда. ``trips`` - запросы поездок в порядке отправки; цель называют
    слова вызова последнего (прежнюю цель он вытеснил, rob_box_project#5632): точка или координаты. Слежение за
    человеком (rob_box_project#6036) - за кем: имя вызова или ``knowledge.FOLLOW_ANYONE``; за предметом
    (rob_box_project#6074) - слово предмета из вызова. Поиск знакомого (rob_box_project#6151) - кого ищет: имя
    вызова. Не едет - ``None``."""
    if not trips:
        return None
    tool = getattr(trips[-1], "tool", None)
    if tool in kn.FOLLOW_TOOLS:
        return {"driving": True, "following": _followed(trips[-1].args)}
    if tool == kn.FIND_TOOL:
        return {"driving": True, "searching": _followed(trips[-1].args)}
    args = trips[-1].args
    waypoint = args.get(kn.NAV_WAYPOINT_ARG)
    if isinstance(waypoint, str) and waypoint.strip():
        return {"driving": True, "to": waypoint.strip()}
    if all(isinstance(args.get(axis), (int, float)) and not isinstance(args.get(axis), bool) for axis in ("x", "y")):
        return {"driving": True, "to": {"x": args["x"], "y": args["y"]}}
    return {"driving": True}


def _followed(args: Mapping[str, Any]) -> str:
    """За кем или за чем едет слежение: имя аргумента вызова, слово предмета (``knowledge.FOLLOW_OBJECT_ARG``) или
    ``knowledge.FOLLOW_ANYONE`` («за мной» - без имени)."""
    name = args.get(kn.APPROACH_NAME_FIELD) or args.get(kn.FOLLOW_OBJECT_ARG)
    return name.strip() if isinstance(name, str) and name.strip() else kn.FOLLOW_ANYONE


def host_sections(snap: SessionSnapshot, music: Any, providers: Sequence[Any] = (),
                  noted: Tuple[Optional[str], Optional[Mapping[str, Any]]] = (None, None)) -> Mapping[str, Any]:
    """Разделы снимка хода Личности из владельцев: собеседник (``speaker_block``), провайдеры, музыка
    (``MusicStateMemory.section``) — данные, не правила. Один сборщик для ROS-хоста ``dialog_node`` и сухого стенда
    (``scripts/dialog/dry_marathon.py``). ``noted`` — ``(person_ref, speaker_memory)``, взятые на начале хода
: раздел показывается, только если собеседник снимка тот же (сменился — чужого не показываем)."""
    person, block = noted
    again = bool(person) and person == memory.profiled_person(snap.speaker)
    sections = {"speaker": speaker_block(snap.speaker), "providers": list(providers), "music_state": music.section()}
    return {**sections, "speaker_memory": block} if again and block and snap.speaker_memory_visible else sections


def recent_results(past: Sequence[Any], own: Sequence[Any], owner: Optional[str]) -> List[Mapping[str, Any]]:
    """Раздел ``recent_actions`` снимка хода: исходы действий прошлых ходов окна (``past``), затем исходы самого хода
    (``own``: ``TurnLog.results_of``) с меткой ``knowledge.THIS_TURN_FIELD``. Свои исходы нужны остатку фразы после
    ясного стопа: окно исключает ход, что спрашивает модель, и стоп музыки, исполненный кодом ДО её вызова в этом же
    ходе, иначе в снимке не было бы (n709 28.10: «сделаю потише» по музыке, которую код только что остановил).
    Исход тула памяти другого владельца памяти не идёт (``memory.foreign_result``)."""
    def mine(entry: Any) -> bool:
        return not memory.foreign_result(entry.content, entry.owner, owner)

    return [*(dict(e.content) for e in past if e.role == TOOL and mine(e)),
            *({**e.content, kn.THIS_TURN_FIELD: True} for e in own if mine(e))]


def _follow_as_user(data: str) -> Sequence[Any]:
    return ({"role": "user", "content": data},)


@dataclass(frozen=True)
class Answer:
    """Ответ LLM-порта: команда после разбора, проверки и повтора по нарушениям; провайдер; сколько вызовов LLM ушло
    (с повтором); токены промпта; ``follow(data)`` — продолжение запроса данными ``query`` (форму знает транспорт)."""

    result: Result
    provider: str = ""
    calls: int = 1
    tokens: int = 0
    follow: Callable[[str], Sequence[Any]] = _follow_as_user


class Ports(Protocol):
    """Транспорт хода (реализует ROS-хост). Необязательный ``provider() -> str`` — провайдер LLM, к которому идёт
    вызов сейчас (у цепочки — ``answered_by``): его имя называет фраза потолка (В31); без него — без имени.
    ``ask`` при отказе провайдера (цепочка исчерпана, транспорт оборвал вызов) бросает ``deadline.ProviderFailed`` —
    ход закрывается сразу, не ждёт потолка; прочие исключения — ошибка кода, ход падает громко."""

    def ask(self, messages: Sequence[Any], tools: Sequence[Any], timeout_s: float) -> Awaitable[Answer]: ...

    def execute(self, actions: Sequence[ToolCall], snapshot: SessionSnapshot,
                turn_id: str) -> Awaitable[List[ActionResult]]: ...

    def say(self, turn_id: str, epoch: int, text: str, voice: Optional[str] = None,
            emotion: Optional[str] = None, boundary: str = "none") -> str:
        """Реплика владельцу речи; ``boundary="sentence"`` - отмена («хватит») режет её на конце предложения (счёт,
        #4207). Порт без ``boundary`` зовётся прежним вызовом (:func:`send_speech`)."""
        ...

    def stage(self, turn_id: str, epoch: int, stage: str, status: str, reason: str = "",
              cls: Optional[str] = None, llm_calls: int = 0, provider: str = "", source: str = "",
              expression: Optional[Expression] = None) -> Optional[bool]:
        """Событие стадии и рефлекс. ``expression`` (необязательный) — экспрессия команды на итоге ``done``
        (:func:`done_expression`): красит рефлекс. Порт без этого параметра (шлем оператора — лица у него нет)
        зовётся прежним вызовом (:func:`finish_stage`); ``False`` в ответ — лицо порт не показал (пульт чата)."""
        ...

    def cancel_speech(self, epoch: int, reason: str, boundary: str = "as_requested", speech_id: str = "") -> None:
        """Отмена речи эпохи хода; ``speech_id`` - ровно этой реплики (ход его не называет: счёт правится сегментами
        плана, :func:`count_edit`; параметр остаётся у порта для хостов)."""
        ...

    def stop_perform(self, how: str, keep_backing: bool = False) -> bool:
        """Выступление: ``halt`` — сразу, ``stop`` — дочитать предложение. ``True`` — играющая музыка — его бит
        (её снимает само выступление, общий стоп музыки не нужен). ``keep_backing`` (необязательный: «а
        музыку оставь») — бит выступления доигрывает сам; порт без этого параметра зовётся прежним вызовом
        (:func:`stop_performance`)."""
        ...

    def answer_perform(self, yes: bool) -> bool:
        """Ответ «да/нет» на вопрос выступления о замене играющей музыки; ``True`` — выступление ждало ответа."""
        ...

    def intent(self, turn_id: str, epoch: int, kind: str) -> None: ...

    def perform(self, turn_id: str, epoch: int, perf: Performance, edit: bool) -> Optional[Mapping[str, Any]]:
        """Выступление — его владельцу (хост ``PerformBlock``: сегменты на тактах, подложка, паузы по сетке строк);
        исход владельца (``pending``/``done``/``rejected``). ``None`` — владельца выступлений у агента нет
        (оператор): сегменты звучат репликами хода. У чата выступление исполняет робот (пульт)."""
        ...


@dataclass
class _Turn:
    turn_id: str
    epoch: int
    text: str
    source: str
    deadline: TurnDeadline
    llm_calls: int = 0
    provider: str = ""
    tokens: int = 0
    stage: str = "addressed"
    status: str = "finished"
    reason: str = ""
    pickup: bool = False
    heard: Tuple[Tuple[str, str], ...] = ()  # подхват бэклога: (кто сказал, фраза) по порядку
    recent: Tuple[Mapping[str, Any], ...] = ()  # фоновая фраза того же собеседника для снимка
    background: Tuple[Mapping[str, Any], ...] = ()  # фоновые фразы всех с последнего ответа робота (В23)
    background_summary: Mapping[str, Any] = field(default_factory=dict)  # сводка голосов фона кодом (#4212)
    said: List[str] = field(default_factory=list)
    queried: Tuple[ActionResult, ...] = ()  # исходы выполненного в этом ходе query (для страховки от молчания)
    replacing: bool = False  # ход заказал новую музыку, пока играла прежняя (#4313): фразы ожидания - по этому факту
    waiting: str = "llm"  # чего ждёт ход: ответа LLM или события владельца (класс действия) — фразы В31
    waiting_tool: str = ""  # тул первого ждущего действия: у разворота к людям своя фраза ожидания, не «Еду.» класса
    promising: bool = False  # ход ждёт окно старта поездки: «Еду к точке …» скажет исход, не промежуточная фраза (#5632)
    trip_voiced: bool = False  # речь модели сказана планом поездки: обещание кода «Еду к точке …» не звучит (#5789)
    retried: int = 0  # повторы модели за ответ не тот (``VIOLATION_SILENT_ANSWER``, ``…_REMOTE_OWED``)
    pushed: int = 0  # повторы за словами на последней итерации (``SPEECH_PUSHES_MAX``)
    expression: Optional[Expression] = None  # экспрессия исполненной команды — красит рефлекс ``done``
    command: str = ""  # запасной разбор Tier-1 (:func:`tier1_of`): слова после вейка (``Addressed.command``, n811)
    forward_meter: bool = False  # точная команда из исходного текста (Addressed.forward_meter)
    acted: Tuple[ToolCall, ...] = ()  # исполненные в ходе вызовы (не ``query``): повтор не исполняется
    sad: bool = False  # прозвучала грустная фраза (провал, отказ): лицо итога без лица команды - грусть
    utterance_id: str = ""  # фраза STT хода (``Addressed.utterance_id``): по ней - её SpeakerResult
    #: Гипотезы STT фразы хода (``Addressed.hypotheses``, #4017 C2): переспрос стопа при расхождении.
    hypotheses_alternatives: Tuple[str, ...] = ()
    music_stopped: bool = False  # ход уже выключил музыку (стоп-тул ``done``): второй стоп не «ничего не играет»
    stop_said: bool = False  # Tier-1 уже сказал о стопе музыки (:func:`music_stop_phrase`): второй стоп хода молчит
    unvoiced: Tuple[ActionResult, ...] = ()  # исходы действий хода, о которых код ещё не сказал (Tier-1 стоп молчит)
    seen: Tuple[Mapping[str, Any], ...] = ()  # ``recent_actions`` снимка хода: данные, что модель видела до хода
    read: Tuple[ToolCall, ...] = ()  # исполненные в ходе вызовы ``query``: повтор не исполняется (:func:`unreread`)
    called: Tuple[str, ...] = ()  # тулы, вызванные в ходе: ``faces`` переносится на следующий ход (#4505)
    owed_tools: Tuple[str, ...] = ()  # тулы, принятые к исполнению
    acted_tools: Tuple[str, ...] = ()  # тулы с событием action: принятый тул без события — не успех
    #: Подхват: собеседник хода по правам — автор фразы (``pickup_parties.pickup_speaker``); ``None`` — сессии.
    speaker: Optional[SpeakerRef] = None
    pickup_view: Mapping[str, Any] = field(default_factory=dict)  # раздел ``backlog_pickup``: кто и что сказал
    #: Таблица вейков личности (``SessionSnapshot.wake_words``, профиль продукта): ей снимают вейк с реплики хода.
    wake_words: Optional[Tuple[str, ...]] = None
    #: Продолжение задания оператора (``knowledge.TASK_SOURCE``): номер продолжения, у самого задания - 0
    #: (:func:`continue_task`).
    task_round: int = 0
    #: Номер задания оператора (``TurnEngine.task_gen`` на его начало, :func:`mark_task`); у продолжения - как у
    #: задания; не задание - 0.
    task_gen: int = 0
    #: Слова задания оператора с уточнениями (:func:`mark_task`); у продолжения - как у задания; не задание - ``""``.
    #: По ним ход задания выбирает срез тулов (:func:`slice_text`).
    task_text: str = ""
    #: Слова среза хода, что кончился вопросом модели, - у хода-ответа (:func:`mark_reply`, :func:`slice_text`).
    asked_text: str = ""
    #: Продолжение просьбы человека (``knowledge.REQUEST_SOURCE``, :func:`continue_request`): номер продолжения, у
    #: самой просьбы - 0.
    request_round: int = 0
    #: Ход - ответ на приветствие при встрече (``address.GREETING_REPLY``): имя, которым робот только что назвал
    #: человека, узнав его по лицу (кадр ``GreetingReply``); иначе ``""``. Раздел ``speaker`` хода и страж чужих имён
    #: его принимают (:func:`greeting_sections`, :func:`foreign_keys`).
    greeted: str = ""
    #: Сколько по цели маршрута сделано в этом ходе (``Command.goal_done``, наибольшее за итерации хода;
    #: rob_box_project#6270): вереница с целью прибавляет его к своему счёту (:func:`count_goal`).
    goal_done: int = 0
    #: Пометка кода о цели идущей вереницы (:func:`goal_note`) - в конце реплики хода в запросе (:func:`user_text`).
    goal_note: str = ""
    #: Ход «куда ещё» цели маршрута (``knowledge.GOAL_SOURCE``, :func:`more_goal`): вереница, чью цель он продолжает,
    #: - его вереница берёт её цель, счёт и места (:func:`goal_run`); у остальных ходов - ``None``.
    goal_from: Optional["ChainRun"] = field(default=None, repr=False, compare=False)


def picked_heard(addressed: Addressed) -> Tuple[Tuple[str, str], ...]:
    """Подхваченные фразы бэклога ``(кто, фраза)``: автор — метка самой фразы (``Backlog.label``), не собеседник
    хода."""
    return tuple((phrase_label(p.get("speaker") or {}), str(p.get("text") or "")) for p in addressed.picked)


def pickup_parts(addressed: Addressed, snap: SessionSnapshot, warm: Sequence[str] = ()
                 ) -> Tuple[Optional[SpeakerRef], SessionSnapshot, Mapping[str, Any]]:
    """Подхват (решение Шифу 05.11, ``pickup_parties``): собеседник хода по правам (автор фразы, а не короткий вейк),
    снимок хода с ним и раздел ``backlog_pickup`` — авторы фраз (метки :func:`picked_heard`), инициатор (собеседник
    сессии ``snap``) и чья память у хода (``memory.memory_owner`` снимка хода); ``warm`` — прогретые голоса без имени
    (``voice_warmth``): автор не узнан — просьба назваться (``pickup_parties.ask_intro``). Не подхват —
    ``(None, snap, {})``."""
    speaker = pickup_parties.pickup_speaker(addressed, snap.speaker)
    own = pickup_parties.own_snapshot(snap, speaker)
    owner = speaker if speaker is not None and memory.memory_owner(own) else None
    authors = [who for who, _ in picked_heard(addressed)]
    intro = pickup_parties.ask_intro(addressed.picked, snap.speaker, speaker, warm)
    return speaker, own, pickup_parties.pickup_section(addressed.picked, authors, snap.speaker, owner, intro)


def recent_section(addressed: Addressed) -> Tuple[Mapping[str, Any], ...]:
    """Раздел ``recent_unaddressed`` адресованного хода: метка фразы бэклога + ``who`` — автор той же схемой, что
    тег ``kn.SPEAKER_TAG`` подхвата (:func:`phrase_label`)."""
    return tuple({**p, "who": phrase_label(p.get("speaker") or {})} for p in addressed.recent)


def background_section(addressed: Addressed) -> Tuple[Mapping[str, Any], ...]:
    """Раздел ``background_since_reply``: кто (:func:`phrase_label` и ``speaker_id`` — профиль голоса или ``unknown``,
    два безымянных голоса так различимы), что, сколько секунд назад — и только это."""
    return tuple({"who": phrase_label(p.get("speaker") or {}), "speaker_id": p.get("speaker_id"),
                  "text": p.get("text", ""), "age_s": p.get("age_s")} for p in addressed.background)


def user_text(turn: "_Turn") -> str:
    """Реплика человека в запросе хода: подхват — фразы с тегом авторства, иначе — текст хода; у ответа на
    остановке маршрута (``knowledge.STOP_REPLY_SOURCE``) перед словами человека — пометка кода
    ``knowledge.STOP_REPLY_NOTE``; пока идёт вереница с целью - в конце пометка цели (``_Turn.goal_note``,
    rob_box_project#6270)."""
    return f"{_user_words(turn)}{turn.goal_note}"


def _user_words(turn: "_Turn") -> str:
    """Реплика хода без пометки цели (:func:`user_text`)."""
    if turn.source == kn.STOP_REPLY_SOURCE:
        return kn.STOP_REPLY_NOTE.format(text=turn.text)
    if not turn.heard:
        return turn.text
    return "\n".join(kn.SPEAKER_TAG.format(who=who, text=text) for who, text in turn.heard)


def log_pickup(log: Any, addressed: Addressed, turn: "_Turn") -> None:
    """Голое «робот»: строка подхвата — сколько фраз, чьи, в каком ходе (``n=0`` — бэклог пуст или фразы старше
    окна, ход — только рефлекс)."""
    if addressed.pickup or addressed.source in WORDLESS:
        speakers = ",".join(who for who, _ in turn.heard) or "-"
        log.info(f"{PICKUP_MARK} n={len(turn.heard)} speakers={speakers} turn={turn.turn_id}")


def log_stt_fixes(log: Any, addressed: Addressed, turn: "_Turn") -> None:
    """Реплика починена по таблице искажений STT (``heard.repair``): строка «что было → что стало» — корпус
    искажений и живая проверка; ход идёт уже по починенному тексту."""
    if addressed.stt_fixes:
        log.info(f"{HEARD_MARK} {'; '.join(addressed.stt_fixes)} turn={turn.turn_id}")


def tier1_for(text: str, snapshot: SessionSnapshot, voices: Voices = ()) -> Optional[Tier1Command]:
    """Команда Tier-1 реплики, если она доступна агенту сессии (``AgentSpec.grammar``): «замолчи» в чате — не
    тишина Личности (решение О2), а слова для LLM телеграм-агента."""
    command = match(text, snapshot, voices)
    return command if command is not None and allows_tier1(agent_spec(snapshot.agent), command.kind) else None


def tier1_of(text: str, after_wake: str, snapshot: SessionSnapshot,
             voices: Voices = ()) -> Tuple[Optional[Tier1Command], str]:
    """Tier-1 хода и текст, по которому он сработал (его же читает политика перебивания ``interrupt_for``).

    Первым — фраза целиком (``text``): команда до вейка остаётся рефлексом («Стоп, Робот, пожалуйста» — ``stop_all``;
    «Сделай музыку, Робот, потише» — громкость музыки, а не голоса). Слова после вейка (``after_wake``,
    ``Addressed.command``) — только запасной разбор, когда целое не Tier-1 или стоп в нём спорный, а после вейка —
    ясная команда: эхо речи робота, склеенное микрофоном перед вейком (n811 27.10: «четыре недели робот хватит читать
    а музыку оставь» — целое спорное, после вейка ясный ``stop_speech``)."""
    whole = tier1_for(text, snapshot, voices)
    if after_wake and (whole is None or whole.disputed):
        command = tier1_for(after_wake, snapshot, voices)
        if command is not None and not command.disputed:
            return command, after_wake
    return whole, text


def tier1_actions(command: Tier1Command, snapshot: SessionSnapshot) -> Tuple[ToolCall, ...]:
    """Действия Tier-1 владельцам: громкость — тул канала, голос — ``set_voice`` (обычный голос снимает и режим тона:
    ``knowledge.VOICE_DEFAULT_RESETS``), «говори нормально» — сброс скорости и тона (``set_speed``/``set_pitch``
    ``normal``), шаг голоса — ``set_speed``/``set_pitch`` шагом, очередь показа — ``play_animation``
    на каждую сцену по порядку реплики (та же дорога исполнения, что у вызовов модели; окно LLM видит исход),
    стоп всего — музыка, если играет (:func:`~rob_box_dialog.interrupt.stops_music`); стоп речи (``stop_speech``) и
    оговорка «музыку оставь» музыку не трогают."""
    if command.kind == "volume":
        tool = kn.VOLUME_CHANNELS[command.args["channel"]].tool
        return (ToolCall(tool, {"action": command.args["action"]}),) if tool else ()
    if command.kind == "set_voice":
        voice = command.args["voice"]
        resets = kn.VOICE_DEFAULT_RESETS if voice == kn.VOICE_DEFAULT_ARG else ()
        # голос другого провайдера (второй круг грамматики, #5492) несёт провайдера: тул сменит и его
        args = {"voice": voice, **({"provider": command.args["provider"]} if command.args.get("provider") else {})}
        return (ToolCall("set_voice", args),) + _resets(resets)
    if command.kind == kn.PROSODY_NORMAL_KIND:
        return _resets(kn.PROSODY_RESET_TOOLS)
    if command.kind == kn.VOICE_STEP_KIND:
        return tuple(ToolCall(tool, {"action": action}) for tool, action in command.args["steps"])
    if command.kind == kn.MOVE_DIRECTION_TOOL:
        return (ToolCall(command.kind, command.args),)
    if command.kind == kn.SHOW_QUEUE_KIND:  # сцены по порядку реплики, время - по умолчанию показа
        return tuple(ToolCall(kn.SHOW_TOOL, {"animation": name}) for name in command.args["scenes"])
    return stop_music_calls(snapshot) if stops_music(command) else ()


def _resets(tools: Sequence[str]) -> Tuple[ToolCall, ...]:
    return tuple(ToolCall(tool, {"action": kn.PROSODY_NORMAL_ARG}) for tool in tools)


def stop_performance(ports: Any, how: str, keep_backing: bool = False) -> bool:
    """Перебивание выступления через ``Ports.stop_perform``. ``keep_backing`` («а музыку оставь») уходит в
    порт, только если его ``stop_perform`` объявил такой параметр: реализации порта без него (чат, оператор —
    выступлений у них нет) зовутся прежним вызовом, их не ломает новый вид стопа."""
    stop = getattr(ports, "stop_perform")
    if keep_backing and _accepts(stop, "keep_backing"):
        return bool(stop(how, keep_backing=True))
    return bool(stop(how))


def answer_performance(engine: "TurnEngine", command: Tier1Command, snap: SessionSnapshot) -> None:
    """Ответ на вопрос выступления — его владельцу; кадр и ``pending_ask`` снимаются вместе."""
    if command.kind != "answer" or snap.top("PerformAsk") is None:
        return
    yes = command.args.get("value") == "yes"
    taken = engine._ports.answer_perform(yes)
    engine.session.pop_scene("PerformAsk")
    engine.session.set_pending_ask(None)
    engine._log.info(f"{LOG_MARK} answer {'да' if yes else 'нет'} → выступление: {taken}")


def _accepts(fn: Callable[..., Any], name: str) -> bool:
    try:
        return name in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


def voices_passed(pickup: bool, snapshot: SessionSnapshot) -> bool:
    """«Промолчать» модели на адресованную реплику озвучивает код (Шифу 22.10); из бэклога и в тишине — молчание."""
    return not pickup and snapshot.top("Silence") is None


def silence_insisted(result: Result) -> Result:
    """Модель и после повтора моста с нарушением ``VIOLATION_PASSED_ADDRESSED`` «молчит» на адресованную
    реплику — исход хода ``passed``: код мычит фразой ``PASSED_ADDRESSED_PHRASE``, ход ``finished/passed`` (решение
    Шифу 22.10), как и до формы хода; не «не понял» невалидной команды. Это только ГОЛЫЙ ``passed``: рядом с речью или
    действиями поле ``passed`` на адресованной реплике отбрасывает валидатор (``command._drop_closed_passed``) - ответ исполняется и звучит, сюда такая команда не доходит и мычанием не теряется."""
    if isinstance(result, Invalid) and result.reason == kn.VIOLATION_PASSED_ADDRESSED:
        return Command(passed=kn.PASSED_INSISTED)
    return result


def may_pass(turn: "_Turn") -> bool:
    """Ходу можно честно промолчать (``passed``): подхват бэклога и ходы на остановке маршрута
    (``knowledge.STOP_SOURCES``, rob_box_project#5756 шаг 2) - поручение себе «глянь, там ли …; если там - скажи»: в
    кабинете никого - говорить некому; и фраза без вейка в окне ответа остановки: люди в кабинете говорят и между
    собой. Ход продолжения задания оператора (``knowledge.TASK_SOURCE``): задание выполнено - сказать нечего. Ход
    «куда ещё» цели маршрута (``knowledge.GOAL_SOURCE``): больше ехать некуда. Ход продолжения просьбы
    (``knowledge.REQUEST_SOURCE``): просьба выполнена. На реплику с обращением молчать нельзя."""
    return turn.pickup or turn.source in (*kn.STOP_SOURCES, kn.TASK_SOURCE, kn.GOAL_SOURCE, kn.REQUEST_SOURCE)


def command_form(turn: "_Turn", snapshot: SessionSnapshot, voices: Voices = (), sing: str = "",
                 waypoints: Optional[Tuple[str, ...]] = None, people: Optional[Tuple[str, ...]] = None,
                 goal_open: bool = False) -> Form:
    """Форма команды хода (ADR-0148 п.2): ``passed`` — только при подхвате бэклога и в ходе остановки маршрута
    (:func:`may_pass`; адресованную реплику
    молчанием не закрыть: схема его не содержит, валидатор моста шлёт нарушение); голос реплики — только когда человек
    в этой реплике просил о голосе (``tools_view.voice_asked``: группа голоса или названный голос реестра ``voices`` —
    ``(id, название, *алиасы)``, как у Tier-1; id, название и каждый алиас - отдельные имена: слово ищется целиком
    по каждому, а не по склейке); ``sing`` — путь пения, решённый кодом до модели (:func:`sing_route`);
    живое пение при играющей музыке (``SessionSnapshot.music_playing``) — поверх неё (``Form.sing_over``, n810);
    «химер» в реплике живого пения — семья ``chimera`` (``knowledge.chimera_named``, #5074);
    «скажи» / «сыграй химерой» без маршрута пения — та же семья, действие из глагола (#5025);
    подложка сказки, анекдота и стиха — только когда человек в этой реплике назвал музыку
    (``tools_view.music_asked``); песня и рэп ставят её по смыслу (``knowledge.PERFORM_BACKING_BY_KIND``).
    ``library`` — реплика просит найти в библиотеке (``tools_view.library_asked``): ``memory_save`` в этом ходе
    закрыт. ``needs_speech`` — реплика просит говорить (``tools_view.speech_asked``): одну мигалку ход не принимает;
    не у ходов ``knowledge.SPEECH_FREE_SOURCES``: в ходе остановки «скажи» в поручении - условие («если там -
    скажи»), в ходе продолжения просьбы «расскажи» просьбы уже сказано на остановках. ``on_route`` — ход
    на остановке маршрута (по приезде или ответ человеку там): слова о приезде в нём правда
    (``knowledge.STOP_TRUE_CLAIMS``).
    ``abilities`` — реплика спрашивает, что робот умеет (``tools_view.abilities_asked``, #5538): рассказ об умениях
    гарды обещаний не судят. ``trip_offer`` — ход может предложить поездку вне среза (:func:`trips_offered`, #6159).
    ``waypoints`` — имена точек активной карты (:func:`known_waypoints`): поездка к точке не из них - нарушение.
    ``people`` — имена и клички знакомых лиц (:func:`known_people`): поиск человека не по ним - нарушение.
    ``goal`` — цель маршрута (rob_box_project#6270): не в ходе на остановке; ``goal_done`` — сделанное по цели:
    только пока идёт вереница с целью (``goal_open``, :func:`goal_running`).
    Имена — только голосов звучащего провайдера (``grammar.own_voices``): голос реплики модель берёт из его каталога, а
    имя голоса другого провайдера («Антон» — и голос Яндекса, и человек) форму не открывает."""
    names = tuple(name for entry in own_voices(voices) for name in entry if name)
    return Form(
        passed=may_pass(turn),
        voice=voice_asked(snapshot, turn.text, names),
        sing=sing,
        sing_over=bool(sing) and snapshot.music_playing,
        backing=music_asked(turn.text),
        library=library_asked(turn.text),
        needs_speech=speech_asked(turn.text) and turn.source not in kn.SPEECH_FREE_SOURCES,
        on_route=turn.source in kn.STOP_SOURCES,
        abilities=abilities_asked(turn.text),
        text=turn.text,
        trip_offer=trips_offered(turn, snapshot),
        waypoints=waypoints,
        people=people,
        goal=turn.source not in kn.STOP_SOURCES,
        goal_done=goal_open,
    )


def known_waypoints(ports: Any) -> Optional[Tuple[str, ...]]:
    """Имена точек активной карты по необязательному порту ``waypoints`` (хост - тема ``/navigation/waypoints``,
    rob_box_project#6159) для ``Form.waypoints``. ``None`` - реестр неизвестен (порта нет, тема молчит, карты нет):
    точки поездок не сверяются, ответит тул."""
    return _registry(ports, "waypoints")


def known_people(ports: Any) -> Optional[Tuple[str, ...]]:
    """Имена и клички знакомых лиц по необязательному порту ``people`` (хост - тема ``/perception/people/names``,
    rob_box_project#6159) для ``Form.people``. ``None`` - не знаем: имена поиска не сверяются, ответит тул."""
    return _registry(ports, "people")


def _registry(ports: Any, port: str) -> Optional[Tuple[str, ...]]:
    ask = getattr(ports, port, None)
    names = ask() if callable(ask) else None
    return tuple(names) if names else None


def trips_offered(turn: "_Turn", snapshot: SessionSnapshot) -> bool:
    """Может ли ход предложить поездку, которой человек не просил глаголом (``Form.trip_offer``, rob_box_project#6159):
    реплика Личности (её слышат динамики - спросить вслух есть кому), не ход на остановке маршрута (дальше везёт
    маршрут, ``stop_slice``) и не подхват бэклога (фразу говорили не роботу) - кроме подхвата сразу после вопроса
    модели (``_Turn.asked_text``, :func:`mark_reply`): в бэклоге тогда ответ роботу. Стенд HIL 18.12.2026 07:15Z: «из
    санузла тянет - разберись и доложи начальнику» → «Как зовут начальника?» → «Пётр Сергеевич» без вейка ушёл в
    бэклог, «робот» его поднял; план модели «санузел, осмотр, доклад» отбит (``tool_not_available``: поездки в срезе
    нет, а предложения в подхвате не было), модель сказала словами «собираюсь доехать и проверить» - и на «да,
    езжай» доклад из плана пропал."""
    answers = not turn.pickup or bool(turn.asked_text)
    return snapshot.agent == kn.AGENTS[0] and answers and turn.source not in kn.STOP_SOURCES


#: Путь пения хода от хоста: ``(реплика, прошлые реплики человека в окне, играет ли музыка) -> id кандидата``
#: (``live:song``, ``generate:robot_song:V6``; «» — не пение). Строит ``rob_box_music.source.choose_sing``; не пение, а
#: правка играющей музыки — ``edit:<вид>+…`` (``rob_box_music.track_edit.edit_route``, ``knowledge.EDIT_ROUTE``).
#: Хост с параметром ``voiced`` получает и то, назван ли в реплике голос реестра (``tools_view.voice_named``: «спой
#: голосом Алисы» — только живое).
SingRouter = Callable[..., str]
#: Голос фразы от хоста: ``(utterance_id, сколько ждать, с) -> SpeakerResult этой фразы`` (словарь
#: ``rob_box_core.speaker_wire``) или ``None`` - не пришёл за это время. Хост ``dialog_node`` - реестр биометрии по id
#: фразы (``UtteranceSpeakerRegistry.resolve``).
PhraseVoice = Callable[[str, float], Awaitable[Optional[Mapping[str, Any]]]]


async def no_phrase_voice(_utterance_id: str, _wait_s: float) -> Optional[Mapping[str, Any]]:
    """Хост без биометрии фраз: голоса фразы нет - на «ты меня узнал?» код честно «не уверен»."""
    return None


async def sing_route(engine: "TurnEngine", turn: "_Turn", snap: SessionSnapshot) -> str:
    """Путь пения до основной модели (решение Шифу 27.10): решает хост (маркеры слов, чойсер с контекстом), ход
    сужает по нему форму команды. У чата Telegram тот же хост, что у Личности (решение Шифу 28.10: «спой» из
    чата — по контексту, как голосом), музыка в его снимке — музыка робота. Хоста пути пения нет (оператор, тесты) или
    подхват бэклога — «»: форма не меняется.
    Чойсер может спросить модель (Jev/LLM при неясном разрыве) — вызов в пуле, петля хода не стоит. Исключение хоста
    ход не роняет (N5): строка WARNING и ход без формы пения, как без хоста."""
    import asyncio  # noqa: PLC0415 — asyncio тянет socket: импорт пакета чистый (test_purity)

    if engine._sing is None or turn.pickup:
        return ""
    recent = tuple(str(e.content) for e in engine.log.window(exclude=turn.turn_id) if e.role == USER)
    names = tuple(name for entry in own_voices(engine._voices()) for name in entry if name)
    route = functools.partial(engine._sing, turn.text, recent, snap.music_playing)
    if _accepts(engine._sing, "voiced"):  # голос реестра назван — путь только живой
        route = functools.partial(route, voiced=voice_named(turn.text, names))
    try:
        return await asyncio.get_running_loop().run_in_executor(None, route)
    except Exception as exc:  # noqa: BLE001 — путь пения не держит ход: без него модель решает как раньше
        engine._log.warning(f"{LOG_MARK} путь пения не решён ({type(exc).__name__}: {exc}) — ход без формы пения "
                            f"turn={turn.turn_id}")
        return ""


def form_tools(tools: Sequence[Any], form: Form, agent: str, owners: Optional[Sequence[str]] = None) -> Tuple[Any, ...]:
    """Тулы хода в форме: закрытые формой (путь пения, библиотечная просьба) убраны, тул, который путь пения требует
    (``generate_music``), добавлен, если его срезала обрезка по ``TOOLS_VISIBLE_MAX`` (а агенту он доступен при
    владельцах продукта ``owners``)."""
    kept = [t for t in tools if t.name not in form.closed_tools()]
    sing = form.sing_form
    need = sing.needs_tool if sing is not None else ""
    if need and need not in {t.name for t in kept} and need in tools_for(agent_spec(agent), owners):
        kept.append(get_tool(need))
    return tuple(kept)


def speaks_aloud(snapshot: SessionSnapshot) -> bool:
    """Кто ждёт слов от хода: агент говорит в динамики (Личность, не шлем оператора и не чат) и не
    тишина.
    Подхват бэклога - тоже: он бывает только по голому «робот», человек обратился к роботу (живое 28.10 17:55 и n301:
    «Робот.» → подхват → ответ одним лицом, тишина)."""
    return agent_spec(snapshot.agent).sink == Sink.SPEAKERS and snapshot.top("Silence") is None


#: Голосовые выходы агентов: реплика звучит динамиками (Личность) или в шлеме оператора (ТАРС). Текстовый канал (чат
#: Telegram, ``sink=None``) сюда не входит: его молчание после чтения ловит :func:`read_owed`.
VOICE_SINKS = (Sink.SPEAKERS, Sink.HEADSET)


def answers_by_voice(snapshot: SessionSnapshot) -> bool:
    """Агент отвечает голосом (динамики или шлем) и не тишина: голый ответ лицом такому агенту - молчание.

    Шлем - с rob_box_project#5917: сеанс владельца 16.12.2026 12:20-12:23Z, на «у на экране ничего нет», «тарс»,
    «давай добавим спецэффекты» ТАРС отвечал одной анимацией лица робота - пять ходов без слов (``no_speech``), в шлеме
    тишина. Лицо робота оператор в шлеме может и не видеть."""
    return agent_spec(snapshot.agent).sink in VOICE_SINKS and snapshot.top("Silence") is None


def words_owed(snapshot: SessionSnapshot, text: str, cmd: Command, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Команда модели не слышна, а человек ждёт слов: :func:`answers_by_voice` (Личность, в том числе при подхвате
    бэклога, и оператор в шлеме), и сама команда без слов (``tools_view.needs_words``: голая анимация, которую словами
    не просили). ``wake_words`` - таблица вейков хода: ей снимают вейк перед разбором просьбы о тишине (#5105)."""
    return answers_by_voice(snapshot) and needs_words(text, cmd, wake_words)


def read_owed(snapshot: SessionSnapshot, turn: "_Turn", cmd: Command) -> bool:
    """Ход прочитал данные (``_Turn.queried``), а ответ - одно лицо без слов, и лица человек не просил (#4295, класс
    К2 #4157; живой 03.11: ТАРС на «статус контейнеров» прочитал ``container_status`` и показал ``thinking`` - в Telegram
    ничего). Слов после чтения ждут от КАЖДОГО агента: у Личности это :func:`words_owed` (динамики), у оператора (шлем,
    чат) ``speaks_aloud`` ложно - без этого ход закрывался молча. Решает код по структуре хода и реплике человека
    (``tools_view.needs_words``), а не по тексту ответа."""
    return (bool(turn.queried) and not speaks_aloud(snapshot)
            and needs_words(turn.text, cmd, turn.wake_words))


def sound_owed(snapshot: SessionSnapshot, turn: "_Turn", cmd: Command) -> bool:
    """Ход прочитал данные (``_Turn.queried``), человек спросил (``words.asks_question``), а ответ - одни звуки без
    слов (М11 n109, #4236: «какие звуки ты умеешь издавать?» → ``get_sound_info`` → ``play_sound robot_happy``; робот
    пискнул и не ответил). Успех звука молчит (``knowledge.SILENT_DONE_TOOLS``), так что вопрос остаётся без ответа.
    Звук на ПРОСЬБУ («включи какой-нибудь звук») - законный ответ без слов: здесь ``asks_question`` ложно. Слов ждут
    там же, где :func:`words_owed` (:func:`speaks_aloud`); лицо по просьбе (``tools_view.show_asked``) - не трогаем.
    Решает код по структуре команды и реплике человека, а не по тексту ответа модели (ADR-0148)."""
    asked = asks_question(turn.text, turn.wake_words)
    if not turn.queried or not speaks_aloud(snapshot) or show_asked(turn.text, turn.wake_words) or not asked:
        return False
    if cmd.speech or cmd.ask is not None or cmd.perform is not None or cmd.passed:
        return False
    return bool(cmd.actions) and all(a.tool in kn.SILENT_DONE_TOOLS for a in cmd.actions)


def catalog_owed(snapshot: SessionSnapshot, turn: "_Turn", cmd: Command) -> str:
    """Нарушение ``Catalog.violation`` (``knowledge.CATALOGS``) или «»: человек спросил о каталоге, который знает только
    тул робота (``tools_view.catalogs_asked``: «какие звуки ты умеешь?», «какими голосами ты умеешь говорить?»), агенту
    тул каталога доступен, а ответ - без его данных: в ходе тул не читали и в команде его нет (М11 n109, 01:12:19:
    «Умею подтверждать… глючить…» - звуки по памяти; М12 n401, 05:22:14: «надёжный мужчина… русоволосый друг детства»
    - голоса по памяти). Встречный вопрос, перформанс и пропуск хода - не ответ о каталоге. Ход задания оператора
    (``knowledge.TASK_SOURCES``) - не вопрос человека: в длинном задании слово о звуках и «сколько» стоят врозь
    (стенд 16.12.2026 15:31:19Z, роль «кот Бегемот»: «Звук: короткий «ха-ха» на удачной шутке» и «Веди счёт: сколько
    лиц» - код вернул модели «каталог звуков без данных», после повтора выкинул анимации и чтение точек и сказал
    «Звуков у меня 53…»; роль не началась). Решает код по реплике человека и структуре команды, не по тексту ответа
    (ADR-0148)."""
    if cmd.ask is not None or cmd.perform is not None or cmd.passed or turn.source in kn.TASK_SOURCES:
        return ""
    available = tools_for(agent_spec(snapshot.agent), snapshot.owners)
    for key in catalogs_asked(turn.text):
        catalog = kn.CATALOGS[key]
        read = any(r.tool == catalog.tool for r in turn.queried) or any(a.tool == catalog.tool for a in cmd.actions)
        if catalog.tool in available and not read:
            return catalog.violation
    return ""


def done_expression(turn: "_Turn", snapshot: SessionSnapshot) -> Optional[Expression]:
    """Экспрессия команды для рефлекса итога (ADR-0148: решает код): лицо команды красит ``done``. ``None`` —
    рефлекс как есть: ход не ``done`` или отменён (перебивание, ``stale_epoch``), в кадре ``Silence`` (лицо там —
    заклеенный рот), у команды нечего показать: ни сцены (``expression.shows``), ни очереди пачки за ней
    (``Shown.then``: пачка ``[talking, happy]`` - первой сцене нечего показать без речи, ``done`` - обычный
    рефлекс, а очередь всё равно идёт в свой срок, а не теряется вместе с первой сценой). Нейтраль показа (``idle``) -
    сцена: лицо покоя на своё время (``expression.shown_scene``), а не рефлекс ``happy``.

    Лица команды нет, а в ходе прозвучала грустная фраза (``_Turn.sad``: провал действия, отказ чтения памяти «Не узнаю
    твой голос…», «не понял») - итог грустный (:data:`SAD_FACE`), а не рефлекс ``happy`` (§5.5.1: радостно о
    провале не бывает)."""
    if turn.stage != "done" or turn.status == "cancelled" or snapshot.top("Silence") is not None:
        return None
    face = turn.expression
    queue = face.then if isinstance(face, Shown) else ()
    if face is not None and (shows(face.emotion, face.gesture, face.face) or queue):
        return face
    return SAD_FACE if turn.sad else None


@dataclass(frozen=True)
class Shown(Expression):
    """Лицо итога после исполненных ``play_animation``: сцена первого вызова (``emotion``), её сцена лица
    LLM и время ``duration_s`` (``expression.show_seconds``); ``then`` - сцены остальных вызовов той же команды, по
    очереди после неё, каждая своё время (``expression.queued``): пачка не перезаписывает друг друга. Не команда
    модели: схема команды - поля :class:`~rob_box_dialog.command.Expression`."""

    then: Tuple[Expression, ...] = ()


#: Лицо итога после грустной фразы кода, когда лица команды нет: эмоция фразы, время рефлекса ``done``.
SAD_FACE = Expression(emotion="sad")


def _asked_seconds(duration: Any, face: Optional[face_scene.FaceScene]) -> Any:
    """Заказанное время сцены: ``duration`` вызова (или ``expression.duration_s``), иначе ``duration_s`` её сцены лица,
    иначе не задано (``None``) — тогда ``expression.show_seconds`` берёт время по умолчанию."""
    if duration is not None:
        return duration
    return face.duration_s if face is not None else None


def shown_face(expression: Optional[Expression], data: Mapping[str, Any]) -> Optional[Expression]:
    """Сцена одного исполненного ``play_animation`` (ADR-0150 PR-3b: тул лицо не трогает, показывает
    диалог). ``animation`` (тул уже свёл его к имени сцены лица) - сцена вместо эмоции и жеста команды (жест
    ``face_node`` показал бы поверх сцены) со своей сценой лица LLM (:class:`Shown`). Только ``face`` - сцена лица
    поверх экспрессии команды. Время - ``duration`` вызова, иначе ``duration_s`` его сцены лица, по правилу показа
    ``expression.show_seconds`` (не меньше ``FACE_SHOW_MIN_S``; сцена лица гаснет вместе со сценой). Ни того ни
    другого - экспрессия команды как есть."""
    animation, duration, raw = (data.get(key) for key in kn.SHOW_FIELDS)
    face = face_scene.validate(raw)[0] if raw is not None else None
    if not animation and face is None:
        return expression
    seconds = show_seconds(_asked_seconds(duration, face))
    face = replace(face, duration_s=seconds) if face is not None else None
    if animation:  # нейтраль - лицо покоя на своё время, а не рефлекс done
        return Shown(emotion=shown_scene(str(animation)), face=face, duration_s=seconds)
    return replace(expression or Expression(), face=face, duration_s=seconds)


def _in_order(scenes: Sequence[Expression]) -> Expression:
    """Сцены исполненных ``play_animation`` по порядку вызовов: первая - лицо итога, остальные - его очередь
    (``Shown.then``), а не перезапись последней."""
    first = scenes[0]
    return Shown(**{f.name: getattr(first, f.name) for f in fields(Expression)}, then=tuple(scenes[1:]))


def held_expression(expression: Optional[Expression], text: str,
                    wake_words: Optional[Sequence[str]] = None) -> Optional[Expression]:
    """Лицо команды без ``play_animation``: время - заказанное моделью (``expression.duration_s``) или, когда
    человек просил показать лицо (``tools_view.show_asked``: «покажи, как тебе грустно», «покажи молча, что ты
    задумался»), по правилу показа ``expression.show_seconds`` (не меньше ``FACE_SHOW_MIN_S``, а не 3 с рефлекса
    ``done``); сцена лица - то же время. Обычный ответ (показ не просили, время не задано) - время рефлекса, как
    было. ``wake_words`` - таблица вейков хода: ей снимают вейк перед разбором просьбы о тишине (#5105)."""
    if expression is None or not shows(expression.emotion, expression.gesture, expression.face):
        return expression
    if expression.duration_s is None and not show_asked(text, wake_words):
        return expression
    seconds = show_seconds(_asked_seconds(expression.duration_s, expression.face))
    face = replace(expression.face, duration_s=seconds) if expression.face is not None else None
    return replace(expression, face=face, duration_s=seconds)


def _scenes_of(face: Optional[Expression]) -> List[Expression]:
    """Сцены исполненных ``play_animation``, которые уже стоят в лице хода (:class:`Shown`: первая и очередь за ней),
    по порядку вызовов; иное лицо или его нет - пусто."""
    if not isinstance(face, Shown):
        return []
    return [replace(face, then=()), *face.then]


def command_face(expression: Optional[Expression], results: Sequence[ActionResult], text: str = "",
                 earlier: Optional[Expression] = None,
                 wake_words: Optional[Sequence[str]] = None) -> Optional[Expression]:
    """Экспрессия исполненной команды для итога хода; исполненные ``play_animation`` красят итог своими
    сценами по очереди (:func:`shown_face`: «покажи, как тебе грустно» → ``sad``, а не рефлекс ``happy``;
    пачка — первая сцена на итоге, остальные в ``Shown.then``), иначе лицо команды со временем показа
    (:func:`held_expression`, ``text`` — реплика человека). Провал действия её не показывает (``None`` — рефлекс как
    есть): «радостно» о провале не бывает, как и в ``expression.merge``. Вопрос тула («Удалить «X»?») её тоже
    не показывает: это фраза кода, настроение модели её не красит. Одно правило для исполненной команды
    (``TurnEngine._speak``) и для действий, исполненных после нарушения (:func:`_close_invalid`).

    ``earlier`` - лицо хода после прошлых итераций (``turn.expression``): сцены ``play_animation``, исполненные в них,
    остаются на итоге, а сцены этой итерации встают очередью за ними (n905: ``[play_animation victory,
    get_current_time]`` → данные модели → речь; вторая итерация красила итог только своим результатом и затирала
    ``victory``, на лице оставался рефлекс ``done`` на 3 с). Та же сцена, повторённая моделью на следующей итерации
    (``[play_animation sad, list]`` до потолка итераций), в очередь второй раз не встаёт."""
    if any(failed(r) or asks(r) for r in results):
        return None
    shown = [shown_face(expression, r.data) for r in results if r.tool == kn.SHOW_TOOL and r.status == "done"]
    kept, fresh = _scenes_of(earlier), [s for s in shown if s is not None and s is not expression]
    scenes = kept + _without_repeat(kept, fresh)
    return _in_order(scenes) if scenes else held_expression(expression, text, wake_words)


def _scene_key(scene: Expression) -> Tuple[Any, ...]:
    """Сцена как значение: поля команды ``Expression`` без очереди ``then`` и без вида (``Shown`` или нет)."""
    return tuple(getattr(scene, f.name) for f in fields(Expression))


def _without_repeat(kept: Sequence[Expression], fresh: Sequence[Expression]) -> List[Expression]:
    """Сцены этой итерации без повтора того, что уже стоит на итоге: самое длинное начало ``fresh``, совпадающее с хвостом
    ``kept``, отбрасывается. Модель, которая зовёт одно и то же на каждой итерации (``[play_animation sad, list]`` до
    потолка итераций), и одну сцену, и список из двух-трёх сцен, не множит показ (сравнивалась
    только ``fresh[0]`` с ``kept[-1]``, и список ``[victory, sad]`` встал бы второй раз целиком). Сцены в одной команде
    («покажи победу два раза») не схлопываются: сравниваются итерации, а не соседи внутри ``fresh``."""
    have, new = [_scene_key(s) for s in kept], [_scene_key(s) for s in fresh]
    for size in range(min(len(have), len(new)), 0, -1):
        if have[-size:] == new[:size]:
            return list(fresh[size:])
    return list(fresh)


def note_owed(turn: "_Turn", runnable: Sequence[ToolCall]) -> None:
    """Тулы, которые ход принял к исполнению: без события ``action`` отметка успеха врёт."""
    turn.owed_tools += tuple(a.tool for a in runnable)


def turn_kept(status: str, owed_tools: Sequence[str], acted: Sequence[str], speech_owed: bool = False,
              started: Sequence[str] = ()) -> str:
    """Отметка хода из факта исполнения (ADR-0148), не из текста обещания модели.

    Успех (``finished`` / ``done``) врёт, если принятый к исполнению тул не дал события ``action``. Провал, отмена
    и таймаут не переписываются. Речь в динамики: ``speech_owed`` без ``SpeechEvent started`` — тоже не успех,
    но агрегат хода это не ставит сам. Старт речи приходит после закрытия хода."""
    if status not in ("finished", "done"):
        return status
    missing = [tool for tool in owed_tools if tool not in acted]
    if missing or (speech_owed and not started):
        return UNKEPT
    return status


def finish_stage(ports: Any, turn: "_Turn", snapshot: SessionSnapshot) -> Optional[Expression]:
    """Итог хода в ``Ports.stage``. Экспрессия команды (:func:`done_expression`) уходит, только если порт объявил
    ``expression``: лицо есть у Личности и у пульта чата (лицо робота), а шлем оператора зовётся прежним вызовом
    (как ``stop_performance``). Возвращает лицо, которое порт показал (``None`` - рефлекс как есть, порт лица не
    принимает или ответил ``False``: чат без пульта, лицо - настроение текста в чат): ход записывает его в окно
    (``TurnLog.faced``), и запись «показано» не опережает показ."""
    face = done_expression(turn, snapshot)
    shown = face if face is not None and _accepts(ports.stage, "expression") else None
    extra = {"expression": shown} if shown is not None else {}
    took = ports.stage(turn.turn_id, turn.epoch, turn.stage, turn.status, turn.reason, llm_calls=turn.llm_calls,
                       provider=turn.provider, **extra)
    return None if took is False else shown


def prosody_phrase(results: Sequence[ActionResult]) -> str:
    """Фраза «говори нормально» из РЕЗУЛЬТАТОВ ``set_speed``/``set_pitch`` (ADR-0148): оба сброса удались -
    одна фраза; хоть один нет - фразы исходов тулов (``respond.join``): что встало на норму и что не вышло
    (провайдер без регулировки - ``local.rejected.*_unsupported``). Результатов нет (ход отброшен) - молчание."""
    if results and all(r.status == "done" for r in results):
        return phrases.text(kn.PROSODY_NORMAL_PHRASE)
    return outcome_phrase(results) or ""


def show_queue_phrase(results: Sequence[ActionResult]) -> Optional[str]:
    """Фраза очереди показа: все сцены приняты - слов нет, ответ - лицо (прямая просьба показать, решение Шифу
    26.10; речь рисовала бы рот поверх первой сцены). Хоть одна не принята - фраза исхода по РЕЗУЛЬТАТУ тула
    (``respond.join``), а не молчание."""
    if all(r.status == "done" for r in results):
        return None
    return outcome_phrase(results) or phrases.text("local.rejected")


def tier1_face(command: Tier1Command, results: Sequence[ActionResult], text: str) -> Optional[Expression]:
    """Лицо итога хода Tier-1: у очереди показа - сцены исполненных ``play_animation`` по порядку реплики
    (:func:`command_face`: первая на итоге ``done``, остальные - ``Shown.then``, каждая своё время
    ``expression.show_seconds``); провал - рефлекс как есть. У остальных видов лица команды нет."""
    return command_face(None, results, text) if command.kind == kn.SHOW_QUEUE_KIND else None


def repeat_phrase(last_spoken: str) -> str:
    """«Повтори» (ADR-0148: решает код): последняя озвученная реплика робота дословно; робот в этой сессии ещё
    ничего не сказал - честная фраза кода, а не тишина и не выдумка модели."""
    return last_spoken or phrases.text(kn.REPEAT_NOTHING_PHRASE)


def voice_phrase(results: Sequence[ActionResult]) -> Optional[str]:
    """Фраза смены голоса Tier-1 (``set_voice``): ОДНА реплика по результатам тулов команды (ADR-0148), тул голоса
    сам не говорит. Обычный голос (``set_voice`` default) снимает и режим тона: голос применён (или уже обычный) и тон
    правда менялся — «Говорю своим обычным голосом.» целиком (``knowledge.VOICE_DEFAULT_PHRASE``): «Я и так говорю…»
    было бы неправдой, а отдельное «Тон голоса обычный.» — второй репликой об одном. Ось уже на норме (причина
    ``VOICE_STEP_AT_LIMIT``) молчит; не вышло что-то — фразы исходов (``outcome_phrase``), и сброс тона, и голос."""
    own = [r for r in results if r.reason != kn.VOICE_STEP_AT_LIMIT]
    lifted = any(r.tool in kn.VOICE_DEFAULT_RESETS and r.status == "done" for r in own)
    voice_ok = any(r.tool == "set_voice" and r.status == "done" for r in own)
    if lifted and voice_ok:
        return phrases.text(kn.VOICE_DEFAULT_PHRASE)
    return outcome_phrase(own)


def music_stop_phrase(command: Tier1Command, results: Sequence[ActionResult],
                      pick: Callable[[str], str]) -> Optional[str]:
    """Фраза Tier-1 стопа музыки (решение Шифу 05.11: «всегда что-то говорить, разные вариации»; М12 n511/n712 -
    «глуши музыку» молчало). Вариант выбирает код без повтора подряд (``pick``), исход - по факту: тул стопа отказал -
    его фраза (``music.stop_fail``); музыку погасили (``was_playing`` не ``False`` или погасил раньше в ходе) -
    :data:`~rob_box_dialog.knowledge.MUSIC_STOP_SAID`; играть было нечему - ``MUSIC_STOP_QUIET`` («И так тихо»), но у
    ``stop_all`` без тулов музыки (стоп одной речи, выступление погасил хост) слов нет: о музыке его не просили."""
    own = [r for r in results if r.cls != _QUERY]
    if any(r.status != "done" for r in own):
        return outcome_phrase(own)
    if not own and command.kind != kn.MUSIC_OFF_KIND:
        return None
    played = any(r.data.get("was_playing") is not False or r.data.get(kn.STOPPED_EARLIER_FIELD) for r in own)
    return pick(kn.MUSIC_STOP_SAID if played else kn.MUSIC_STOP_QUIET)


def note_stop_said(turn: "_Turn", command: Tier1Command) -> None:
    """Tier-1 сказал фразу о погашенной музыке (:func:`music_stop_phrase`): стоп модели в том же ходе её не повторит
    (:func:`unsaid_stops`), заглушка по данным рядом не нужна (:func:`data_close`)."""
    if stops_music(command) and turn.music_stopped:
        turn.stop_said = True


def unsaid_notes(turn: "_Turn", results: Sequence[ActionResult]) -> Sequence[ActionResult]:
    """Исходы без записной книжки маршрута в ходах на остановке (``knowledge.STOP_SOURCES``): тулы памяти там пишут и
    читают записи самого робота (:func:`notes_side`), это не разговор с людьми - фразы кода о них не звучат, и слова
    модели рядом с записью не подменяются фразой записи (``fact_dictation.saved``). Стенд HIL 19.12.2026 03:48Z и
    03:55Z: робот вслух прочёл свою запись «Запомнил: На кафедре Борис Аркадьевич отказался покупать газету у кота
    Бегемота.» - модель вызвала ``memory_save`` без речи, и успех записи сказал код."""
    if turn.source not in kn.STOP_SOURCES:
        return results
    return [result for result in results if result.tool not in kn.PERSON_SCOPED_TOOLS]


def unsaid_stops(turn: "_Turn", results: Sequence[ActionResult]) -> Sequence[ActionResult]:
    """Исходы без стопа музыки, о котором ход уже сказал (``_Turn.stop_said``): «хватит, диджей выключай» - Tier-1
    сказал «Выключил музыку», а стоп модели в том же ходе (``STOPPED_EARLIER_FIELD``) второй раз этого не говорит."""
    if not turn.stop_said:
        return results
    return [r for r in results if not (r.status == "done" and r.data.get(kn.STOPPED_EARLIER_FIELD))]


def tier1_phrase(command: Tier1Command, results: Sequence[ActionResult],
                 pick: Callable[[str], str] = lambda key: "", last_spoken: str = "") -> Optional[str]:
    """Фраза Tier-1: громкость — по исходу тула; сброс скорости и тона — по исходам тулов (:func:`prosody_phrase`);
    шаг голоса — по исходам тулов («Говорю ниже.», ось на границе — «Ниже уже некуда…», отказ — его фраза);
    новая сессия — вариант из каталога; очередь показа — лицом, слова только о провале (:func:`show_queue_phrase`);
    «повтори» — ``last_spoken`` дословно (последняя озвученная реплика робота, ``TurnLog.last_spoken``), а
    повторять нечего — фраза кода ``REPEAT_NOTHING_PHRASE``; стоп музыки — вариант кода по исходу
    (:func:`music_stop_phrase`), стоп одной речи и тишина молчат; смена голоса — одна фраза кода по результатам тулов
    (:func:`voice_phrase`), тул голоса не говорит."""
    if command.kind == kn.REPEAT_KIND:
        return repeat_phrase(last_spoken)
    if command.kind in kn.ALONE_PHRASES:  # «наедине» вкл/выкл (#5972): фраза кода
        return phrases.text(kn.ALONE_PHRASES[command.kind])
    if command.kind == "new_session":
        return pick(kn.NEW_SESSION_PHRASE)
    if command.kind == kn.PROSODY_NORMAL_KIND:
        return prosody_phrase(results)
    if command.kind == kn.SHOW_QUEUE_KIND:
        return show_queue_phrase(results)
    if stops_music(command):  # «выключи музыку», «хватит» под музыкой, стоп без вейка (решение Шифу 05.11)
        return music_stop_phrase(command, results, pick)
    if command.kind in (kn.VOICE_STEP_KIND, kn.MOVE_DIRECTION_TOOL):
        return outcome_phrase(results)
    if command.kind == "set_voice":
        return voice_phrase(results)
    if command.kind != "volume":
        return None
    prefix = "music" if command.args["channel"] == "music" else "voice"
    ok = bool(results) and all(r.status == "done" for r in results)
    return phrases.text(f"{prefix}.volume.{command.args['action']}" if ok else f"{prefix}.volume_fail")


def hold_silence(engine: "TurnEngine", turn: "_Turn") -> bool:
    """Тишина (кадр ``Silence``): после Tier-1 ход не идёт к LLM и ничего не говорит (решение Шифу 23.10: робот
    молчит, снимает только «Робот, говори»; вейк тишину не снимает). Реплика уже в журнале хода (``TurnLog.begin``), здесь
    - строка лога с причиной, метка «рот заклеен» в окне LLM после реплики (``TurnLog.mark``: без неё реплика
    висит без ответа) и итог хода ``silenced``/``finished``: не провал и не «не понял»."""
    if engine.session.snapshot.top("Silence") is None:
        return False
    engine.log.mark(turn.turn_id, kn.WINDOW_MUTED_MARK)
    engine._log.info(f"{LOG_MARK} {kn.SILENCED_TURN_REASON}: LLM не зовётся, речи нет text={turn.text[:80]!r} "
                     f"turn={turn.turn_id}")
    turn.stage, turn.status, turn.reason = kn.SILENCED_TURN_STAGE, "finished", kn.SILENCED_TURN_REASON
    return True


async def answer_recognized(engine: "TurnEngine", turn: "_Turn", snap: SessionSnapshot) -> bool:
    """«Ты меня узнал?» (решение Шифу 26.10): ответ строит код (``speaker_adapter.recognition_reply``), LLM не
    зовётся - модель не выдумает «узнал» спорному голосу и «голос не запомнил» узнанному. Голос - ЭТОЙ фразы:
    её SpeakerResult по ``utterance_id`` от хоста, не дольше ``RECOGNIZED_VOICE_WAIT_S`` (биометрия и STT не
    упорядочены); не пришёл - «не уверен», а не собеседник прошлой фразы, иначе опоздавшая биометрия дала бы новому
    голосу чужое имя. Собеседник снимка нужен только короткой фразе без оценки (``inconclusive``). Только у
    агента с голосом (``PERSON_AGENTS``) и не в подхвате бэклога: там вопрос мог задать не тот, кто сказал «робот».
    Реплика - не этот вопрос - ``False``, ход идёт модели."""
    if turn.pickup or snap.agent not in kn.PERSON_AGENTS or not asks_recognized(turn.text):
        return False
    result = await engine._phrase_voice(turn.utterance_id, kn.RECOGNIZED_VOICE_WAIT_S)
    state, said = recognition_reply(result, snap.speaker, now=engine.session.now())
    turn.stage, turn.reason = "done", f"{kn.RECOGNIZED_TURN_REASON}:{state}"
    voice = "нет за окно" if result is None else "есть"
    engine._log.info(f"{LOG_MARK} узнал? {state}: ответ кодом по голосу фразы utterance={turn.utterance_id or '-'} "
                     f"({voice}), LLM не зовётся turn={turn.turn_id}")
    engine._say(turn, said)
    return True


def answer_listen_only(engine: "TurnEngine", turn: "_Turn") -> bool:
    """Голое «робот» подхватило из бэклога просьбу слушать и не встревать (марафон-2 n301: «ты просто слушай и не
    влезай»; ``words.asks_to_listen``): подхват адресован, молчать нельзя, но и отвечать по существу не о чем - код
    говорит короткое ``LISTEN_ONLY_PHRASE`` («Слушаю»), LLM не зовётся. Другой подхват или не подхват - ``False``."""
    if not turn.pickup or not asks_to_listen(turn.text):
        return False
    turn.stage, turn.reason = "done", kn.LISTEN_ONLY_PHRASE
    engine._log.info(f"{LOG_MARK} подхват бэклога - просьба слушать {turn.text[:80]!r} → «слушаю» кодом, LLM не "
                     f"зовётся turn={turn.turn_id}")
    engine._say(turn, phrases.text(kn.LISTEN_ONLY_PHRASE))
    return True


def wordless(engine: "TurnEngine", turn: "_Turn") -> bool:
    """Ход без слов человека — модели нечего отвечать, ход кончается без LLM. Голое «робот» — рефлекс (лицо, кольцо);
    голое «робот» в окне ответа на приветствие (``GREETING_WAKE``, #4509) — ещё и «Слушаю.» кодом: человека позвал
    робот, молча закрытый ход оставлял его без ответа. ``False`` — у хода есть текст, он идёт дальше."""
    if turn.source == GREETING_WAKE:
        turn.stage, turn.reason = "done", kn.LISTEN_ONLY_PHRASE
        engine._log.info(f"{LOG_MARK} голое «робот» в окне ответа на приветствие → «слушаю» кодом, LLM не зовётся "
                         f"turn={turn.turn_id}")
        engine._say(turn, phrases.text(kn.LISTEN_ONLY_PHRASE))
        return True
    return turn.source in WORDLESS or not turn.text


def sing_label(form: Form) -> str:
    """Путь пения для строки лога формы: id пути хода; у пустого пути с формой — её семья («семья:beatbox»,
    «семья:chimera»: по строке видно, что ход сужен, хотя хост пути не дал, rob_box_project#5492); иначе «-»."""
    if form.sing:
        return form.sing
    family = kn.sing_family(form.sing, form.sing_over, form.text)
    return f"семья:{family}" if family else "-"


async def understand(engine: "TurnEngine", turn: "_Turn", snap: SessionSnapshot) -> None:
    """Ход к LLM (``TurnEngine._understand``), если его не проглотила тишина (:func:`hold_silence`) и на него не ответил
    код (:func:`answer_listen_only`, :func:`answer_recognized`), — в форме команды хода (:func:`command_form`):
    схема и валидатор моста видят её на время вызовов LLM этого хода."""
    if hold_silence(engine, turn) or answer_listen_only(engine, turn) or await answer_recognized(engine, turn, snap):
        return
    form = command_form(turn, snap, engine._voices(), await sing_route(engine, turn, snap),
                        known_waypoints(engine._ports), known_people(engine._ports), goal_running(engine))
    over = " поверх играющего" if form.sing_over else ""
    kinds = "" if form.backing else " подложка=песня,рэп"  # сказка, анекдот, стих - без бита, музыку не просили
    tools = list(form.closed_tools()) or "-"
    speech = " речь=нужна" if form.needs_speech else ""
    abilities = " умения=вопрос" if form.abilities else ""  # рассказ об умениях гарды обещаний не судят (#5538)
    engine._log.info(
        f"{LOG_MARK} форма команды: закрыты={list(form.closed()) or '-'} пение={sing_label(form)}{over}"
        f"{kinds} тулы={tools}{speech}{abilities}{registry_label(form)} turn={turn.turn_id}"
    )
    with turn_form(form):
        await engine._understand(turn, snap)


def registry_label(form: Form) -> str:
    """Сколько точек карты и имён знакомых знает ход (``Form.waypoints``, ``Form.people``, rob_box_project#6159) - для
    строки лога формы: по ней видно, дошли ли темы реестров до хоста; «?» - не знает (тема молчит, пусто)."""
    return f" точки={_count(form.waypoints)} имена={_count(form.people)}"


def _count(names: Optional[Tuple[str, ...]]) -> str:
    return "?" if names is None else str(len(names))


async def read_memory_condition(engine: "TurnEngine", turn: "_Turn", snap: SessionSnapshot,
                                messages: List[Any]) -> bool:
    """Условие «учти, что знаешь про меня»: факты подтверждённого собеседника — в первый запрос LLM."""
    if not asks_own_memory_condition(turn.text) or not memory.memory_owner(snap):
        return False
    results = await engine._execute(turn, (ToolCall("memory_context", {"query": turn.text}),), snap)
    if engine._stale(turn, "memory_condition"):
        return True
    more = query_more(engine, turn, results)
    if more is not None:
        messages.extend(_follow_as_user(more))
    return False


async def act_on_result(engine: "TurnEngine", turn: "_Turn", result: Any, snap: SessionSnapshot,
                        last: bool) -> Optional[str]:
    result = unasked_by_words(engine, turn, result, snap)
    if isinstance(result, Command) and result.unasked:
        return await offer_trip(engine, turn, result, snap, last)
    if isinstance(result, Command):
        return await engine._act(turn, result, snap, last=last)
    return await _close_invalid(engine, turn, result, snap, last=last)


def proposed_trips(turn: "_Turn", offered: Sequence[Any], snap: SessionSnapshot) -> Sequence[Any]:
    """Поездка без глагола движения - предложением (rob_box_project#6159, шаг 2). Стенд HIL 17.12.2026 21:15Z: на «из
    санузла сигаретами тянет - разберись и доложи начальнику» тулов поездки в срезе не было, и модель не пробовала ехать
    - сразу «доложила» начальнику выдуманный запах. В ход, что может предложить поездку (:func:`trips_offered`), без
    тулов движения в срезе (:func:`_driving_in`: поиск начальника по словам доклада не в счёт) код ставит
    ``knowledge.TRIP_OFFER_TOOL`` в конец среза, если есть место: группы, что назвали слова («спой про енота» - музыка),
    он не вытесняет. Позвала - команда идёт вопросом «Поехать: …?»
    (:func:`unasked_by_words`, :func:`offer_trip`)."""
    names = [tool.name for tool in offered]
    if not offered or not trips_offered(turn, snap) or _driving_in(names, slice_text(turn)):
        return offered
    if kn.TRIP_OFFER_TOOL not in tools_for(agent_spec(snap.agent), snap.owners):
        return offered
    return tuple(get_tool(name) for name in (names + [kn.TRIP_OFFER_TOOL])[:kn.TOOLS_VISIBLE_MAX])


def _driving_in(names: Sequence[str], text: str) -> bool:
    """Есть ли в срезе тул движения, что открыли слова езды или поиска (тогда поездка предложением не нужна). Поиск
    знакомого по словам доклада (``tools_view.report_named``: «разберись и доложи начальнику», стенд HIL 17.12.2026) -
    не он: до начальника доведёт поиск, а до санузла - только поездка к точке."""
    moving = set(names) & set(kn.MOTION_TOOLS)
    if report_named(text) and not find_named(text):
        moving.discard(kn.FIND_TOOL)
    return bool(moving)


def unasked_by_words(engine: "TurnEngine", turn: "_Turn", result: Any, snap: SessionSnapshot) -> Any:
    """Поездки к цели в команде хода, которых слова человека не открыли (``tools_view.asked_trip_tools``: глагол
    движения открывает все, «найди …» - поиск знакомого), - пометка ``Command.unasked``: ход их предложит вопросом, а не
    исполнит. Касается хода, что может предлагать поездку (:func:`trips_offered`); остальное - как есть."""
    if not isinstance(result, Command) or not trips_offered(turn, snap):
        return result
    asked = asked_trip_tools(slice_text(turn), bool(trips_in_flight(engine._ports)))
    trips = tuple(dict.fromkeys(call.tool for call in result.actions if call.tool in kn.TRIP_ASK_TOOLS
                                and call.tool not in asked and call.tool not in result.unasked))
    return replace(result, unasked=result.unasked + trips) if trips else result


async def offer_trip(engine: "TurnEngine", turn: "_Turn", cmd: Command, snap: SessionSnapshot,
                     last: bool) -> Optional[str]:
    """Поездка, которой человек не просил глаголом (``Command.unasked``, rob_box_project#6159; слово владельца
    17.12.2026: «лучше в таком случае он переспросит и ждёт подтверждения»): команда не исполняется, код спрашивает
    «Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду.» и кладёт кадр предложения (``trip_ask.offer``);
    «да» исполнит её целиком (:func:`answer_trip`). Слова модели не звучат: план прозвучит после «да». Задание
    оператора (``knowledge.TASK_SOURCES``) едет без вопроса: подтверждать вслух некому, слово оператора и есть
    согласие."""
    if turn.source in kn.TASK_SOURCES:
        engine._log.info(f"{LOG_MARK} {TRIP_ASK_MARK} задание оператора - еду без вопроса: {trip_ask.describe(cmd)} "
                         f"turn={turn.turn_id}")
        return await engine._act(turn, replace(cmd, unasked=()), snap, last=last)
    turn.stage, turn.reason = "done", TRIP_ASKED
    speech_id = engine._say(turn, trip_ask.question(cmd))
    if speech_id is not None:
        trip_ask.offer(engine.session, cmd, speech_id, slice_text(turn))
    engine._log.info(f"{LOG_MARK} {TRIP_ASK_MARK} предложено: {trip_ask.describe(cmd)} вне среза={list(cmd.unasked)} "
                     f"окно={'да' if speech_id else 'нет'} turn={turn.turn_id}")
    return None


def outcome_phrase(results: Sequence[ActionResult]) -> Optional[str]:
    """Фраза кода об исходе действий хода (``respond.join``): без ``query`` (его данные уходят модели). Голос тоже
    здесь: тулы ``set_voice``/``set_tts_provider`` молчат, фраза — по их результату (``knowledge.VOICE_DONE``). Срок
    класса, на котором владелец ещё не сказал исход, — «ещё собираю», не отказ (:func:`respond.still_working`). Слота
    нет в данных события — общая фраза ``local.*``."""
    own = [r for r in results if r.cls != _QUERY]
    try:
        said = join(own)
    except KeyError:
        lost = [r for r in own if r.status in _FAILED]
        return phrases.text(f"local.{lost[0].status}") if lost else None
    return said.text if said is not None else None


def _spoken_outcome(cmd: Command, results: Sequence[ActionResult], agent: str,
                    performing: bool = False, text: str = "") -> Optional[str]:
    """Фраза кода об исходе хода; речь модели рядом с тихими действиями (в чат телеграма она не звучит) молчит об их
    простом успехе (``respond.audible``), а при идущем выступлении (``performing``) молчит общий успех запуска
    музыки — только у агента, чьи фразы звучат в динамиках поверх выступления: чату о запуске музыки на роботе
    код говорит всегда (пульт). Успех диктовки — исключение: фраза из факта результата, слова модели о нём не
    звучат (:func:`fact_dictation.saved`, #5166). Исходов ``query`` здесь нет: пока итерации есть, они уходят модели
    (:func:`query_more`, там же отказ чтения памяти), на последней ``query`` не исполняется (:func:`_runnable`)."""
    speaks = bool(cmd.speech) and agent != kn.TEXT_CHANNEL_AGENT
    over_performance = performing and agent_spec(agent).sink == Sink.SPEAKERS
    heard = audible(results, speaks, over_performance) if results else ()
    told = fact_dictation.saved(text, results, cmd.speech)
    if told is not None and told not in heard:
        heard = (*heard, told)
    if heard:
        return outcome_phrase(heard)
    # утверждение «запомнил» без тула, и сказать без него нечего: фраза кода, не слова модели (#5128). Остальное речи
    # звучит без утверждения (#5864, :func:`_without_unkept_claim`). Диктовка сюда не попадает — хук хода уже положил
    # тул, и её успех сказал код выше.
    if fact_dictation.unkept_claim(cmd.speech, cmd.actions) and not fact_dictation.kept_speech(cmd.speech):
        return phrases.text(kn.DONE_CLAIM_PHRASE)
    return None


def _content_lines(cmd: Command, agent: str = kn.AGENTS[0], segments: bool = True, text: str = "",
                   results: Sequence[ActionResult] = ()) -> List[Tuple[str, str]]:
    """Что звучит из слов модели: реплика или вопрос — только без действий (§4.1), выступление — всегда. У агента с
    текстовым каналом (телеграм, §9.2) реплика при действиях — текст в чат, он не звучит, и правило §4.1 не нужно.
    ``segments=False`` — выступление взял его владелец (``Ports.perform``): сегменты звучат там, не репликами.
    Успех записи и речь о записи, что не вышла (:func:`fact_dictation.drop_speech`) — слова модели не звучат (#5166,
    #5215, #5221); речь, утверждающая запись без ``memory_save``, звучит без этих предложений (#5128, #5864)."""
    lines: List[Tuple[str, str]] = []
    said = cmd.speech or (cmd.ask.text if cmd.ask is not None else None)
    if fact_dictation.drop_speech(text, cmd.speech, results):
        said = None
    elif fact_dictation.unkept_claim(cmd.speech, cmd.actions):
        said = _without_unkept_claim(cmd.speech)
    if said and (not loud_actions(cmd) or agent == kn.TEXT_CHANNEL_AGENT):
        lines.append((said, cmd.voice or ""))
    elif said:
        _LOG.info(f"{LOG_MARK} речь при действиях не звучит (§4.1): {said[:120]!r}")
    if cmd.perform is not None and segments:
        voices = cmd.perform.voice_per_segment or ("",) * len(cmd.perform.segments)
        lines.extend(zip(cmd.perform.segments, voices))
    return lines


def _without_unkept_claim(speech: Optional[str]) -> Optional[str]:
    """Речь без предложений, утверждающих запись без ``memory_save`` (:func:`fact_dictation.kept_speech`), и строка
    журнала о вырезанном: раньше речь пропадала молча, и разбор живого хода видел только фразу кода (#5864)."""
    kept = fact_dictation.kept_speech(speech)
    _LOG.warning(f"{LOG_MARK} речь утверждает запись без memory_save (#5128): звучит {kept[:120]!r} "
                 f"вместо {str(speech or '')[:200]!r}")
    return kept or None


def hand_perform(ports: Ports, turn_id: str, epoch: int, cmd: Command, log: Any = _LOG) -> Tuple[bool, str]:
    """Выступление команды — его владельцу (``Ports.perform``: такты, подложка, паузы по сетке строк). Раньше v2 читал
    сегменты рэпа репликами хода — без бита и без пауз. ``(взял ли владелец, фраза кода об отказе или "")``; не взял
    (выступления нет, у агента нет владельца) — сегменты звучат репликами хода. Фраза отказа — по его причине
    (``perform.rejected.<причина>``: пульт чата при ``operator_hold``), причины без ключа — «Не вышло.»."""
    if cmd.perform is None:
        return False, ""
    outcome = ports.perform(turn_id, epoch, cmd.perform, cmd.edit_pending)
    if outcome is None:
        return False, ""
    log.info(f"{LOG_MARK} выступление {'правка' if cmd.edit_pending else 'старт'} kind={cmd.perform.kind} "
             f"backing={cmd.perform.backing or '-'} segments={len(cmd.perform.segments)} → {dict(outcome)} "
             f"turn={turn_id}")
    if outcome.get("status") != "rejected" or outcome.get("phrased"):  # отказ уже озвучило выступление — одна фраза
        return True, ""
    reason = outcome.get("reason")
    key = phrases.first_key(f"{kn.PERFORM_REJECTED_PHRASE}.{reason}" if reason else None, "local.rejected")
    return True, phrases.text(str(key))


def given_song(engine: "TurnEngine", turn: "_Turn", cmd: Command) -> Command:
    """Песня или рэп со словами, которые дал человек («спой песню с этими словами: …», rob_box_project#6327): сегменты
    - его строки по куплетам (``given_words.sung_as_given``), не текст модели; строка лога - сколько строк человека и
    сколько сегментов было у модели."""
    sung, counts = sung_as_given(cmd, turn.text)
    if counts is not None:
        engine._log.info(f"{LOG_MARK} слова песни - человека: строк {counts[0]}, куплетов {len(sung.perform.segments)} "
                         f"(у модели было сегментов {counts[1]}) turn={turn.turn_id}")
    return sung


def asked_voice(cmd: Command) -> Command:
    """Голос, которым человек просил выступить («спой голосом Алисы», решение Шифу 28.10): поле ``voice``
    команды форма хода открывает только по просьбе о голосе в этой реплике (``Form.voice``), валидатор сверяет его с
    каталогом звучащего провайдера — им звучат все сегменты выступления этой команды, один раз, без ``set_voice``
    (голос робота не меняется). Голоса ролей сказки уже решил код (``voice_per_segment``) — их это не трогает."""
    perf = cmd.perform
    if perf is None or not cmd.voice or perf.voice_per_segment:
        return cmd
    return replace(cmd, perform=replace(perf, voice_per_segment=(cmd.voice,) * len(perf.segments)))


def over_ordered_music(cmd: Command, results: Sequence[ActionResult]) -> Command:
    """Выступление рядом с музыкой, которую запустила та же команда (решение Шифу 28.10: «агитируй толпу под
    Калинку-Малинку» → ``request_music`` пьесы + выступление): заказанное и есть подложка — ``backing=none``, поверх
    него, без второго бита и без вопроса «выключить и зачитать?» (``knowledge.PERFORM_OVER_TOOLS``). Решает код по
    исходам команды: музыка не пошла (отказ, таймаут) — подложка как просила модель; правка идущего — не трогается."""
    perf = cmd.perform
    if perf is None or cmd.edit_pending or perf.backing == "none":
        return cmd
    if not any(r.tool in kn.PERFORM_OVER_TOOLS and r.status in ("done", "pending") for r in results):
        return cmd
    _LOG.info(f"{LOG_MARK} выступление поверх музыки этой команды: backing {perf.backing or '-'} → none")
    return replace(cmd, perform=replace(perf, backing="none"))


def note_perform_start(log: TurnLog, turn_id: str, cmd: Command, taken: bool) -> None:
    """Владелец взял выступление (``taken``): в окне LLM просьба закрыта записью о старте, дальше её обновляет конец
    выступления (``TurnLog.performance_ended``). Сегменты звучат у владельца мимо реплик хода - без записи
    просьба висела бы неотвеченной и исполнялась заново на чужую реплику."""
    if taken and cmd.perform is not None:
        log.performed(turn_id, cmd.perform.kind, PERFORM_STARTED)


def _runnable(actions: Sequence[ToolCall], last: bool) -> Tuple[ToolCall, ...]:
    """Действия к исполнению: на последней итерации ``query`` уже не исполняется (данные некому вернуть). Класс -
    вызова (``knowledge.call_class``): ``music_library`` list/search/info - ``query``."""
    return tuple(a for a in actions if not last or kn.call_class(a.tool, a.args) != _QUERY)


def action_data(call: ToolCall, result: ActionResult) -> Dict[str, Any]:
    """Данные события хода ``action``: тул, статус, причина, класс; у тулов встречи (``knowledge.MEETING_TOOLS``) с
    именем - ещё ``label``, имя по правилу подписи шага (``action_chain.step_label``): экран «ГОЛОВА» видит адресата
    и у одиночного поиска, не только у шага вереницы. Без имени (подъезд «ко мне») поля нет. У разворота к людям -
    ещё ``group``, счёт гостей (:func:`group_count`)."""
    data = _labelled(call, {"tool": result.tool, "status": result.status, "reason": result.reason,
                            "cls": result.cls})
    return {**data, **group_count(call, result)}


def group_count(call: ToolCall, result: ActionResult) -> Dict[str, Any]:
    """Поле ``group`` события разворота к людям (``knowledge.FACE_GROUP_TOOL``): сколько людей в группе он насчитал
    (``seen`` - ``group`` его данных) и скольких ждали (``expected`` - из вызова, не задано - ``None``).
    rob_box_project#6270, мостик `vector4` 19.12.2026 14:50Z: экскурсия на «ГОЛОВЕ» видна шагами, а «дошли ли все» -
    нет; так «поворот к людям - 2 из 2». Счёта нет (отказ разворота, тул без поля) - поля нет."""
    seen = result.data.get("group") if result.tool == kn.FACE_GROUP_TOOL else None
    if not isinstance(seen, int) or isinstance(seen, bool):
        return {}
    expected = result.data.get("expected", call.args.get("expected"))
    return {"group": {"seen": seen,
                      "expected": expected if isinstance(expected, int) and not isinstance(expected, bool) else None}}


def step_started(call: ToolCall) -> Dict[str, Any]:
    """Данные события хода ``action`` в начале шага вереницы: статус ``pending``, как у обещания одиночного вызова
    (rob_box_project#6159, запись шлема 18.12.2026: пока шёл шаг ``find_person``, мостик не знал, что это встреча, -
    у шага было одно событие, итоговое, после приезда: шаг ждёт настоящего итога, ``execute.full_wait``). Доска задач
    хоста открывает по нему «действие идёт» с адресатом (``label``), итог шага тем же ходом её закрывает."""
    return _labelled(call, {"tool": call.tool, "status": "pending", "reason": None,
                            "cls": kn.call_class(call.tool, call.args)})


def _labelled(call: ToolCall, data: Dict[str, Any]) -> Dict[str, Any]:
    label = action_chain.step_label(call) if call.tool in kn.MEETING_TOOLS else ""
    return {**data, "label": label} if label else data


def acted_calls(actions: Sequence[ToolCall], results: Sequence[ActionResult]) -> Tuple[ToolCall, ...]:
    """Вызовы, исполненные действием (не ``query``): их исход сказан кодом, повтор в том же ходе не исполняется
    (:func:`unrepeated`). Результаты исполнителя - в порядке вызовов (:func:`execute_for_speaker`)."""
    return tuple(call for call, result in zip(actions, results) if result.cls != _QUERY)


def unrepeated(log: Any, turn: "_Turn", cmd: Command) -> Command:
    """Команда без действий, уже исполненных в этом ходе (ADR-0148: решает код). После смешанной команды
    ``[действие, query]`` модели уходят только данные ``query`` (:func:`query_more`; ADR-0150 §4.1: ``action.*``
    терминальны), и во втором ответе она может повторить действие: ``music_library play`` перезапустил бы трек,
    ``play_animation`` перезаписал бы сцену, провал прозвучал бы дважды. Тот же вызов (тул и аргументы) второй раз за
    ход не исполняется - строка лога называет отброшенное; что модель не дала ничего сверх сделанного, решает
    :func:`unanswered`. Повтор чтения (``query``) исполняется: данные те же, итераций ограничено."""
    repeats = tuple(a for a in cmd.actions if any(a.tool == b.tool and dict(a.args) == dict(b.args)
                                                  for b in turn.acted))
    if not repeats:
        return cmd
    log.info(f"{LOG_MARK} повтор исполненного в этом ходе не исполняется: {[a.tool for a in repeats]} "
             f"turn={turn.turn_id}")
    return replace(cmd, actions=tuple(a for a in cmd.actions if a not in repeats))


def _reread(turn: "_Turn", call: ToolCall) -> bool:
    return any(call.tool == b.tool and dict(call.args) == dict(b.args) for b in turn.read)


def unreread(log: Any, turn: "_Turn", cmd: Command) -> Command:
    """Команда без чтений, уже исполненных в этом ходе (#4286; живой 03.11 №1 #4253: ``get_robot_status`` дважды
    подряд): тот же ``query`` (тул и аргументы) второй раз не исполняется - его данные уже у модели в окне хода. Что
    сказать модели или закрыть ход кодом, решает :func:`reread_hint`."""
    repeats = tuple(a for a in cmd.actions if _reread(turn, a))
    if not repeats:
        return cmd
    log.info(f"{LOG_MARK} {kn.VIOLATION_QUERY_REPEAT}: повтор чтения в этом ходе не исполняется: "
             f"{[a.tool for a in repeats]} turn={turn.turn_id}")
    return replace(cmd, actions=tuple(a for a in cmd.actions if a not in repeats))


def reread_reason(turn: "_Turn", cmd: Command, fresh: Command, last: bool) -> str:
    """Модель только повторила исполненное, среди него - прочитанное в ходе (:func:`unreread`), и слов не дала:
    ``VIOLATION_QUERY_REPEAT`` - модели подсказка, что данные уже выше (``QUERY_REPEAT_HINT``, :func:`_answer_owed`),
    пока повтор есть; повтора нет - «», ход закрывает код по данным (:func:`settled` → :func:`_close_unread`)."""
    if not retry_left(turn, last) or not settled(cmd, fresh) or not any(_reread(turn, a) for a in cmd.actions):
        return ""
    return kn.VIOLATION_QUERY_REPEAT


def counted_in_full(log: Any, turn: "_Turn", cmd: Command, agent: str = kn.AGENTS[0]) -> Command:
    """Счёт, о котором просил человек: вслух - выступлением по сегментам (``counting.staged``: их планировщик правит
    на границе, ADR-0150 §5.6.4), у агента с текстовым каналом - текстом (``counting.full_count``). Урезанный моделью
    (#4314 n802: «до сорока» → «Один… Десять.») - числами кода. Не счёт - команда как есть."""
    asked = counting.asked_range(turn.text)
    owed = asked is not None and not cmd.edit_pending and counting.owed(cmd, asked)
    build = counting.full_count if agent == kn.TEXT_CHANNEL_AGENT else counting.staged
    full = build(cmd, turn.text)
    if full is None:
        return cmd
    if owed:
        reached = counting.reached(cmd)
        upto = f"до {max(reached)}" if reached else "обещан без чисел"
        log.warning(f"{LOG_MARK} счёт урезан моделью ({upto}): числа строит код {asked} turn={turn.turn_id}")
    return full


def send_speech(ports: Any, turn_id: str, epoch: int, text: str, voice: Optional[str],
                emotion: Optional[str]) -> str:
    """Реплика владельцу речи. Счёт («Один. Два. …», ``counting.is_count``) - с ``boundary=sentence``: отмена
    («хватит») дочитывает звучащее число, а не режет его посередине (#4207)."""
    if counting.is_count(text) and _accepts(ports.say, "boundary"):
        return ports.say(turn_id, epoch, text, voice, emotion, boundary="sentence")
    return ports.say(turn_id, epoch, text, voice, emotion)


def note_perform_count(engine: "TurnEngine", turn_id: str, cmd: Command, taken: bool) -> None:
    """Владелец взял новое выступление (``taken``), и оно - счёт (``counting.counts_aloud``): его сегменты
    запоминаются за ходом, чей старт открыл выступление (#4342). Сегменты звучат у владельца мимо реплик хода,
    ``TurnLog.sounding`` их не видит - без этой записи правка счёта (:func:`count_edit`) идущее выступление счётом не
    считала. Новое выступление - не счёт - прежнюю запись снимает; правка идущего (``edit_pending``) её не трогает:
    новую форму счёта пишет сама правка (:func:`_merge_count_edit`)."""
    if not taken or cmd.perform is None or cmd.edit_pending:
        return
    engine._perform_counts.clear()
    if counting.counts_aloud(cmd.perform.segments):  # сказка с «раз, два, три» - не счёт
        engine._perform_counts[turn_id] = tuple(cmd.perform.segments)


def _performing_count(engine: "TurnEngine", turn: "_Turn") -> Optional[str]:
    """Ход, чей счёт звучит выступлением сейчас (:func:`note_perform_count`, ``TurnLog.performing``); нет - ``None``."""
    if not engine.log.performing():
        return None
    owners = [owner for owner in engine._perform_counts if owner != turn.turn_id]
    return owners[-1] if owners else None


def count_edit(engine: "TurnEngine", turn: "_Turn", cmd: Command) -> Command:
    """Правка идущего счёта (#4207, #4342; n807: «и после каждого числа добавляй слово шаг»). Модель на неё присылает
    счёт с начала («Один шаг, два шага…», «Первый шаг, второй шаг…») - речью или выступлением, целиком или урезанно, -
    и он звучал повтором после старого. Решает код (ADR-0148): числа - идущего ряда, от модели - только форма.

    Счёт вслух идёт выступлением (``counting.staged``), и правка ложится на план сегментов (:func:`_merge_count_edit`;
    ADR-0150 §5.6.4, О7): звучащий сегмент дочитывается, не отданные на звучание заменяются, речь не рвётся. Реплику
    никто не режет: правило «резать счёт-реплику на границе числа» (04.11) снято решением Шифу 11.12.
    Новая просьба о счёте («посчитай до тридцати») - не правка; речь при громких действиях не звучит (§4.1) - и не
    правит. Счёт-выступление не идёт или это не правка - команда как есть."""
    told = counting.told_count(cmd)
    if not told or loud_actions(cmd) or counting.asked_range(turn.text) is not None:
        return cmd
    owner = _performing_count(engine, turn)
    return cmd if owner is None else _merge_count_edit(engine, turn, cmd, owner, told)


def _merge_count_edit(engine: "TurnEngine", turn: "_Turn", cmd: Command, owner: str, told: str) -> Command:
    """Правка счёта, что звучит выступлением хода ``owner``, - сегментами плана: его сегменты в форме правки
    (``counting.reformed``) уходят владельцу выступления правкой (``edit_pending``). Отданное на звучание он снимает
    сам, звучащий сегмент дочитывает; правка, что опоздала (всё уже отдано), - его отказ «дочитаю как было», а не
    счёт с единицы. Форма та же, что уже идёт: речь модели со словами формы не звучит (счёт уже такой), голые числа
    («Шесть, семь, восемь.» - ответ на другой вопрос) и выступление - команда как есть."""
    segments = counting.reformed(engine._perform_counts[owner], told)
    if not segments:
        if cmd.perform is not None or not counting.formed(told):
            return cmd
        engine._log.info(f"{LOG_MARK} правка счёта: счёт хода {owner} уже идёт в этой форме - слова модели не звучат "
                         f"turn={turn.turn_id}")
        return replace(cmd, speech=None)
    engine._perform_counts[owner] = segments
    engine._log.info(f"{LOG_MARK} правка счёта: счёт идёт выступлением хода {owner} - {len(segments)} сегм. в форме "
                     f"правки владельцу (MERGE), числа ряда - кода, сказанное снимет владелец turn={turn.turn_id}")
    return replace(cmd, speech=None, edit_pending=True,
                   perform=Performance(kind="poem", segments=segments, backing="none"))


def considered(engine: "TurnEngine", turn: "_Turn", cmd: Command, last: bool) -> Tuple[Command, FrozenSet[str]]:
    """Команда к исполнению и имена, которыми нельзя звать собеседника (:func:`foreign_keys`): без повторов
    исполненного (:func:`unrepeated`) и прочитанного (:func:`unreread`) в ходе; счёт, урезанный моделью, - числами
    кода (:func:`counted_in_full`); без чужого имени и без утверждения о
    состоянии без данных, когда вернуть команду модели уже нельзя (:func:`unnamed_without_retry`,
    :func:`unclaimed_without_retry`); без второго вопроса об имени и без него в ходе с действием
    (:func:`identity_ask.limited`, A29)."""
    log, snapshot = engine._log, pickup_parties.own_snapshot(engine.session.snapshot, turn.speaker)
    cmd = unconfirmed_by_model(log, turn, cmd)
    cmd = unasked_aloud(log, turn, snapshot.agent, cmd)
    fresh = counted_in_full(log, turn, unreread(log, turn, unrepeated(log, turn, cmd)), snapshot.agent)
    fresh = switched_theme(log, snapshot, turn, fresh)  # просьба сменить тему сета - действием кода (#4347)
    fresh = their_photos(engine, log, turn, fresh)  # «пришли их» без id (#4505)
    fresh = corrected_ambulance(log, turn, fresh)  # сирена/мигалка: ambulance → police_lights (#4694)
    fresh = asked_siren(log, turn, fresh)  # названный звук и мигалка, которых модель не заказала (#5020)
    fresh = shown_with_speech(log, turn, fresh)  # «расскажи и покажи»: сцена, которую модель забыла (#5094)
    fresh = dictated_fact(log, turn, fresh)  # диктовка факта без тула модели (#5128)
    names = foreign_keys(engine.log.window(exclude=turn.turn_id), turn, fresh, snapshot)
    fresh = unnamed_without_retry(log, turn, fresh, names, last)
    fresh = unclaimed_without_retry(log, turn, fresh, snapshot.agent, last)
    return identity_ask.limited(fresh, engine.session.identity_asked, snapshot.speaker), names


def unconfirmed_by_model(log: Any, turn: "_Turn", cmd: Command) -> Command:
    """Вызовы МОДЕЛИ тулов с вопросом (``knowledge.TOOL_QUESTIONS``) идут без ключей подтверждения
    (``ToolQuestion.confirm``): «да» человека не заменить словом модели, тул обязан спросить. Подтверждённый вызов
    приходит только через ``tool_ask`` (``Asked.confirmed()``, код) и сюда не попадает. Решает таблица, не имена.
    Исключение - слова самого человека в этой реплике (``ToolQuestion.direct``: «сразу отправь» задания личности,
    rob_box_project#5917): подтвердил он, ключи остаются."""
    confirm_keys: dict = {}
    direct: dict = {}
    for (tool, _), question in kn.TOOL_QUESTIONS.items():
        confirm_keys.setdefault(tool, set()).update(question.confirm)
        direct.setdefault(tool, set()).update(question.direct)
    said = getattr(turn, "text", "")
    wake_words = getattr(turn, "wake_words", None)
    fixed, changed = [], False
    for call in cmd.actions:
        keys = confirm_keys.get(call.tool, set()) & set(call.args)
        if keys and tool_ask.direct_request(said, direct.get(call.tool, ()), wake_words):
            log.info(f"{LOG_MARK} confirm оставлен: {call.tool} - человек сам сказал отправить сразу turn={turn.turn_id}")
            keys = set()
        if keys:
            log.warning(f"{LOG_MARK} confirm от модели снят: {call.tool} {sorted(keys)} turn={turn.turn_id}")
            call = replace(call, args=MappingProxyType({k: v for k, v in call.args.items() if k not in keys}))
            changed = True
        fixed.append(call)
    return replace(cmd, actions=tuple(fixed)) if changed else cmd


def aloud_asked(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Человек явно просил озвучить («скажи вслух», «озвучь», «произнеси», «через робота»): ``tools_view.robot_asked``
    плюс :data:`knowledge.CHAT_ALOUD_EXTRA_FORMS`. Решает слова человека, не модель."""
    return robot_asked(text, wake_words) or has_form(text or "", kn.CHAT_ALOUD_EXTRA_FORMS)


def unasked_aloud(log: Any, turn: "_Turn", agent: str, cmd: Command) -> Command:
    """Чат Telegram: ``say_aloud`` исполняется только при явной просьбе озвучить (:func:`aloud_asked`, #4505): ответ
    в чат - текстом, динамики робота молчат. Иначе код отбрасывает действие и пишет причину в лог. Подхват бэклога и
    другие агенты не затрагиваются.

    Отброшенный вызов не уносит с собой ответ (rob_box_project#5268): модель кладёт в ``say_aloud`` ту же реплику,
    что пишет в чат (так сказано в описании тула), и бывает, что кладёт её только туда. Если после отбрасывания
    команде нечего ни сказать, ни сделать, текст вызова становится ответом в чат (:func:`aloud_as_answer`): человек
    спросил, модель ответила, ошиблась она только каналом."""
    if agent != kn.TEXT_CHANNEL_AGENT or turn.pickup or aloud_asked(turn.text, turn.wake_words):
        return cmd
    dropped = tuple(a for a in cmd.actions if a.tool == kn.ALOUD_TOOL)
    if not dropped:
        return cmd
    log.info(f"{LOG_MARK} {kn.ALOUD_TOOL} отброшен: человек не просил озвучить (ответ - текстом в чат) "
             f"turn={turn.turn_id}")
    kept = replace(cmd, actions=tuple(a for a in cmd.actions if a not in dropped))
    answer = aloud_as_answer(kept, dropped)
    if answer is None:
        return kept
    log.info(f"{LOG_MARK} текст {kn.ALOUD_TOOL} ушёл ответом в чат: других слов у команды нет "
             f"({len(answer)} зн.) turn={turn.turn_id}")
    return fit_speech(replace(kept, speech=answer))


def aloud_as_answer(kept: Command, dropped: Sequence[ToolCall]) -> Optional[str]:
    """Текст отброшенных ``say_aloud`` как ответ в чат или ``None``. Только когда без него команда пуста: нет речи,
    вопроса, выступления, ``passed`` и других действий (об исходе действий говорит код, слова рядом с ними -
    ``VIOLATION_SPEECH_WITH_ACTIONS``). Управляющие символы, кроме перевода строки, речи не положены - убираются."""
    if kept.speech or kept.ask is not None or kept.perform is not None or kept.passed or kept.actions:
        return None
    texts = (str(call.args.get("text") or "") for call in dropped)
    clean = ("".join(c for c in text if c == "\n" or unicodedata.category(c) != "Cc").strip() for text in texts)
    return "\n".join(text for text in clean if text) or None


def carried_groups(called: Sequence[str]) -> Tuple[str, ...]:
    """Группы тулов, что переходят на следующий ход: ``faces`` - если в этом ходе звали её тулы. «Ну пришли их», «а
    ещё?» слов группы не содержат, а продолжают разговор про лица (#4505); решает код по вызванным тулам, не слова."""
    return (kn.FACES_GROUP,) if set(called) & set(kn.TOOL_GROUPS[kn.FACES_GROUP].tools) else ()


def their_photos(engine: "TurnEngine", log: Any, turn: "_Turn", cmd: Command) -> Command:
    """«Пришли их» без id - ``person_photo`` последней группы (:mod:`face_group`, #4505).

    Слова модели не звучат. «Отправил» скажет бот после ``send_photo``.
    Группы нет - честная фраза, не обещание."""
    fresh, done = face_group.with_their_photos(turn.text, cmd, engine._faces.for_source(turn.source), turn.acted)
    if done:
        log.info(f"{LOG_MARK} «их» без id ({done}): слова модели не звучат, "
                 f"{[a.tool for a in fresh.actions]} turn={turn.turn_id}")
    return fresh


def switched_theme(log: Any, snapshot: SessionSnapshot, turn: "_Turn", cmd: Command) -> Command:
    """Просьба сменить тему играющего сета, которую команда не исполнила, - действием кода (``theme_switch``, #4347:
    «заявку принял: рок будет» без ``dj_set``)."""
    fresh, done = theme_switch.with_switch(snapshot.top("DJ") is not None, turn.text, cmd, turn.acted)
    if done:
        log.warning(f"{LOG_MARK} смена темы сета без тула ({done}): слова модели не звучат, "
                    f"{[a.tool for a in fresh.actions]} turn={turn.turn_id}")
    return fresh


def _remap_ambulance_for_siren(text: str, actions: Sequence[ToolCall]) -> Sequence[ToolCall]:
    """``animation=ambulance`` → ``police_lights``, когда реплика про сирену или мигалку и не про скорую
    (#4694). Оговорка STT «сериал» читается тем же словарём, что и звук (#5020). Решает код, не модель."""
    if not siren_ask.asks_police_lights(text):
        return actions
    fixed: List[ToolCall] = []
    changed = False
    for call in actions:
        if call.tool == kn.SHOW_TOOL and call.args.get("animation") == "ambulance":
            call = replace(call, args=MappingProxyType({**call.args, "animation": "police_lights"}))
            changed = True
        fixed.append(call)
    return tuple(fixed) if changed else actions


def corrected_ambulance(log: Any, turn: "_Turn", cmd: Command) -> Command:
    """Исправление ``ambulance`` на ``police_lights`` для сирены/мигалки перед исполнением (#4694)."""
    actions = _remap_ambulance_for_siren(turn.text, cmd.actions)
    if actions is cmd.actions:
        return cmd
    log.info(f"{LOG_MARK} сирена/мигалка: ambulance → police_lights turn={turn.turn_id}")
    return replace(cmd, actions=actions)


def asked_siren(log: Any, turn: "_Turn", cmd: Command) -> Command:
    """Названный звук и сцена мигалки, которых в команде нет, — вызовами кода (#5020).

    «Сирену и мигалку» модель закрывала одной анимацией: звук ``robot_alert`` не звучал, шаг
    n903 краснел ``PATTERN_MISS`` на ``play_sound``. Слова модели не подменяются.
    """
    fresh, done = siren_ask.with_asked(turn.text, cmd, turn.acted)
    if done:
        log.info(f"{LOG_MARK} сирена/мигалка: код добавил {done} turn={turn.turn_id}")
    return fresh


def shown_with_speech(log: Any, turn: "_Turn", cmd: Command) -> Command:
    """Сцена показа, которую составная просьба назвала, а команда не заказала (#5094).

    «Расскажи анекдот и покажи анимацию» модель закрывала речью без ``play_animation``: сцена не
    зажигалась. Слова модели не подменяются, анекдот код не сочиняет.
    """
    fresh, done = speech_show.with_show(turn.text, cmd, turn.acted)
    if done:
        log.info(f"{LOG_MARK} составная просьба: код добавил {done} turn={turn.turn_id}")
    return fresh


def dictated_fact(log: Any, turn: "_Turn", cmd: Command) -> Command:
    """Продиктованный факт без тула в команде — вызовом кода (#5128).

    «Запомни про меня…» модель закрывала словами «Запомнил» и ``memory_save`` не звала.
    Слова модели не подменяются: что звучит при успехе, решает :func:`fact_dictation.saved`.
    """
    fresh, done = fact_dictation.with_dictated(turn.text, cmd, turn.acted)
    if done:
        log.info(f"{LOG_MARK} диктовка факта: код добавил {done} (модель тул не звала) turn={turn.turn_id}")
    return fresh


def owed_now(snapshot: SessionSnapshot, turn: "_Turn", cmd: Command, fresh: Command, names: Collection[str],
             last: bool) -> str:
    """Причина вернуть ответ модели (:data:`_OWED`) или «»: повтор прочитанного (:func:`reread_reason`), иначе - ответ
    не тот, что ждут (:func:`owed_reason`); модель только повторила исполненное (:func:`settled`) - говорит код."""
    reread = reread_reason(turn, cmd, fresh, last)
    if reread or settled(cmd, fresh):
        return reread
    return owed_reason(snapshot, turn, fresh, names)


def read_calls(actions: Sequence[ToolCall], results: Sequence[ActionResult]) -> Tuple[ToolCall, ...]:
    """Вызовы, исполненные чтением (``query``): повтор в том же ходе не исполняется (:func:`unreread`)."""
    return tuple(call for call, result in zip(actions, results) if result.cls == _QUERY)


def settled(cmd: Command, fresh: Command) -> bool:
    """Модель повторила только исполненное в этом ходе (:func:`unrepeated` убрал все её действия) и слов не дала: ответа
    сверх сделанного нет. Ход закрывается сразу фразой кода по исходу (:func:`_close_unread`), модель не зовётся снова
    и нарушения ``silent_answer`` ей не возвращают: повтор с лицом остаётся «одним лицом без слов» (``bare_answer``), и
    ход крутил повтор по кругу, пока не звучала заглушка «Ага, я на связи.» (n608 марафон-6, #4173)."""
    return bool(cmd.actions) and not fresh.actions and not fresh.speech and fresh.ask is None and fresh.perform is None


def unanswered(cmd: Command, fresh: Command, runnable: Sequence[ToolCall]) -> bool:
    """Модель не дала ответа сверх уже сделанного: на последней итерации ещё просит ``query`` (он не исполняется,
    :func:`_runnable`) или все её действия - повтор исполненного в этом ходе (:func:`unrepeated`). Слов её при этом не
    слышно - говорит код по данным хода (:func:`_close_unread`)."""
    return len(runnable) < len(fresh.actions) or (bool(cmd.actions) and not fresh.actions)


def _offered(tools: Sequence[Any], last: bool) -> Tuple[Any, ...]:
    """Тулы вызова LLM хода. На последнем ``query`` убраны из схемы: данные ему уже вернули (живой прогон
    23.10: модель искала память трижды, потолок ``LLM_QUERY_ITERATIONS_MAX`` съел последний вызов, и ход молчал).
    Выбор сужает структура — читать больше нечем, остаётся сказать итог или сделать действие."""
    return tuple(t for t in tools if not last or kn.TOOL_CLASSES.get(t.name) != _QUERY)


def answer_form(form: Form, turn: "_Turn", last: bool, snapshot: SessionSnapshot) -> Form:
    """Форма вызова модели одной итерации (ADR-0148 п.2: валидатор с понятной ошибкой, а не правило в промпте).
    Последняя итерация после выполненного запроса: данные у модели, читать больше нечем (:func:`_offered` убрал
    query-тулы) - ответ без слов нарушает ``VIOLATION_SPEECH_REQUIRED``, и ход даёт модели повторы за словами
    (:func:`_push_for_words`; живой 28.10 13:40: «скажи обо мне пять фактов» - два поиска по памяти, а ответ
    последнего вызова - одно лицо; марафон-2 n109, n908).
    Слов ждут те же, кому их должен :func:`words_owed` (:func:`speaks_aloud`: динамики, не тишина; подхват бэклога
    голым «робот» - тоже), лицо без слов человек не просил (``tools_view.show_asked``). Путь пения решён кодом
    (``perform`` или тул пути обязательны) - не трогаем."""
    owed = (last and bool(turn.queried) and not form.sing and speaks_aloud(snapshot)
            and not show_asked(turn.text, turn.wake_words))
    return replace(form, speech_required=owed)


async def _ask_iteration(engine: "TurnEngine", turn: _Turn, messages: Sequence[Any], tools: Sequence[Any],
                         last: bool) -> "Answer":
    """Один вызов модели хода в форме ЭТОЙ итерации (:func:`answer_form`): её видят схема и валидатор моста;
    после вызова снова форма хода."""
    turn.waiting = "llm"
    with turn_form(answer_form(current_form(), turn, last, engine.session.snapshot)):
        return await turn.deadline.wait(engine._ports.ask(messages, _offered(tools, last), turn.deadline.left()), "llm")


def _push_for_words(engine: "TurnEngine", turn: _Turn, reason: str) -> Optional[str]:
    """Модель без слов, а слова должны быть (:func:`knowledge.speech_push_owed`): ещё один вызов с подсказкой,
    не больше ``SPEECH_PUSHES_MAX`` на ход и только если до потолка хода осталось ``SPEECH_PUSH_MIN_LEFT_S``.

    Просьба говорить (``VIOLATION_SPEECH_ASKED``, #5094) толкает и без запроса, и когда рядом просили лицо:
    подсказка — этого нарушения. Голый ответ после своего повтора (``silent_answer`` / ``sound_answer``) и
    последняя итерация после запроса толкают по-старому: подсказка всегда ``VIOLATION_SPEECH_REQUIRED``
    («коротко», «данные запроса уже получены», #4157). Свой повтор ``silent_answer`` этот толчок не заменяет
    и не добавляет третий вызов (#4021). Повторов нет — ``None``: тогда говорит код (фраза по данным запроса
    или :data:`knowledge.SPEECH_ASKED_PHRASE`)."""
    form = current_form()
    snap = engine.session.snapshot
    asked = reason == kn.VIOLATION_SPEECH_ASKED
    owed = kn.speech_push_owed(form.needs_speech, bool(turn.queried), show_asked(turn.text, turn.wake_words),
                               bool(form.sing) or not speaks_aloud(snap), asked)
    if not owed or turn.pushed >= kn.SPEECH_PUSHES_MAX or turn.deadline.left() < kn.SPEECH_PUSH_MIN_LEFT_S:
        return None
    turn.pushed += 1
    hint = reason if asked else kn.VIOLATION_SPEECH_REQUIRED
    engine._log.warning(f"{LOG_MARK} {hint}: без слов → повтор за словами "
                        f"{turn.pushed}/{kn.SPEECH_PUSHES_MAX} (осталось {turn.deadline.left():.1f} с) "
                        f"turn={turn.turn_id}")
    # speech_asked после запроса (n707) — шапка «данные уже получены»: иначе модель читает «ничего не сделано»
    # и снова не говорит. Без запроса (n906) шапки нет. silent_answer после запроса (#4157) — как раньше.
    return explain(Invalid(hint), after_query=bool(turn.queried))


#: Нарушения последней итерации «ответа нет, слов нет»: за словами ход повторяет вызов (:func:`_push_for_words`) -
#: от валидатора моста (форма итерации) и от хода (голый ответ, когда мост команду не судит).
_WORDS_MISSED = (kn.VIOLATION_SPEECH_REQUIRED, kn.VIOLATION_SPEECH_ASKED, kn.VIOLATION_SILENT_ANSWER,
                 kn.VIOLATION_SOUND_ANSWER)


def _missed_words(engine: "TurnEngine", turn: _Turn, reason: str) -> Optional[str]:
    """Последняя итерация, а ответ без слов (:data:`_WORDS_MISSED`): подсказка повтора за словами
    (:func:`_push_for_words`) или ``None`` - повторов больше нет. Модель молчала и после повторов - строка нарушения
    в лог (страховка кода по данным видна в марафоне)."""
    if reason not in _WORDS_MISSED:
        return None
    more = _push_for_words(engine, turn, reason)
    if more is None and turn.pushed:
        engine._log.warning(f"{LOG_MARK} {kn.VIOLATION_SPEECH_REQUIRED}: без слов и после {turn.pushed} повторов → "
                            f"страховка: фраза кода по данным turn={turn.turn_id}")
    return more


def unvoiced(said: Optional[str], results: Sequence[ActionResult]) -> Tuple[ActionResult, ...]:
    """Исходы действий Tier-1, о которых код не сказал (стоп и тишина молчат, :func:`tier1_phrase`): их скажет
    :func:`_close_unread`, если модель на остаток фразы только повторит исполненное (марафон-4 n608)."""
    return () if said else tuple(r for r in results if r.cls != _QUERY)


def _close_unread(turn: _Turn, results: Sequence[ActionResult]) -> Tuple[str, Optional[str]]:
    """Модель на последней итерации ещё просит ``query`` (его уже не исполняют, :func:`_runnable`) или только
    повторяет исполненное в ходе (:func:`unrepeated`), а её слов не слышно: ответа она не дала
    (:func:`unanswered`). ``(фраза кода, эмоция)``. Запрос в ходе был - ход ``done``, говорит код по данным запроса
    (В21: на адресованное не молчим: ``[play_animation, music_library list]`` - анимация исполнена, фраза кода по
    данным). Запроса не было: действия хода исполнены (``results`` этой команды или ``_Turn.acted`` раньше в ходе) -
    ход сделал, что просили; об исходе, который ещё никто не сказал (``_Turn.unvoiced``: Tier-1 стоп молчит, а модель
    на остаток фразы повторила тот же стоп - марафон-4 n608), говорит код по исходу (ADR-0148), иначе он уже сказан.
    Исполнять было нечего - провал без речи."""
    if turn.queried:
        turn.stage, turn.status, turn.reason = "done", "done", "query_fallback:ceiling"
        return data_close(turn, "sad")
    if not results and not turn.acted:
        turn.stage, turn.status, turn.reason = "failed", "failed", "nothing_to_do"
        return "", None
    unvoiced, turn.unvoiced = turn.unvoiced, ()
    said = join(unvoiced)
    return (said.text, said.emotion) if said is not None else ("", None)


def query_close_status(why: str) -> str:
    """Статус хода, закрытого фразой кода после запроса. ``speech_asked`` после повторов за словами (#5094, n707)
    — обычный ``finished``: сценарий шага запрещает ``stage=done status=done`` (TURN_FALLBACK), даже когда слова
    сказал код. Прочие нарушения после запроса — по-прежнему ``done``."""
    return "finished" if why == kn.VIOLATION_SPEECH_ASKED else "done"


def data_close(turn: _Turn, emotion: Optional[str]) -> Tuple[str, Optional[str]]:
    """Фраза кода, которой закрывается ход с выполненным ``query``, когда слов модели нет (#4157, класс К2):
    ``(фраза, эмоция)``. Сначала исход действий хода, о котором ещё никто не сказал (``_Turn.unvoiced``: Tier-1 стоп
    молчит; М7 n608 - стоп сета, потом ``get_music_state``, потом повтор стопа: звучала заглушка «ответ не сложился»
    вместо «Выключил музыку.»), затем ответ по данным запроса (:func:`query_fallback`). Исход сказан, а в данных
    прочитанного слов нет - звучит только исход: общая заглушка рядом с ним не нужна. ``emotion`` - эмоция, если
    нет ни исхода, ни ответа по данным."""
    unvoiced, turn.unvoiced = turn.unvoiced, ()
    said = join(unvoiced)
    read = any(r.status == "done" for r in turn.queried)
    voiced = said is not None or turn.stop_said  # исход стопа уже сказал Tier-1 (``_Turn.stop_said``)
    tail = "" if voiced and read and query_answer(turn.queried) is None else query_fallback(turn.queried)
    text = " ".join(part for part in (said.text if said is not None else "", tail) if part)
    return text, said.emotion if said is not None else query_emotion(turn.queried, emotion)


def read_refusal(refused: Sequence[ActionResult]) -> Optional[Utterance]:
    """Фраза кода об отказах чтения памяти (:func:`memory.voiced_refusals`): одна на причину (``memory_context`` и
    ``memory_search`` спорным голосом - одна «не буду гадать, что помню»); отказов нет - ``None``."""
    return join(list({r.reason: r for r in refused}.values()))


def query_more(engine: "TurnEngine", turn: _Turn, results: Sequence[ActionResult],
               emotion: Optional[str] = None) -> Optional[str]:
    """Исходы команды с ``query`` (итерации ещё есть): данные ``query`` - модели, строкой для ``Answer.follow``, она
    отвечает по ним (ADR-0150 §4.1 query-цикл, §5.1). Действия той же команды (``[play_animation,
    music_library list]``: спасённые) уже исполнены: об их исходе говорит код сразу (:func:`outcome_phrase`,
    провал - грустно, иначе ``emotion``), модели они не уходят - ``action.*`` терминальны, слов о них она не получает.

    Отказ чтения памяти до владельца (собеседника нет или голос не подтверждён) на вопрос о памяти о самом человеке
    (:func:`memory.voiced_refusals`) - не данные: о нём говорит код фразой ``query.rejected.<причина>`` первой в той
    же реплике («что ты обо мне помнишь?» спорным голосом - «не буду гадать, что помню», а не «запоминать
    не буду»: и рядом с ``play_sound``); читать модели больше нечего - ``None``, ход закрыт фразой кода.
    На любую другую реплику отказ - данные модели, как раньше, и ход продолжается («кто такой
    Гагарин?» неузнанным голосом - модель отвечает про Гагарина)."""
    refused = memory.voiced_refusals(results, turn.text)
    refusal = read_refusal(refused)
    acted = [r for r in results if r.cls != _QUERY]
    if refusal is not None:
        engine._log.info(f"{LOG_MARK} отказ чтения памяти {[(r.tool, r.reason) for r in refused]} на вопрос о памяти "
                         f"о собеседнике → фраза кода turn={turn.turn_id}")
    said, sad = _before_data(refusal, acted)
    engine._say(turn, said, None, "sad" if sad else emotion)
    readable = tuple(r for r in results if r.cls == _QUERY and r not in refused)
    if not readable:
        return None
    if acted:
        engine._log.info(f"{LOG_MARK} query {[r.tool for r in readable]} рядом с действиями "
                         f"{[(r.tool, r.status) for r in acted]} → данные модели, итог действий сказал код "
                         f"turn={turn.turn_id}")
    turn.queried += readable  # всё прочитанное в ходе: фраза кода по данным видит и прошлые итерации
    return _query_data(readable)


def returns_to_model(turn: _Turn, last: bool, results: Sequence[ActionResult]) -> bool:
    """Исходы команды уходят модели следующей итерацией хода: данные ``query`` (``face_group.returns_to_model``) и
    подъезд к человеку в ходе остановки маршрута (``stop_move.returns``, rob_box_project#6035)."""
    return face_group.returns_to_model(turn.text, last, results) or stop_move.returns(turn.source, last, results)


def results_to_model(engine: "TurnEngine", turn: _Turn, results: Sequence[ActionResult],
                     emotion: Optional[str] = None) -> Optional[str]:
    """Что уходит модели (:func:`returns_to_model`): исход подъезда в ходе остановки - данными, фразы кода о нём нет
    (слова человеку скажет модель, зная исход); иначе - данные ``query`` (:func:`query_more`)."""
    moved = stop_move.moved(results) if turn.source in kn.STOP_SOURCES else ()
    if not moved:
        return query_more(engine, turn, results, emotion)
    engine._log.info(f"{LOG_MARK} подъезд в ходе остановки {[(r.tool, r.status, r.reason) for r in moved]} → исход "
                     f"модели turn={turn.turn_id}")
    return _query_data(moved)


def _before_data(refusal: Optional[Utterance], acted: Sequence[ActionResult]) -> Tuple[str, bool]:
    """Реплика кода, пока данные ``query`` идут модели (:func:`query_more`): отказ чтения памяти первым, затем исход
    исполненных действий команды (:func:`outcome_phrase`); ``True`` - грустно (отказ или провал действия)."""
    parts = (refusal.text if refusal is not None else None, outcome_phrase(acted))
    return " ".join(part for part in parts if part), refusal is not None or any(failed(r) for r in acted)


def _query_data(results: Sequence[ActionResult]) -> str:
    rows = [{"tool": r.tool, "status": r.status, "reason": r.reason, "data": dict(r.data)} for r in results]
    return json.dumps({kn.QUERY_RESULTS_FIELD: rows}, ensure_ascii=False, default=str)


def _voices_summary(data: Mapping[str, Any]) -> Optional[str]:
    """«Яндекс — 13, MiniMax — 10» из данных ``list_tts_voices`` (обзор по провайдерам или голоса одного)."""
    overview = data.get("providers")
    if isinstance(overview, list):
        pairs = [(str(p.get("label") or p.get("provider")), p.get("voices_count")) for p in overview
                 if isinstance(p, Mapping)]
    elif isinstance(data.get("voices"), list):
        pairs = [(str(data.get("provider") or ""), len(data["voices"]))]
    else:
        return None
    return ", ".join(f"{name} — {count}" for name, count in pairs if name and isinstance(count, int)) or None


def _voices_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    summary = _voices_summary(data)
    return {"summary": summary} if summary else None


def _quoted_names(rows: Any, field: str = "title") -> List[str]:
    """Первые ``LIBRARY_SUMMARY_NAMES`` разных значений ``field`` строк в кавычках (варианты одного заказа - одно
    имя)."""
    values = (" ".join(str(row.get(field) or "").split()) for row in rows or () if isinstance(row, Mapping))
    return [f"«{value}»" for value in dict.fromkeys(values) if value][:kn.LIBRARY_SUMMARY_NAMES]


def _library_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """Слоты фразы ``music_library`` по действию вызова (``knowledge.QUERY_FALLBACK_PHRASES``): ``list``/``search`` -
    сколько треков (``total`` тула: у ``list`` - вся библиотека, а не выборка) и первые ``LIBRARY_SUMMARY_NAMES``
    названий; пусто - слоты есть (фраза - о пустом); ``info`` - название и известные поля карточки
    (:func:`_info_slots`). Нет числа или треки без названий - ``None``: фразы по данным нет."""
    action, total = data.get("action"), data.get("total")
    if action == "info":
        return _info_slots(data)
    if action not in ("list", "search") or not _is_count(total):
        return None
    names = _quoted_names(data.get("tracks"))
    if not names and total > 0:
        return None
    return {"total": total, "names": ", ".join(names), "query": str(data.get("query") or "").strip()}


def _info_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """Карточка трека (``music_library info``, n707): название и непустые поля ``LIBRARY_INFO_FIELDS`` (теги - списком
    или строкой). Без названия или без полей - ``None``: говорит общий разбор данных (:func:`_names_slots`)."""
    title = " ".join(str(data.get("title") or "").split())
    parts: List[str] = []
    for name in kn.LIBRARY_INFO_FIELDS:
        value = data.get(name)
        items = value if isinstance(value, (list, tuple)) else [value]
        parts += [text for text in (" ".join(str(v or "").split()) for v in items) if text and text not in parts]
    return {"title": title, "details": ", ".join(parts)} if title and parts else None


def _names_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """Общий разбор данных любого ``query`` без своей фразы и без фразы тула: названия (``QUERY_NAME_FIELDS``) из
    первого списка строк данных, иначе название самого результата. Названий нет - ``None``."""
    for name_field in kn.QUERY_NAME_FIELDS:
        for value in data.values():
            names = _quoted_names(value, name_field) if isinstance(value, (list, tuple)) else []
            if names:
                return {"names": ", ".join(names)}
    names = _quoted_names([data], next((f for f in kn.QUERY_NAME_FIELDS if data.get(f)), ""))
    return {"names": names[0]} if names else None


def _is_count(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _facts_slots(texts: Iterable[Any]) -> Optional[Mapping[str, Any]]:
    """Слоты фразы по данным памяти: первые ``MEMORY_SUMMARY_FACTS`` разных фактов как есть, через «;» (точка в
    конце факта во фразе лишняя). Фактов нет - ``None``: фразы по данным нет."""
    cleaned = (" ".join(str(text or "").split()).rstrip(".;").strip() for text in texts)
    facts = list(dict.fromkeys(fact for fact in cleaned if fact))[:kn.MEMORY_SUMMARY_FACTS]
    return {"facts": "; ".join(facts)} if facts else None


def _score(row: Mapping[str, Any]) -> float:
    score = row.get("score")
    return float(score) if isinstance(score, (int, float)) and not isinstance(score, bool) else 0.0


def _search_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """``memory_search``: записи ``kind=fact`` по убыванию ``score``; реплики прошлых разговоров (``kind=turn``) - не
    факты о человеке, их фраза не называет."""
    rows = [r for r in data.get("results") or () if isinstance(r, Mapping) and r.get("kind") == "fact"]
    return _facts_slots(r.get("content") for r in sorted(rows, key=_score, reverse=True))


def _context_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """``memory_context``: ``facts`` - факты о собеседнике (``{fact, category, …}``) в порядке владельца памяти."""
    return _facts_slots(f.get("fact") for f in data.get("facts") or () if isinstance(f, Mapping))


def _sounds_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """Слоты фразы каталога звуков (``get_sound_info`` без аргументов): сколько звуков всего и по каким
    категориям (``knowledge.SOUND_CATEGORY_NAMES``; звуки прочих категорий - «другие»). Список одной категории или один
    звук - слов по данным нет (``None``)."""
    total, counts = data.get("total_sounds"), data.get("categories")
    if not _is_count(total) or total <= 0 or not isinstance(counts, Mapping):
        return None
    named = [(label, counts.get(key)) for key, label in kn.SOUND_CATEGORY_NAMES.items()]
    named.append((kn.SOUND_OTHER_NAME, total - sum(n for _, n in named if _is_count(n))))
    names = ", ".join(f"{label} — {n}" for label, n in named if _is_count(n) and n > 0)
    return {"total": total, "names": names} if names else None


def _web_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """``search_web`` (n908): текст (``body``) первой строки выдачи с текстом, без хвостового многоточия обрезки
    тула. Выдача пуста - ``None``: фразы по данным нет."""
    bodies = (" ".join(str(r.get("body") or "").split()) for r in data.get("results") or () if isinstance(r, Mapping))
    text = next((body.rstrip(".…;: ") for body in bodies if body.rstrip(".…;: ")), "")
    return {"text": text} if text else None


def _uptime(seconds: float) -> str:
    """Время работы словами: «45 с», «17 мин», «3 ч»."""
    if seconds < 60:
        return f"{round(seconds)} с"
    if seconds < 3600:
        return f"{round(seconds / 60)} мин"
    return f"{round(seconds / 3600)} ч"


def _containers_slots(data: Mapping[str, Any]) -> Optional[Mapping[str, Any]]:
    """``container_status`` (#4295): сколько контейнеров в отчёте и разброс ``uptime_sec`` (рестарты и нагрузка
    бывают пустыми - не называются). Контейнеров или времени работы в данных нет - ``None``: говорит общий разбор."""
    rows = [r for r in data.get("containers") or () if isinstance(r, Mapping)]
    ups = [float(r["uptime_sec"]) for r in rows
           if isinstance(r.get("uptime_sec"), (int, float)) and not isinstance(r.get("uptime_sec"), bool)]
    if not rows or not ups:
        return None
    return {"total": len(rows), "shortest": _uptime(min(ups)), "longest": _uptime(max(ups))}


#: Слоты фразы кода по данным ``query`` - по тулу таблицы ``knowledge.QUERY_FALLBACK_PHRASES`` (ключи совпадают).
_QUERY_SLOTS: Mapping[str, Callable[[Mapping[str, Any]], Optional[Mapping[str, Any]]]] = {
    "list_tts_voices": _voices_slots, kn.LIBRARY_TOOL: _library_slots, "memory_search": _search_slots,
    "memory_context": _context_slots, "get_sound_info": _sounds_slots, "search_web": _web_slots,
    "container_status": _containers_slots}


def _answer_sources(results: Sequence[ActionResult]) -> List[ActionResult]:
    """Выполненные ``query`` хода, по данным которых код может ответить: память о собеседнике
    (``knowledge.MEMORY_FACTS_TOOLS``) - только когда ход больше ничего не читал (n908: память рядом с ``search_web`` -
    контекст, а не ответ на «рецепт борща»)."""
    done = [r for r in results if r.status == "done"]
    others = [r for r in done if r.tool not in kn.MEMORY_FACTS_TOOLS]
    return others or done


def _data_phrase(r: ActionResult) -> Optional[str]:
    """Фраза кода по данным одного результата: своя фраза тула из таблицы (``knowledge.QUERY_FALLBACK_PHRASES``,
    ключ - по данным вызова), иначе фраза, которую построил сам тул (``knowledge.TOOL_MESSAGE_FIELD``), иначе
    названия из данных (``knowledge.QUERY_NAMES_PHRASE``). Слов в данных нет - ``None``."""
    entry = kn.QUERY_FALLBACK_PHRASES.get(r.tool)
    key = (entry.key(r.data) if isinstance(entry, (kn.ByData, kn.ByAction)) else entry) if entry is not None else None
    slots = _QUERY_SLOTS[r.tool](r.data) if key is not None else None
    if slots is not None:
        return phrases.text(key, **slots)
    if r.tool in kn.PHOTO_TOOLS:
        return None  # файл ещё не ушёл: «отправил» строит бот из send_photo, не message тула
    said = " ".join(str(r.data.get(kn.TOOL_MESSAGE_FIELD) or "").split())
    if said:
        return said
    names = _names_slots(r.data)
    return phrases.text(kn.QUERY_NAMES_PHRASE, **names) if names is not None else None


def query_answer(results: Sequence[ActionResult]) -> Optional[str]:
    """Ответ кода по данным выполненного ``query`` (:func:`_data_phrase`), начиная с ПОСЛЕДНЕГО результата хода
    (решение Шифу 28.10, #4157: «код отвечает по данным последнего результата»; n707 - три поиска подряд, ответ - по
    последнему): голоса - сводка по провайдерам, библиотека - число треков и 2–3 названия или карточка трека, память -
    2–3 факта (только если ход читал одну её, :func:`_answer_sources`), каталог звуков - сколько и каких категорий,
    поиск в сети - текст первой строки выдачи; у тула без своей фразы - фраза самого тула, иначе названия из данных.
    Одно место слотов: что модель прочла и не сказала, называет код. Ответ не длиннее речи, которую слышат
    (``command.fit_speech``). Слов в данных нет - ``None``."""
    for r in reversed(_answer_sources(results)):
        text = _data_phrase(r)
        if text:
            return fit_speech(Command(speech=text)).speech
    return None


def query_emotion(results: Sequence[ActionResult], emotion: Optional[str]) -> Optional[str]:
    """Эмоция фразы кода по данным хода (:func:`query_fallback`): ответ по данным (:func:`query_answer`) - без грусти
    (это ответ, а не провал: лицо итога по фразе); иначе ``emotion`` (общая «не смог сложить», отказ)."""
    return None if query_answer(results) else emotion


async def _close_invalid(engine: "TurnEngine", turn: _Turn, invalid: Invalid, snap: SessionSnapshot,
                         expression: Optional[Expression] = None, last: bool = True) -> Optional[str]:
    """Невалидная команда после повтора моста: на адресованную реплику не молчим (В21, решение Шифу 23.10).
    Запрос в ходе выполнен - говорит код по его данным. Иначе допустимые действия команды (``Invalid.salvage``)
    исполняются, об исходе говорит код (:func:`_salvaged_phrase`); исполнять нечего - честная фраза
    ``INVALID_COMMAND_PHRASE``. Ход ``done``. Среди спасённых есть ``query`` (класс ВЫЗОВА: ``music_library list``) и итерации ещё есть (не ``last``) - его данные возвращаются модели тем же путём, что у исполненной команды
    (:func:`query_more`), и она отвечает словами; итераций нет - фраза кода по данным (:func:`query_fallback`). Все
    спасённые ``query`` - озвученные отказы чтения памяти (``memory.voiced_refusals``): фразу сказал :func:`query_more`,
    читать модели нечего - ход ``done`` здесь же (итог ``addressed`` давал рефлекс «услышал»).
    ``expression`` - лицо команды, исполняемой после нарушения ``silent_answer``: красит итог вместе с её
    действиями, если они не провалились (:func:`command_face`). Просьба говорить
    (``VIOLATION_SPEECH_ASKED``, #5094) толкает за словами и на первой итерации: ``last`` там ложь
    (``LLM_QUERY_ITERATIONS_MAX`` ещё не выбран), и без этого мигалка закрывала ход сразу."""
    log, why = engine._log, invalid.reason
    pushed = _missed_words(engine, turn, why) if last or why == kn.VIOLATION_SPEECH_ASKED else None
    if pushed is not None:
        return pushed
    if turn.queried:
        log.warning(f"{LOG_MARK} невалидная команда {why} после query → фраза кода по данным запроса")
        turn.stage, turn.status, turn.reason = "done", query_close_status(why), f"query_fallback:{why}"[:60]
        said, emotion = data_close(turn, invalid_emotion(invalid, ()))
        engine._say(turn, said, None, emotion)
        return None
    invalid = replace(invalid, salvage=theme_switch.salvage_with_switch(
        engine.session.snapshot.top("DJ") is not None, turn.text, invalid.salvage, turn.acted))
    invalid = replace(invalid, salvage=siren_ask.salvage_with_asked(turn.text, invalid.salvage, turn.acted))
    invalid = replace(invalid, salvage=speech_show.salvage_with_show(turn.text, invalid.salvage, turn.acted))
    invalid = replace(invalid, salvage=fact_dictation.salvage_with_dictated(turn.text, invalid.salvage, turn.acted))
    log.warning(f"{LOG_MARK} невалидная команда {why} → допустимых действий {len(invalid.salvage)}, итог скажет код")
    if action_chain.runs_as_chain(invalid.salvage):  # повтор не помог - вереница с планом кода (ADR-0165 §3)
        start_chain(engine, turn, Command(expression=expression or Expression()), invalid.salvage, snap)
        turn.reason = f"chain_salvaged:{why}"[:60]
        return None
    results = await engine._execute(turn, invalid.salvage, snap)
    if engine._stale(turn, "results"):
        return None
    turn.expression = command_face(expression, results, turn.text, earlier=turn.expression, wake_words=turn.wake_words)
    read = not last and any(r.cls == _QUERY for r in results)
    more = query_more(engine, turn, results) if read else None
    if more is not None:
        log.warning(f"{LOG_MARK} невалидная команда {why}: спасённый query {[r.tool for r in turn.queried]} → данные "
                    f"модели, ещё итерация turn={turn.turn_id}")
        return more
    turn.stage, turn.status, turn.reason = "done", "done", f"invalid_salvaged:{why}"[:60]
    if not read:  # прочитанное, но не отданное модели - озвученный отказ памяти: его фразу уже сказал query_more
        phrase = _salvaged_phrase(engine, turn, invalid, results)
        said = engine._say(turn, phrase, None, invalid_emotion(invalid, results))
        ask_reply.question_said(engine.session, phrase, said, turn.source)  # «Скажи ещё раз?» - окно (#6125)
    return None


def invalid_emotion(invalid: Invalid, results: Sequence[ActionResult]) -> Optional[str]:
    """Эмоция фразы кода после нарушения: провал исполненного — грустно; исполнять было нечего — грустно («не понял»),
    кроме нарушений, где ничего не провалилось (``knowledge.CALM_VIOLATIONS``: ответ лицом, анимацией или earcon без
    слов — «Угу, я тут.» звучало с ``sad``)."""
    emotion = outcome_emotion(results)  # провал - sad, вопрос тула - эмоция вопроса
    if emotion is not None:
        return emotion
    return None if results or invalid.reason in kn.CALM_VIOLATIONS else "sad"


def _salvaged_phrase(engine: "TurnEngine", turn: _Turn, invalid: Invalid, results: Sequence[ActionResult]) -> str:
    """Фраза кода после невалидной команды: об исходе исполненного; успех звука молчит (звук сам себе доказательство) -
    тишина честна. Спасённый ``query`` на последней итерации - его данные читать некому, говорит код по ним
    (:func:`query_fallback`: «что у тебя в библиотеке?» не молчит). Исполнять было нечего или исполненного не
    слышно, а человек ждёт слов (:func:`words_owed`: голая анимация) - фраза причины
    (``INVALID_COMMAND_PHRASES``), не молчание."""
    said = outcome_phrase(results) if results else None
    queried = [r for r in results if r.cls == _QUERY]
    if queried:
        return " ".join(text for text in (said, query_fallback(queried)) if text)
    snap = engine.session.snapshot
    salvage = Command(actions=tuple(invalid.salvage))
    if said or (results and not words_owed(snap, turn.text, salvage, turn.wake_words)
                and invalid.reason != kn.VIOLATION_SPEECH_ASKED):
        return said or ""
    if invalid.reason == kn.VIOLATION_MUSIC_PROMISE:
        unasked = start_unasked(invalid, turn.text)
        return engine._pick(music_promise_key(turn.music_stopped, snap.music_playing, unasked))
    if invalid.reason == kn.VIOLATION_VOICE_PROMISE:
        return engine._pick(kn.VOICE_PROMISE_PHRASE)
    if invalid.reason == kn.VIOLATION_SEARCH_PROMISE:
        return search_promise_phrase(engine, turn)
    return engine._pick(kn.INVALID_COMMAND_PHRASES.get(invalid.reason, kn.INVALID_COMMAND_PHRASE))


def search_promise_phrase(engine: "TurnEngine", turn: _Turn) -> str:
    """Фраза кода после обещания поискать без тула и после повтора (#4314, n907): поиск в этом ходе был - ответ по его
    данным (:func:`query_fallback`), а не «поищу ещё»; не было - честное «поиск я не запускал»."""
    searched = [r for r in turn.queried if r.tool in kn.SEARCH_PROMISE_TOOLS]
    return query_fallback(searched) if searched else engine._pick(kn.SEARCH_PROMISE_PHRASE)


def music_promise_key(stopped: bool, playing: bool, unasked: bool = False) -> str:
    """Ключ фразы кода после обещания действия с музыкой без тула и после повтора (ADR-0148: об исходе говорит
    код по событию владельца, а не слова модели): ход сам выключил музыку (``_Turn.music_stopped``, исход ``done`` стоп-тула)
    - «Музыку я уже выключил.»; музыка не играет (снимок сессии) - «Сейчас музыка не играет.»; играет, а обещание не
    исполнено - «Сделать с музыкой ничего не получилось…». Стоп хода сильнее снимка: снимок плеера приходит позже стопа.
    ``unasked`` (:func:`start_unasked`): модель сама пообещала включить музыку, человек о музыке не говорил, и она не
    играет - состояние плеера тут ответ не на тот вопрос, звучит общая фраза ``INVALID_COMMAND_PHRASE``."""
    state = "stopped" if stopped else "playing" if playing else "silent"
    if state == "silent" and unasked:
        return kn.INVALID_COMMAND_PHRASE
    return kn.MUSIC_PROMISE_PHRASES[state]


def start_unasked(invalid: Invalid, text: str) -> bool:
    """Обещание только ВКЛЮЧИТЬ музыку, о которой человек в реплике не говорил (rob_box_project#5538, п.2). Живой ход
    12.12.2026: на «расскажи, что ты умеешь» модель сказала «ещё я включаю музыку», повторы кончились, и код ответил
    «Сейчас музыка не играет» - про музыку никто не спрашивал. Вид обещания - из нарушения, не из слов модели: тулы,
    что его исполнили бы (``Violation.allowed``), все из вида ``start``; человек музыку не называл
    (``tools_view.music_asked``). Обещания стопа и громкости сюда не входят: «сделаю потише» при молчащем плеере
    по-прежнему получает правду о состоянии (n709), как и любое обещание на реплику о музыке."""
    keeps = {tool for violation in invalid.all if violation.reason == kn.VIOLATION_MUSIC_PROMISE
             for tool in violation.allowed}
    only_start = bool(keeps) and keeps <= set(kn.MUSIC_PROMISES["start"].tools)
    return only_start and not music_asked(text)


def robot_owed(snapshot: SessionSnapshot, turn: "_Turn", cmd: Command) -> bool:
    """Человек в чате просит сделать это РОБОТОМ (``tools_view.robot_asked``: «покекай роботом», «через робота»,
    «вслух» — и реплика не справка: «Как управлять роботом?», «найди, что пишет народ», «расскажи про народ» — ответ в
    чат, решение Шифу 28.10), а команда на роботе ничего не
    делает — только текст в чат («Покекал: глазами поводил, повертелся» без единого
    тула; «через робота» текстом в чат вместо ``say_aloud``). Решает код по словам ЧЕЛОВЕКА и по структуре команды, а
    не по тексту ответа модели: в команде нет действий, выступления и лица, и прошлые итерации хода на роботе тоже
    ничего не исполнили (``_Turn.acted``; прочитанный ``query`` — не действие: «прочитай вслух, который час» после
    ``get_current_time`` ждёт ``say_aloud``). Только агент с текстовым каналом (чат): у Личности речь и есть голос
    робота."""
    if snapshot.agent != kn.TEXT_CHANNEL_AGENT or turn.pickup or turn.acted:
        return False
    face = cmd.expression
    if cmd.actions or cmd.perform is not None or cmd.passed or shows(face.emotion, face.gesture, face.face):
        return False
    return robot_asked(turn.text, turn.wake_words)


def owed_reason(snapshot: SessionSnapshot, turn: "_Turn", cmd: Command, names: Collection[str] = ()) -> str:
    """Ответ модели не тот, что ждёт человек, — причина нарушения (:data:`_OWED`), иначе «»: ответ о каталоге
    звуков/голосов без его данных (:func:`catalog_owed` — раньше общего молчания: после повтора код сам читает тул
    каталога, а не говорит «я на связи»), голый неслышимый ответ на адресованную реплику (:func:`words_owed`; и подхват
    бэклога), звук без слов на вопрос после чтения (:func:`sound_owed`), только текст в чат на просьбу сделать роботом
    (:func:`robot_owed`), обращение к неподтверждённому собеседнику чужим именем (``names`` - ключи из
    :func:`foreign_keys`), «тишина» под играющей музыкой без стопа (:func:`stop_claim_false`) или утверждение о
    состоянии подсистемы робота без данных о ней (:func:`unbacked_claims`)."""
    # каталог раньше silent_answer (#5104): у молчания в ``_OWED`` нет ``reads``, и сальваж не читал тул каталога
    catalog = catalog_owed(snapshot, turn, cmd)
    if catalog:
        return catalog
    silent = words_owed(snapshot, turn.text, cmd, turn.wake_words) or read_owed(snapshot, turn, cmd)
    if silent:
        return kn.VIOLATION_SILENT_ANSWER
    if known_voice_registers(turn_speaker(snapshot, turn), turn.text, cmd.actions, wake_words=turn.wake_words):
        return kn.VIOLATION_KNOWN_VOICE_REGISTER
    if sound_owed(snapshot, turn, cmd):
        return kn.VIOLATION_SOUND_ANSWER
    if robot_owed(snapshot, turn, cmd):
        return kn.VIOLATION_REMOTE_OWED
    if foreign_name.offending(cmd, names):
        return kn.VIOLATION_FOREIGN_NAME
    if stop_claim_false(snapshot, turn, cmd):
        return kn.VIOLATION_MUSIC_PROMISE
    return kn.VIOLATION_STATE_CLAIM if unbacked_claims(snapshot.agent, turn, cmd) else ""


def greeted_name(snap: SessionSnapshot, source: str) -> str:
    """Имя, которым робот только что поприветствовал человека по лицу, если ход - ответ на это приветствие (кадр
    ``GreetingReply``, ``speaker_adapter.greeting_frame``); иначе ``""``."""
    frame = snap.top("GreetingReply") if source == GREETING_REPLY else None
    return str(frame.payload.get("name") or "").strip() if frame is not None else ""


def greeting_sections(sections: Dict[str, Any], snap: SessionSnapshot, greeted: str) -> Dict[str, Any]:
    """Разделы хода-ответа на приветствие при встрече: собеседник - тот, кого робот поприветствовал по лицу (слово
    Шифу 15.12.2026, TG 11:18Z, на вопрос «передавать модели имя того, кого робот узнал по лицу, в ответе на
    приветствие»: «если это улучшит систему, то да»). Робот только что назвал человека по имени вслух, человек ответил
    в окне приветствия - раздел ``speaker`` получает это имя как подтверждённое; раньше было «голос без имени», и модель
    не знала, кому отвечает. Голос уверенно назвал другого - раздел как был: голос не перебивается. Не ответ на
    приветствие - разделы как были."""
    if not greeted:
        return sections
    block = dict(sections.get("speaker") or speaker_block(snap.speaker))
    voice = str(block.get("name") or "") if block.get("name_state") == NAME_CONFIRMED else ""
    if voice and voice.lower() != greeted.lower():
        return sections
    return {**sections, "speaker": {**block, "name": greeted, "name_state": NAME_CONFIRMED}}


def turn_speaker(snapshot: SessionSnapshot, turn: "_Turn") -> Optional[SpeakerRef]:
    """Собеседник хода: при подхвате - автор фразы (``_Turn.speaker``), иначе собеседник сессии."""
    return turn.speaker if turn.speaker is not None else snapshot.speaker


def stop_claim_false(snapshot: SessionSnapshot, turn: "_Turn", cmd: Command) -> bool:
    """Речь команды утверждает, что музыку выключили или стало тихо (``words.music_stop_claimed``), а музыка играет
    (М11 n712: «Тишина. Борису больше не мешаем.» без стоп-тула, музыка играла дальше). Решает код по СОСТОЯНИЮ
    (ADR-0148): снимок плеера говорит «играет» (``SessionSnapshot.music_playing``), ход музыку не выключал
    (``_Turn.music_stopped``, стоп-тул среди исполненных ``_Turn.acted``), и в самой команде стоп-тула нет. После
    стопа и без музыки те же слова - правда, нарушения нет."""
    if not snapshot.music_playing or turn.music_stopped or not cmd.speech:
        return False
    if any(kn.stops_music(a.tool, a.args) for a in (*cmd.actions, *turn.acted)):
        return False
    return music_stop_claimed(cmd.speech)


def unbacked_claims(agent: str, turn: "_Turn", cmd: Command) -> Tuple[str, ...]:
    """Подсистемы, о состоянии которых речь команды утверждает без данных (``state_claim``): опора - то, что модель
    видела, - ``recent_actions`` снимка хода (``_Turn.seen``) и исходы ``query`` этого хода (``_Turn.queried``)."""
    return state_claim.offending(agent, cmd, state_claim.evidence((*turn.seen, *turn.queried)))


def foreign_keys(window: Sequence[Any], turn: "_Turn", cmd: Command, snapshot: SessionSnapshot) -> FrozenSet[str]:
    """Имена, которыми нельзя обращаться к собеседнику хода: собеседник неподтверждён
    (:func:`foreign_name.unconfirmed`), а имена, которые модель видела в разговоре, - авторы реплик окна, подхвата и
    фона, лица в кадре из прочитанного в ходе (:func:`foreign_name.face_names`, #4388); ключи -
    :func:`foreign_name.name_keys`. У подтверждённого собеседника чужие имена лиц тоже запрещены: его имя даёт профиль,
    не камера.
    Не считаются названные самим человеком в этой реплике и им же в ``register_speaker`` команды: «меня зовут Гриша» -
    ответ «Понял, Гриша» честен; и имя, которым робот сам только что поприветствовал собеседника, узнав по лицу
    (``_Turn.greeted``: ход - ответ на это приветствие).
    Лица в кадре берутся и без снимка собеседника (:func:`foreign_name.named`: фраза без биометрии - инъекция, первая
    после рестарта): лицо в кадре не говорящий, пока голос не подтвердил имя (#4388, живой 05.11). Ход по приезде -
    своё правило (:func:`stop_foreign_keys`)."""
    speaker = snapshot.speaker
    seen = list(foreign_name.face_names((*turn.seen, *turn.queried)))
    if turn.source == kn.STOP_SOURCE:
        return stop_foreign_keys(window, seen)
    if foreign_name.named(speaker):
        return foreign_name.name_keys(seen) - foreign_name.name_keys([speaker.name])
    if foreign_name.unconfirmed(speaker):
        seen += [e.speaker for e in window if e.role == USER] + [who for who, _ in turn.heard]
        seen += [str(p.get("who") or "") for p in (*turn.recent, *turn.background)]
    said = [turn.text, *(text for _who, text in turn.heard), turn.greeted]
    said += [str(a.args.get("name") or "") for a in cmd.actions if a.tool == "register_speaker"]
    return foreign_name.name_keys(seen) - foreign_name.name_keys(said)


def stop_foreign_keys(window: Sequence[Any], faces: Sequence[str]) -> FrozenSet[str]:
    """Чужие имена хода по приезде (``knowledge.STOP_SOURCE``, rob_box_project#6270): говорящего нет - робот приехал и
    говорит первым с теми, кто перед ним, а собеседник хода по правам - тот, кто дал поручение, и он остался там, где его
    дал. Лица в кадре (``faces``, узнанные камерой) и есть те, к кому робот приехал: их именами звать можно - так велит
    правило ``stop`` («by a name only when the camera data gives that name»). Нельзя - именами из разговора (авторы
    реплик окна), если этого человека нет в кадре. Стенд HIL 19.12.2026 02:51Z: в столовой лицо «Захар» с записью
    «купил газету», «Доброе утро, Захар!» страж вырезал как обращение к неподтверждённому собеседнику."""
    authors = [entry.speaker for entry in window if entry.role == USER]
    return foreign_name.name_keys(authors) - foreign_name.name_keys(faces)


@dataclass(frozen=True)
class _Owed:
    """Нарушение «ответ не тот, что ждут» (ADR-0148 п.2: валидатор с понятной ошибкой): ``hint`` — подсказка модели,
    ``what`` — что в логе, ``keeps_words`` — после повтора слова модели уходят как есть, а код говорит рядом факт
    (фраза ``INVALID_COMMAND_PHRASES``), а не вместо них; ``reads`` — после повтора код сам читает этот тул вместо
    действий команды и говорит по его данным (``_salvaged_phrase`` → ``query_fallback``)."""

    hint: str
    what: str
    keeps_words: bool = False
    reads: str = ""


#: Голый неслышимый ответ на адресованную реплику: слов модели нет — говорит код. Текст в чат на просьбу
#: сделать роботом: слова модели — её ответ, их не подменяем (промах признака на справке не теряет ответ), а факт «на роботе ничего не сделал» говорит код рядом.
_OWED: Mapping[str, _Owed] = {
    kn.VIOLATION_SILENT_ANSWER: _Owed(kn.SILENT_ANSWER_HINT, "без слов на адресованную реплику"),
    kn.VIOLATION_REMOTE_OWED: _Owed(kn.REMOTE_OWED_HINT, "только текст в чат на просьбу сделать роботом",
                                    keeps_words=True),
    kn.VIOLATION_FOREIGN_NAME: _Owed(kn.FOREIGN_NAME_HINT, "обращение к неподтверждённому собеседнику чужим именем"),
    kn.VIOLATION_KNOWN_VOICE_REGISTER: _Owed(kn.KNOWN_VOICE_REGISTER_HINT,
                                             "регистрация голоса, уже записанного под этим именем"),
    kn.VIOLATION_STATE_CLAIM: _Owed(kn.STATE_CLAIM_HINT, "утверждение о состоянии подсистемы без данных о ней"),
    kn.VIOLATION_QUERY_REPEAT: _Owed(kn.QUERY_REPEAT_HINT, "повтор чтения, уже исполненного в этом ходе"),
    kn.VIOLATION_SOUND_ANSWER: _Owed(kn.SOUND_ANSWER_HINT, "звук без слов на вопрос после чтения"),
    **{c.violation: _Owed(c.hint, c.what, reads=c.tool) for c in kn.CATALOGS.values()},
    # после повтора говорит код по состоянию (``_salvaged_phrase`` → ``music_promise_key``: «играет» - «Сделать с
    # музыкой ничего не получилось…»), ложная «Тишина» не звучит
    kn.VIOLATION_MUSIC_PROMISE: _Owed(kn.MUSIC_STOP_CLAIM_HINT, "заявлена тишина без стоп-тула, а музыка играет"),
}


def unnamed_without_retry(log: Any, turn: _Turn, cmd: Command, names: Collection[str], last: bool) -> Command:
    """Обращение по чужому имени, а вернуть команду модели нельзя (последняя итерация, повтор исчерпан): имя из речи
    вычищает код, фраза остаётся грамотной (ADR-0148). Повтор есть - команда как есть: нарушение
    :data:`kn.VIOLATION_FOREIGN_NAME` вернёт её модели (:func:`_answer_owed`)."""
    called = foreign_name.offending(cmd, names)
    if not called or retry_left(turn, last):
        return cmd
    log.warning(f"{LOG_MARK} {kn.VIOLATION_FOREIGN_NAME}: обращение {list(called)} к неподтверждённому собеседнику и "
                f"после повтора → имя вычищено из речи turn={turn.turn_id}")
    return foreign_name.unnamed(cmd, names)


def unclaimed_without_retry(log: Any, turn: _Turn, cmd: Command, agent: str, last: bool) -> Command:
    """Утверждение о состоянии подсистемы без данных (``VIOLATION_STATE_CLAIM``), а вернуть команду модели нельзя
    (последняя итерация, повтор исчерпан): код вырезает утверждение из речи и говорит рядом, о чём данных нет
    (``state_claim.unclaimed``, ADR-0148: фразу о состоянии строит код). Повтор есть - команда как есть: нарушение
    вернёт её модели (:func:`_answer_owed`)."""
    kinds = unbacked_claims(agent, turn, cmd)
    if not kinds or retry_left(turn, last):
        return cmd
    log.warning(f"{LOG_MARK} {kn.VIOLATION_STATE_CLAIM}: {list(kinds)} без данных и после повтора → утверждение "
                f"вырезано, говорит код turn={turn.turn_id}")
    return state_claim.unclaimed(cmd, kinds)


def retry_left(turn: _Turn, last: bool) -> bool:
    """Модели можно вернуть нарушение: итерация не последняя и повторов за ответ ещё не исчерпано."""
    return not last and turn.retried < kn.COMMAND_RETRIES_MAX


async def _answer_owed(engine: "TurnEngine", turn: _Turn, cmd: Command, snap: SessionSnapshot, last: bool,
                       reason: str = kn.VIOLATION_SILENT_ANSWER) -> Optional[str]:
    """Ответ не тот, что ждёт человек (ADR-0148: решает код): голый неслышимый ответ на адресованную реплику
    (``VIOLATION_SILENT_ANSWER``) или только текст в чат на просьбу сделать роботом (``VIOLATION_REMOTE_OWED``,
    :func:`robot_owed`). Повтор есть (не последняя итерация, ≤ ``COMMAND_RETRIES_MAX``) - команда не исполняется,
    модели уходит нарушение в форме ``command.explain`` (следующая итерация ``_understand``). Повтора нет: голый ответ -
    действия и лицо команды исполняются, а говорит код (:func:`_close_invalid` с этой причиной, фраза
    ``INVALID_COMMAND_PHRASES``), не молчание; текст в чат (``_Owed.keeps_words``) - слова модели уходят в чат, а рядом
    код говорит факт по исходу (на роботе ничего не исполнено), не подменяя её ответ."""
    owed = _OWED[reason]
    tools = [a.tool for a in cmd.actions] or [f"expression:{cmd.expression.emotion}"]
    if retry_left(turn, last):
        turn.retried += 1
        engine._log.warning(f"{LOG_MARK} {reason}: {tools} {owed.what} → повтор с нарушением turn={turn.turn_id}")
        return explain(Invalid(reason, owed.hint), after_query=bool(turn.queried))
    if owed.keeps_words:
        engine._log.warning(f"{LOG_MARK} {reason}: {owed.what} и после повтора → слова модели в чат, рядом факт кода "
                            f"turn={turn.turn_id}")
        turn.reason = reason
        engine._speak(turn, cmd, ())
        engine._say(turn, engine._pick(kn.INVALID_COMMAND_PHRASES[reason]))
        return None
    engine._log.warning(f"{LOG_MARK} {reason}: {tools} {owed.what} и после повтора → исполняем, говорит код "
                        f"turn={turn.turn_id}")
    # лицо команды, как и её анимация, показывается — говорит код; последняя итерация после запроса - сначала
    # повтор за словами (:func:`_push_for_words`); ответ без данных тула (``_Owed.reads``) - тул читает код сам
    salvage = (ToolCall(owed.reads),) if owed.reads else cmd.actions
    needless = known_voice_registers(turn_speaker(engine.session.snapshot, turn), turn.text, salvage,
                                     wake_words=turn.wake_words)
    salvage = tuple(a for a in salvage if all(a is not n for n in needless))  # регистрировать нечего (М13 n211)
    return await _close_invalid(engine, turn, Invalid(reason, salvage=salvage), snap, cmd.expression)


def query_fallback(results: Sequence[ActionResult]) -> str:
    """Фраза кода, когда запрос хода выполнен, а ответ модели не прошёл проверку и после повтора (решение Шифу
    23.10): по данным результата тула (:func:`query_answer`: голоса, список библиотеки), иначе общая честная
    фраза. «Нашёл ответ»
    - только когда хоть один запрос ``done``: ни одного (``rejected``/``timeout``: спасённый ``music_library list``
    отклонён) - фраза его исхода по результату (``respond.join``: «Не нашёл ответа.», «Не дождался ответа…»), а не
    «нашёл»."""
    if not any(r.status == "done" for r in results):
        failed = join(results)  # у класса query фраза есть на каждый не-done исход (rejected, timeout)
        return failed.text if failed is not None else phrases.text("query.rejected")
    return query_answer(results) or phrases.text(kn.QUERY_FALLBACK_GENERIC)


async def execute_for_speaker(ports: Ports, actions: Sequence[ToolCall], snap: SessionSnapshot,
                              now: SessionSnapshot, turn_id: str, log: Any = _LOG) -> List[ActionResult]:
    """Действия владельцам; исход ``memory_save``, который решает код, — без запроса: при смене собеседника с начала
    хода ``rejected{speaker_changed}`` (чей это факт); факт, лишь повторяющий имя ``register_speaker`` этой же
    команды (``memory.name_fact``: имя живёт в профиле голоса), - исход этой регистрации с причиной
    ``name_in_profile`` (``memory.name_outcome``): ``done`` только по ``done`` владельца голосов. Результаты — в порядке
    команды, с классом ВЫЗОВА (``respond.classed``): исполнитель клеит класс тула, а ``music_library``
    list/search/info - ``query``."""
    names = memory.name_facts(actions, snap)
    changed = {i for i, a in enumerate(actions) if i not in names and memory.speaker_changed(a, snap, now)}
    sent = [a for i, a in enumerate(actions) if i not in names and i not in changed]
    done = iter(await ports.execute(sent, snap, turn_id) if sent else [])
    results = [_by_code(turn_id, i, a, snap, "rejected", kn.SPEAKER_CHANGED_REASON) if i in changed
               else None if i in names else classed(next(done), a.args) for i, a in enumerate(actions)]
    return _settle_names(results, names, actions, snap, turn_id, log)


def _by_code(turn_id: str, i: int, call: ToolCall, snap: SessionSnapshot, status: str, reason: str) -> ActionResult:
    """Результат действия, исход которого решил код, а не владелец (:func:`execute_for_speaker`)."""
    return ActionResult(f"{turn_id}/{i}", snap.epoch, snap.agent, call.tool, kn.call_class(call.tool, call.args),
                        status, reason)


def _settle_names(results: List[Optional[ActionResult]], names: Mapping[int, int], actions: Sequence[ToolCall],
                  snap: SessionSnapshot, turn_id: str, log: Any) -> List[ActionResult]:
    """Факты-имена (``memory.name_facts``: факт → регистрация той же команды) получают исход своей регистрации с
    причиной ``name_in_profile`` (``memory.name_outcome``), когда исход регистрации известен."""
    for i, r in names.items():
        reg = results[r]
        results[i] = _by_code(turn_id, i, actions[i], snap, *memory.name_outcome(reg))
        log.info(f"{LOG_MARK} {actions[i].tool} {reg.status}{{{kn.NAME_IN_PROFILE_REASON}}}: факт повторяет имя "
                 f"{actions[r].tool}({actions[r].args.get('name')!r}) этой команды, исход - её "
                 f"({reg.status}{{{reg.reason or '-'}}}), владельцу памяти не отправлен: {dict(actions[i].args)} "
                 f"turn={turn_id}")
    return results  # type: ignore[return-value]  # все None заполнены: индексы фактов-имён - ключи ``names``


def action_term(actions: Sequence[ToolCall]) -> float:
    """Срок действий хода: самое долгое ожидание исполнителя (``execute.wait_s``: срок класса; у поездки - окно старта
    в ходе и весь срок тула в шаге вереницы, rob_box_project#5632) + ``ACTION_GRACE_S`` - исполнитель закроет ожидание
    сам (честный ``timeout``, обещание поездки) раньше, чем дедлайн хода (``TurnDeadline.grant``) оборвёт его «долго
    думаю». Шаг вереницы с озвучкой ждёт и её конца (``execute.end_wait_s``, rob_box_project#3868)."""
    promise = promising()
    return max(wait_s(a.tool, cls, promise) + (0.0 if promise else end_wait_s(cls, a.args))
               for a, cls in ((a, kn.call_class(a.tool, a.args)) for a in actions)) + kn.ACTION_GRACE_S


def promises_trip(actions: Sequence[ToolCall]) -> bool:
    """Ход ждёт окно старта поездки (``knowledge.LATE_SPOKEN_TOOLS``) и закроется обещанием «Еду к точке …»: шаг
    вереницы ждёт настоящий итог (``execute.full_wait``) и обещания не даёт."""
    return promising() and any(a.tool in kn.LATE_SPOKEN_TOOLS for a in actions)


def voice_trip_plan(engine: "TurnEngine", turn: _Turn, cmd: Command, runnable: Sequence[ToolCall]) -> Command:
    """Речь модели рядом с одной поездкой (``command.plans_trip``) звучит сразу, до вызова тула: это план поездки
    («Еду в деканат.»), а не слова о сделанном (rob_box_project#5789). Обещание кода «Еду к точке …» после окна
    старта тогда не звучит (:func:`unsaid_trips`) - оно уже сказано; отказ за окно старта («Не знаю точку …») и
    поздний итог («Приехал на точку …») говорит код, как раньше. Возвращает команду без сказанной речи. У агента с
    текстовым каналом речь - текст в чат рядом с фразой кода: там ничего не меняется. Поездка в этом ходе уже
    исполнена (повтор, :func:`unrepeated`) - плана нет."""
    if (engine.session.snapshot.agent == kn.TEXT_CHANNEL_AGENT or not plans_trip(cmd)
            or not any(call.tool in kn.LATE_SPOKEN_TOOLS for call in runnable)):
        return cmd
    engine._say(turn, cmd.speech, cmd.voice, cmd.expression.emotion)
    turn.trip_voiced = True
    return replace(cmd, speech=None)


def promise_observation(engine: "TurnEngine", turn: _Turn, runnable: Sequence[ToolCall]) -> None:
    """Наблюдение (``knowledge.OBSERVE_TOOL``, rob_box_project#6158): робот стоит и смотрит до минуты, ответ модели -
    после данных. До вызова код говорит обещание «Понаблюдаю.» (``knowledge.OBSERVE_PROMISE``) - промежуточная фраза
    хода «Секунду, думаю.» тогда не звучит (:func:`progress_due`: ход уже сказал). В тишине (В4) - молча."""
    if not any(call.tool == kn.OBSERVE_TOOL for call in runnable) or engine.session.snapshot.top("Silence") is not None:
        return
    engine._say(turn, phrases.text(kn.OBSERVE_PROMISE))


def unsaid_trips(turn: _Turn, results: Sequence[ActionResult]) -> Sequence[ActionResult]:
    """Исходы без обещания поездки (``pending`` тула ``LATE_SPOKEN_TOOLS``), которое ход уже сказал речью модели
    (``_Turn.trip_voiced``): «Еду в деканат.» и следом «Еду к точке деканат.» - одно и то же дважды. Речь модели
    прозвучала - значит, и простой успех тихого действия рядом молчит, как рядом с любой звучащей речью
    (``respond.audible``)."""
    if not turn.trip_voiced:
        return results
    return [r for r in audible(results, True) if not (r.status == "pending" and r.tool in kn.LATE_SPOKEN_TOOLS)]


def close_passed(engine: "TurnEngine", turn: _Turn, cmd: Command) -> None:
    """Модель выбрала промолчать (``passed``). Решение Шифу 22.10: на адресованную реплику (вейк, окно ответа,
    Telegram) молчать нельзя — код мычит; ``passed`` из бэклога (подхват накопленного) — тихо."""
    turn.reason = "passed"
    engine._log.info(f"{LOG_MARK} passed={cmd.passed} addressed={not may_pass(turn)}")
    if voices_passed(may_pass(turn), engine.session.snapshot):
        engine._say(turn, engine._pick(kn.PASSED_ADDRESSED_PHRASE))


def request_ref(turn: _Turn, ref: Optional[str]) -> str:
    """``turn_id`` запросов к владельцам: свой у шага вереницы (``<ход>/c<k>``), иначе - ход."""
    return ref or turn.turn_id


async def settle(engine: "TurnEngine") -> None:
    """Дождаться всех идущих верениц движка (тесты, сухой стенд): ход закрыт после фразы плана, шаги идут дальше."""
    import asyncio  # noqa: PLC0415 — asyncio тянет socket: импорт пакета чистый (test_purity)

    while engine.chains:
        await asyncio.gather(*tuple(engine.chains), return_exceptions=True)


def command_tools(result: Any) -> List[str]:
    """Имена тулов команды модели для события ``command`` (лента «что в голове у робота», rob_box_project#5895):
    без аргументов - параметры тулов могут нести лишнее; у невалидной команды действий нет - пусто."""
    return [call.tool for call in getattr(result, "actions", ())]


def command_perform(result: Any) -> Dict[str, Any]:
    """Поле ``perform`` события ``command`` - вид выступления команды (``knowledge.PERFORM_KINDS``: песня, рэп,
    сказка, стих). Выступление уходит владельцу (:func:`hand_perform`) мимо событий ``action`` и ``speech``, и экран
    «ГОЛОВА» показывал поющего робота как «ДЕЛАЕТ: без действий» (мостик `vector4`, 19.12.2026 16:57Z,
    rob_box_project#6270). Выступления в команде нет или ответ модели невалиден - поля нет."""
    perform = getattr(result, "perform", None)
    return {"perform": perform.kind} if perform is not None else {}


def start_chain(engine: "TurnEngine", turn: _Turn, cmd: Command, actions: Sequence[ToolCall],
                snap: SessionSnapshot) -> None:
    """Вереница (ADR-0165 §3): фраза плана - речь модели, если она есть и ничего не утверждает сделанным, иначе план
    кода; ход на этом закрыт (новые реплики принимаются), шаги идут задачей :func:`run_chain`. План звучит сразу, а у
    вереницы задания оператора с первой поездкой - после окна старта, если шаг не отказал (:func:`open_plan`).
    Вереница за лимитом своего типа задачи не начинается - фраза кода (§5)."""
    import asyncio  # noqa: PLC0415 — asyncio тянет socket: импорт пакета чистый (test_purity)

    chain = action_chain.chain_of(actions)
    turn.stage, turn.status, turn.reason = "done", "done", turn.reason or "chain"
    turn.expression = command_face(cmd.expression, (), turn.text, earlier=turn.expression, wake_words=turn.wake_words)
    if action_chain.over_limit(chain):
        engine._log.warning(f"{LOG_MARK} вереница за лимитом {chain.task}: шагов {len(chain.steps)}, поездок "
                            f"{chain.trips} - не начинается turn={turn.turn_id}")
        engine._say(turn, phrases.text(kn.CHAIN_TOO_LONG_PHRASE), None, "sad")
        return
    source, text = action_chain.plan(chain, cmd.speech)
    stops = sum(1 for s in chain.steps if s.call.say)
    briefs = sum(1 for s in chain.steps if s.call.then)
    engine._log.info(f"{LOG_MARK} вереница {chain.task}: шагов {len(chain.steps)}, оценка {chain.estimate_s:.0f} с, "
                     f"план {source} {action_chain.describe(chain)}"
                     f"{f', реплик остановок {stops}' if stops else ''}"
                     f"{f', поручений по приезде {briefs}' if briefs else ''} turn={turn.turn_id}")
    chain_run = goal_run(turn, cmd)
    if chain_run.goal is not None:
        engine._log.info(f"{LOG_MARK} вереница с целью: {chain_run.goal.kind} {chain_run.goal.target}"
                         f"{f' ({chain_run.goal.item})' if chain_run.goal.item else ''}, {goal_count(chain_run)}"
                         f" turn={turn.turn_id}")
    done = chain_run.done if chain_run.goal is not None else None
    open_plan(engine, chain_run, chain, ChainPlan(text, cmd.voice, cmd.expression.emotion, chain_run.goal, done))
    task = asyncio.ensure_future(run_chain(engine, chain_run, chain, snap))
    engine.chains[task] = chain_run
    task.add_done_callback(lambda done: chain_over(engine, done))


def chain_steps(chain: "action_chain.Chain") -> List[str]:
    """Шаги вереницы для события ``chain`` (лента «что в голове у робота», rob_box_project#5895): имя точки шага, у
    шага без точки - имя тула. Без аргументов."""
    return [action_chain.step_label(step.call) or step.call.tool for step in chain.steps]


def open_plan(engine: "TurnEngine", chain_run: "ChainRun", chain: "action_chain.Chain", plan: "ChainPlan") -> None:
    """Фраза плана вереницы в начале (:func:`start_chain`): звучит сразу; у вереницы, чей план ждёт окно старта
    первого шага (:func:`holds_plan`), - откладывается до :func:`release_plan`."""
    if not holds_plan(chain_run.turn, chain):
        voice_plan(engine, chain_run.turn, chain, plan)
        return
    chain_run.plan = plan
    engine._log.info(f"{LOG_MARK} вереница задания оператора: план ждёт окно старта {chain.steps[0].call.tool} "
                     f"{kn.TRIP_START_WINDOW_S:.0f} с turn={chain_run.turn.turn_id}")


def holds_plan(turn: _Turn, chain: "action_chain.Chain") -> bool:
    """План ждёт окно старта первого шага (``knowledge.CHAIN_PLAN_HOLD_TOOLS``): вереница задания оператора - её итог
    молчит (``knowledge.CHAIN_QUIET_SOURCES``), и немедленный отказ никто бы не поправил, - а первый шаг - поездка к
    цели, подъезд или слежение. У ходов людей план звучит сразу (rob_box_project#5789)."""
    return (turn.source in kn.CHAIN_QUIET_SOURCES and bool(chain.steps)
            and chain.steps[0].call.tool in kn.CHAIN_PLAN_HOLD_TOOLS)


def voice_plan(engine: "TurnEngine", turn: _Turn, chain: "action_chain.Chain", plan: "ChainPlan") -> None:
    """Фраза плана владельцу речи и событие ``plan`` вереницы (лента «что в голове у робота»)."""
    engine._say(turn, plan.text, plan.voice, plan.emotion)
    chain_event(engine, turn, "plan", plan.text, task=chain.task, steps=chain_steps(chain),
                **goal_data(plan.goal, plan.done))


def release_plan(engine: "TurnEngine", chain_run: "ChainRun", chain: "action_chain.Chain", refused: bool) -> None:
    """План, что ждал окно старта первого шага (:func:`_opening_step`): звучит, если шаг за окно не отказал
    (``refused``), вереницу не погасили (:func:`_halted`) и не тишина (В4); иначе - строка журнала и событие
    ``plan`` без слов: обещать уже нечего, что не вышло - знают итог вереницы и ход продолжения задания."""
    plan, chain_run.plan = chain_run.plan, None
    if plan is None:
        return
    turn = chain_run.turn
    unsaid = refused or _halted(engine, chain_run) or engine.session.snapshot.top("Silence") is not None
    engine._log.info(f"{LOG_MARK} вереница задания оператора: план {'не звучит' if unsaid else 'звучит'} после "
                     f"окна старта{' - первый шаг отказал' if refused else ''} turn={turn.turn_id}")
    if unsaid:
        chain_event(engine, turn, "plan", "", task=chain.task, steps=chain_steps(chain),
                    **goal_data(plan.goal, plan.done))
        return
    voice_plan(engine, turn, chain, plan)


def chain_event(engine: "TurnEngine", turn: _Turn, phase: str, text: str = "", **data: Any) -> None:
    """Событие вереницы в события хода (``TurnEngine._events``; rob_box_project#5895): ``plan`` - план и шаги,
    ``step`` - шаг кончился (его номер, тул, точка, статус), ``end`` - итог (статусы шагов, погасили ли, вышел ли
    срок; ``text`` - фраза итога). Только имена тулов и точек: параметры тулов в ленту не идут."""
    engine._event("chain", turn, text=text, data={"phase": phase, **data})


def chain_over(engine: "TurnEngine", done: Any) -> None:
    """Задача вереницы кончилась: снять её с учёта. Упала (ошибка кода в шаге или в ходе остановки) - строка в
    журнал: задачу никто не ждёт, и без строки маршрут оборвался бы без следа."""
    engine.chains.pop(done, None)
    if not done.cancelled() and done.exception() is not None:
        engine._log.error(f"{LOG_MARK} вереница упала: {done.exception()!r}")


# --- цель маршрута (rob_box_project#6270) ----------------------------------------------------------------------------


def note_goal_done(turn: "_Turn", cmd: Command) -> None:
    """Сделанное по цели маршрута в этом ходе (``Command.goal_done``): наибольшее за итерации хода - запрос данных и
    ответ по ним говорят об одном и том же, а не складываются."""
    turn.goal_done = max(turn.goal_done, cmd.goal_done or 0)


def goal_running(engine: "TurnEngine") -> bool:
    """Идёт вереница с целью: ход может отметить сделанное по ней (``Form.goal_done``)."""
    return any(run.goal is not None for run in engine.chains.values())


def goal_note(chain_run: "ChainRun") -> str:
    """Пометка кода о цели вереницы (``knowledge.GOAL_NOTE``) - в конце реплики хода на остановке и ответа людей там:
    модель видит, что и сколько уже сделано. Цели нет - ``""``."""
    goal = chain_run.goal
    if goal is None:
        return ""
    item = f" ({goal.item})" if goal.item else ""
    return " " + kn.GOAL_NOTE.format(verb=kn.GOAL_VERBS[goal.kind], target=goal.target, item=item,
                                     done=chain_run.done)


def goal_count(chain_run: "ChainRun") -> str:
    """«сделано 3 из 5» для строк журнала; цели нет - ``""``."""
    return f"сделано {chain_run.done} из {chain_run.goal.target}" if chain_run.goal is not None else ""


def count_goal(engine: "TurnEngine", chain_run: "ChainRun", turn: "_Turn") -> None:
    """Сделанное ходом (``_Turn.goal_done``: ход по приезде, ответ людей на остановке) - к счёту вереницы с целью:
    строка журнала и событие ``chain`` с фазой ``goal`` (лента мостика: «продано 2 из 5»). Без цели или без
    сделанного - ничего."""
    goal = chain_run.goal
    if goal is None or not turn.goal_done:
        return
    chain_run.done += turn.goal_done
    engine._log.info(f"{LOG_MARK} цель маршрута: +{turn.goal_done}, {goal_count(chain_run)} turn={turn.turn_id} "
                     f"вереница={chain_run.turn.turn_id}")
    chain_event(engine, chain_run.turn, "goal", **goal_data(goal, chain_run.done))


def passes_by(chain_run: "ChainRun", chain: "action_chain.Chain", k: int) -> bool:
    """Шаг ``k`` вереницы - мимо: цель выполнена, а это остановка со словами или поручением по приезде (там снова
    предлагали бы). Последний шаг едет всегда - это дорога обратно или последняя точка плана."""
    goal, step = chain_run.goal, chain.steps[k]
    met = goal is not None and chain_run.done >= goal.target
    return met and bool(step.call.then or step.call.say) and k < len(chain.steps) - 1


def goal_result(chain_run: "ChainRun") -> str:
    """Итог цели (``knowledge.GOAL_RESULT_PHRASES``): «Продано 4 из 5.»; цели нет - ``""``."""
    goal = chain_run.goal
    if goal is None:
        return ""
    return phrases.text(kn.GOAL_RESULT_PHRASES[goal.kind], done=chain_run.done, target=goal.target)


def goal_data(goal: Optional[Goal], done: Optional[int] = None) -> Dict[str, Any]:
    """Цель для события ``chain`` (лента мостика): ``{"goal": {kind, target, item[, done]}}``; цели нет - пусто."""
    if goal is None:
        return {}
    data: Dict[str, Any] = {"kind": goal.kind, "target": goal.target, "item": goal.item}
    if done is not None:
        data["done"] = done
    return {"goal": data}


def goal_run(turn: _Turn, cmd: Command) -> "ChainRun":
    """Идущая вереница хода (:func:`start_chain`). У хода «куда ещё» (``_Turn.goal_from``, :func:`more_goal`) - с
    целью, счётом и местами вереницы, которую он продолжает (поле ``goal`` его команды не в счёт: цель уже идёт), и
    та отмечена отдавшей цель (``ChainRun.handed``); у остальных - с целью команды."""
    prev = turn.goal_from
    if prev is None:
        return ChainRun(turn, goal=cmd.goal)
    prev.handed = True
    return ChainRun(turn, goal=prev.goal, done=prev.done, visited=prev.visited, goal_round=prev.goal_round + 1)


def visit(chain_run: "ChainRun", step: "action_chain.Step", arrived: bool, place: Optional[str] = None) -> None:
    """Место шага - в места вереницы (``ChainRun.visited``, их видит ход «куда ещё»): робот приехал, у шага есть имя
    места (``place``, :func:`stop_place`; не дано - имя точки шага) и дело там - реплика или поручение по приезде.
    Дорога обратно местом не считается."""
    place = action_chain.step_label(step.call) if place is None else place
    if arrived and place and (step.call.say or step.call.then) and place not in chain_run.visited:
        chain_run.visited += (place,)


def stop_place(chain: "action_chain.Chain", k: int) -> str:
    """Имя места остановки шага ``k``: имя точки шага, а у поворота на месте (``knowledge.TURN_IN_PLACE_TOOLS``: «на
    точке развернись к гостям» - шаг после поездки, правило ``tour``) - имя ближайшей поездки перед ним. Нет имени -
    ``""`` (поездка по координатам): пометка хода скажет ``knowledge.STOP_PLACE_UNNAMED``."""
    for step in reversed(chain.steps[:k + 1]):
        label = action_chain.step_label(step.call)
        if label or step.call.tool not in kn.TURN_IN_PLACE_TOOLS:
            return label
    return ""


def goal_turn_at(chain: "action_chain.Chain") -> int:
    """Где вереница спросит «куда ещё» (:func:`more_goal`): перед последним шагом, когда это дорога обратно (поездка
    без реплики и поручения), - иначе после последнего шага (``len(chain.steps)``)."""
    last = chain.steps[-1].call if chain.steps else None
    back = last is not None and last.tool in kn.GOAL_BACK_TOOLS and not (last.say or last.then)
    return len(chain.steps) - 1 if back else len(chain.steps)


def goal_goes_on(engine: "TurnEngine", chain_run: "ChainRun", chain: "action_chain.Chain",
                 outcomes: Sequence["action_chain.StepOutcome"]) -> bool:
    """Спросить ли «куда ещё» (:func:`more_goal`): у вереницы цель, и она не выполнена; ходов «куда ещё» на эту цель
    меньше ``knowledge.GOAL_ROUNDS_MAX``; шаги до сих пор сделаны (провал поездки, пропуск - нет); вереницу не гасили
    и срок не вышел; не тишина; и это не задание оператора - у него своё продолжение (:func:`continue_task`)."""
    goal = chain_run.goal
    return (goal is not None and chain_run.done < goal.target and chain_run.goal_round < kn.GOAL_ROUNDS_MAX
            and all(o.status in ("done", "pending") for o in outcomes) and chain_run.stop_epoch is None
            and not _halted(engine, chain_run) and not _chain_overdue(engine, chain_run.turn, chain)
            and engine.session.snapshot.top("Silence") is None and chain_run.turn.source not in kn.TASK_SOURCES)


def more_note(chain_run: "ChainRun", chain: "action_chain.Chain", known: Optional[Sequence[str]] = None) -> str:
    """Реплика хода «куда ещё» - пометка кода ``knowledge.GOAL_MORE_NOTE``: цель, сколько сделано, где уже был, где
    ещё не был (точки карты ``known`` без посещённых и без дороги обратно, :func:`fresh_places`) и куда обратно (имя
    точки дороги обратно из плана, :func:`goal_turn_at`)."""
    goal = chain_run.goal
    back = action_chain.step_label(chain.steps[-1].call) if goal_turn_at(chain) < len(chain.steps) else ""
    fresh = fresh_places(known, chain_run.visited, back)
    return kn.GOAL_MORE_NOTE.format(verb=kn.GOAL_VERBS[goal.kind], target=goal.target,
                                    item=f" ({goal.item})" if goal.item else "", done=chain_run.done,
                                    places=", ".join(chain_run.visited) or kn.GOAL_MORE_NOWHERE,
                                    fresh=kn.GOAL_MORE_FRESH.format(places=", ".join(fresh)) if fresh else "",
                                    back=kn.GOAL_MORE_BACK.format(place=back) if back else "")


def fresh_places(known: Optional[Sequence[str]], visited: Sequence[str], back: str) -> Tuple[str, ...]:
    """Точки карты, где робот ещё не был: реестр ``known`` (:func:`known_waypoints`; ``None`` - неизвестен, пусто) без
    посещённых мест и без дороги обратно, в порядке реестра, не больше ``knowledge.GOAL_MORE_FRESH_MAX``."""
    skip = {*visited, back}
    return tuple(place for place in (known or ()) if place not in skip)[:kn.GOAL_MORE_FRESH_MAX]


async def more_goal(engine: "TurnEngine", chain_run: "ChainRun", chain: "action_chain.Chain",
                    outcomes: Sequence["action_chain.StepOutcome"], k: Optional[int]) -> bool:
    """Ход «куда ещё» (``knowledge.GOAL_SOURCE``, rob_box_project#6270 шаг 2б): места плана кончились, а цель не
    выполнена (:func:`goal_goes_on`) - модель получает ход, в котором реплика - пометка :func:`more_note`, а не слова
    человека. Ход обычный (срок, проверка команды, запросы данных, речь), промолчать можно (больше некуда); срез тулов
    - по словам просьбы (``_Turn.task_text``), поездки едут без вопроса - их и просили. Его вереница продолжает цель
    (:func:`goal_run`) - эта кончается молча (:func:`hand_goal`, шаг ``k`` - дорога обратно - не едет). Ход сам поехал
    без вереницы - дороги обратно нет, итог - как обычно. Возвращает, кончилась ли на этом вереница."""
    if not goal_goes_on(engine, chain_run, chain, outcomes):
        return False
    parent = chain_run.turn
    turn = _Turn(engine._new_id(), parent.epoch, more_note(chain_run, chain, known_waypoints(engine._ports)),
                 kn.GOAL_SOURCE,
                 TurnDeadline(engine._deadline_s, clock=engine._clock), speaker=parent.speaker,
                 wake_words=parent.wake_words, task_text=slice_text(parent), goal_from=chain_run)
    engine._log.info(f"{LOG_MARK} цель маршрута не выполнена ({goal_count(chain_run)}): ход «куда ещё» "
                     f"{chain_run.goal_round + 1}/{kn.GOAL_ROUNDS_MAX} turn={turn.turn_id} вереница={parent.turn_id}")
    await code_turn(engine, turn, understand(engine, turn, replace(engine.session.snapshot, epoch=turn.epoch)))
    if chain_run.handed:
        hand_goal(engine, chain_run, chain, outcomes, k)
        return True
    if not any(call.tool in kn.MOTION_TOOLS for call in turn.acted):
        engine._log.info(f"{LOG_MARK} ход «куда ещё» не поехал - вереница идёт по плану turn={turn.turn_id}")
        return False
    engine._log.info(f"{LOG_MARK} ход «куда ещё» поехал сам - дороги обратно нет turn={turn.turn_id}")
    close_chain(engine, chain_run, outcomes)
    return True


def hand_goal(engine: "TurnEngine", chain_run: "ChainRun", chain: "action_chain.Chain",
              outcomes: Sequence["action_chain.StepOutcome"], k: Optional[int]) -> None:
    """Вереница отдала цель веренице хода «куда ещё» (:func:`more_goal`): её дорога обратно (шаг ``k``) не едет -
    событие ``step`` со статусом ``knowledge.GOAL_MORE_STEP``; итога нет - его скажет новая вереница: строка журнала и
    событие ``end`` без фразы с ``handed``."""
    turn = chain_run.turn
    if k is not None:
        step = chain.steps[k]
        chain_event(engine, turn, "step", n=k + 1, tool=step.call.tool, place=action_chain.step_label(step.call),
                    status=kn.GOAL_MORE_STEP)
    engine._log.info(f"{LOG_MARK} вереница отдала цель дальше ({goal_count(chain_run)}): "
                     f"{[(o.step.call.tool, o.status) for o in outcomes]} turn={turn.turn_id}")
    chain_event(engine, turn, "end", "", statuses=end_statuses(chain_run, outcomes), stopped=False, timed_out=False,
                handed=True, **goal_data(chain_run.goal, chain_run.done))


def end_statuses(chain_run: "ChainRun", outcomes: Sequence["action_chain.StepOutcome"]) -> List[str]:
    """Статусы шагов для события ``end`` в порядке плана: остановки, что вереница проехала мимо (цель выполнена,
    ``ChainRun.met``), - ``knowledge.GOAL_MET_STEP`` на своих местах, а не выпадают: номера итогов в ленте мостика
    не съезжают на следующий шаг (rob_box_project#6270, vector4 19.12.2026 09:41Z). Исходы шагов - в порядке плана
    без проеханных мимо, пропущенные (``skipped``) в них есть."""
    rest = iter([o.status for o in outcomes])
    total = len(outcomes) + len(chain_run.met)
    return [kn.GOAL_MET_STEP if k in chain_run.met else next(rest) for k in range(total)]


@dataclass(frozen=True)
class ChainPlan:
    """Фраза плана вереницы (:func:`start_chain`): текст, голос и эмоция команды."""

    text: str
    voice: Optional[str] = None
    emotion: Optional[str] = None
    #: Цель маршрута (``Command.goal``, rob_box_project#6270) - в событие ``plan`` ленты.
    goal: Optional[Goal] = None
    #: Сколько по цели уже сделано к началу вереницы: у вереницы хода «куда ещё» - счёт прежней (:func:`goal_run`), у
    #: новой цели - 0; цели нет - ``None``. Лента мостика берёт счёт из плана, а не ищет прежнюю вереницу (vector4).
    done: Optional[int] = None


@dataclass(eq=False)
class ChainRun:
    """Идущая вереница движка (ADR-0165 §6): ход её плана (его эпоха - эпоха вереницы) и эпоха стопа Tier-1, что её
    погасил (``None`` - не гасили). Эпоха сессии ушла от эпохи хода без стопа (новая сессия, сброс окна) - вереница
    тоже погашена, но итог не звучит."""

    turn: _Turn
    stop_epoch: Optional[int] = None
    #: Ходы людей, пока вереница идёт (:func:`heard_by_chains`): сколько началось, сколько кончилось и реплики
    #: (``speech_id``) последнего кончившегося. По ним вереница на остановке знает, что ей отвечают
    #: (:func:`reply_at_stop`).
    begun: int = 0
    ended: int = 0
    answered: Tuple[str, ...] = ()
    #: Фраза плана, что ждёт окно старта первого шага (:func:`open_plan`); прозвучала или снята - ``None``.
    plan: Optional[ChainPlan] = None
    #: Цель маршрута (``Command.goal``, rob_box_project#6270) и сколько по ней сделано (:func:`count_goal`).
    goal: Optional[Goal] = None
    done: int = 0
    #: Места, где робот что-то делал (:func:`visit`), - у вереницы хода «куда ещё» с местами прежних (:func:`goal_run`).
    visited: Tuple[str, ...] = ()
    #: Сколько ходов «куда ещё» было на эту цель до вереницы (:func:`more_goal`); у вереницы просьбы - 0.
    goal_round: int = 0
    #: Вереница отдала цель веренице хода «куда ещё» (:func:`goal_run`): сама кончается молча (:func:`hand_goal`).
    handed: bool = False
    #: Номера шагов, что вереница проехала мимо - цель уже выполнена (:func:`passes_by`): в исходы шагов они не входят,
    #: а в ``statuses`` события ``end`` встают на свои места (:func:`end_statuses`).
    met: Tuple[int, ...] = ()


def steer_chains(engine: "TurnEngine", kind: str, old: int, new: int) -> None:
    """Перебивание Tier-1 (``TurnEngine._interrupt``: эпоха ``old`` → ``new``) и идущие вереницы эпохи ``old``: стоп
    (:func:`action_chain.stop_cuts`: «стой», «хватит») гасит вереницу - эпоха остаётся старой, остаток ``skipped``,
    итог звучит в эпохе стопа; «замолчи» и «хватит говорить» - нет: вереница идёт дальше в новой эпохе (решение Шифу
    В4, объезд идёт молча), её шаги и итог - в ней."""
    for chain_run in tuple(engine.chains.values()):
        if chain_run.stop_epoch is not None or chain_run.turn.epoch != old:
            continue
        if action_chain.stop_cuts(kind):
            chain_run.stop_epoch = new
        else:
            chain_run.turn.epoch = new
        engine._log.info(f"{LOG_MARK} вереница {'гаснет' if chain_run.stop_epoch is not None else 'идёт дальше'}: "
                         f"tier1 {kind} epoch {old}→{new} turn={chain_run.turn.turn_id}")


def _halted(engine: "TurnEngine", chain_run: ChainRun) -> bool:
    """Вереница погашена: эпоха сессии ушла от её эпохи (стоп Tier-1, новая сессия)."""
    return engine.session.snapshot.epoch != chain_run.turn.epoch


def _chain_overdue(engine: "TurnEngine", turn: _Turn, chain: action_chain.Chain) -> bool:
    """Срок вереницы вышел (:func:`action_chain.past_term`): часы - часы хода, отсчёт - от его начала (фраза плана)."""
    return action_chain.past_term(chain, engine._clock() - turn.deadline.started)


async def run_chain(engine: "TurnEngine", chain_run: ChainRun, chain: action_chain.Chain,
                    snap: SessionSnapshot) -> None:
    """Шаги вереницы по одному в порядке модели (ADR-0165 §3, §6, §10): следующий уходит только после исхода
    предыдущего; вереница погашена (:func:`_halted`) или срок вышел (:func:`_chain_overdue`) - новых шагов нет,
    остаток ``skipped``; провал поездки гасит остаток. Идущий шаг доживает. Шаг, что шёл при стопе, засчитан по
    исходу владельца (``action_chain.step_status``, ``StepOutcome.cut``). Шаги уходят в эпохе вереницы: после
    «замолчи» - в новой (:func:`steer_chains`). Сделанный шаг говорит свою реплику остановки
    (:func:`say_at_stop`) и исполняет поручение по приезде ходом модели (:func:`brief_at_stop`), следующий ждёт
    конца их слов и разговора, что начался со слов хода остановки или с вопроса в готовой реплике
    (:func:`talk_at_stop`, :func:`asked_at_stop`). Места плана кончились, а цель маршрута не выполнена, - ход «куда
    ещё» (:func:`more_goal`, перед дорогой обратно, :func:`goal_turn_at`): его вереница продолжает цель, эта на том
    кончается. Итог - :func:`close_chain`; вереница задания оператора, что кончилась не по сроку, - ход продолжения
    задания (:func:`continue_task`), вереница просьбы человека с поручениями - ход продолжения просьбы
    (:func:`continue_request`)."""
    turn = chain_run.turn
    outcomes: List[action_chain.StepOutcome] = []
    gone = timed_out = False
    more_at = goal_turn_at(chain)
    for k, step in enumerate(chain.steps):
        if k == more_at and await more_goal(engine, chain_run, chain, outcomes, k):
            return
        overdue = _chain_overdue(engine, turn, chain)
        if gone or _halted(engine, chain_run) or overdue:
            timed_out = timed_out or overdue
            outcomes.append(action_chain.StepOutcome(step, kn.CHAIN_STEP_SKIPPED))
            continue
        if passes_by(chain_run, chain, k):
            engine._log.info(f"{LOG_MARK} цель маршрута выполнена ({goal_count(chain_run)}): остановка "
                             f"{action_chain.step_label(step.call) or step.call.tool} - мимо turn={turn.turn_id}")
            chain_event(engine, turn, "step", n=k + 1, tool=step.call.tool,
                        place=action_chain.step_label(step.call), status=kn.GOAL_MET_STEP)
            chain_run.met += (k,)
            continue
        outcome = await chain_step(engine, chain_run, chain, k, snap)
        outcomes.append(outcome)
        gone = outcome.status not in ("done", "pending") and kn.CHAIN_CLASSES[step.cls].stops_rest
    if more_at == len(chain.steps) and await more_goal(engine, chain_run, chain, outcomes, None):
        return
    summary = close_chain(engine, chain_run, outcomes, timed_out=timed_out)
    if not timed_out:
        await continue_task(engine, chain_run, summary)
        await continue_request(engine, chain_run, chain, outcomes, summary)


async def chain_step(engine: "TurnEngine", chain_run: ChainRun, chain: action_chain.Chain, k: int,
                     snap: SessionSnapshot) -> "action_chain.StepOutcome":
    """Шаг ``k`` вереницы (:func:`run_chain`): исход владельца, а приехал - реплика остановки (:func:`say_at_stop`),
    поручение по приезде (:func:`brief_at_stop`) и разговор (:func:`talk_at_stop`); место, где робот что-то делал, -
    в места вереницы (:func:`visit`); событие ``step``."""
    turn, step = chain_run.turn, chain.steps[k]
    outcome = await _run_step(engine, chain_run, chain, step, replace(snap, epoch=turn.epoch), f"{turn.turn_id}/c{k}")
    cut = _halted(engine, chain_run)
    arrived = outcome.status == "done" and not cut
    place = stop_place(chain, k)
    said = await say_at_stop(engine, chain_run, step) if arrived else ()
    told = await brief_at_stop(engine, chain_run, step, place) if arrived else ()
    await talk_at_stop(engine, chain_run, told or asked_at_stop(step, said))
    visit(chain_run, step, arrived, place)
    chain_event(engine, turn, "step", n=k + 1, tool=step.call.tool, place=action_chain.step_label(step.call),
                status=outcome.status)
    return replace(outcome, cut=cut, said=bool(said or told))


async def say_at_stop(engine: "TurnEngine", chain_run: ChainRun, step: "action_chain.Step") -> Tuple[str, ...]:
    """Реплика остановки (rob_box_project#5756): слова модели, что стояли в команде сразу за шагом
    (``ToolCall.say``), звучат, когда шаг сделан - робот приехал. Следующий шаг ждёт сначала начала реплики, потом её
    конца (:func:`stop_speech_over`): синтез и очередь могут занять больше самой реплики (стенд этажа 14.12.2026:
    MiniMax не дал звук за 8,4 с, «Бугагашеньки!» сказал запасной синтез через 15 с после приезда - срок по одной
    длине текста к тому времени вышел, и робот поехал бы дальше раньше своих слов). Событие потеряно - маршрут не
    встаёт; вереницу погасили (стоп Tier-1 рвёт и реплику) - не ждёт вовсе. В тишине (В4: объезд идёт молча) реплика не
    звучит. Канал, где реплика доставлена сразу (чат), журнал звучащей не держит - ждать нечего. Возвращает реплику
    (``speech_id``), отданную владельцу речи; пусто - не звучала."""
    turn, text = chain_run.turn, step.call.say
    if not text or engine.session.snapshot.top("Silence") is not None:
        return ()
    speech_id = engine._say(turn, text)
    if speech_id is None:
        return ()
    waited, sounded = await speech_out(engine, chain_run, speech_id, len(text))
    engine._log.info(f"{LOG_MARK} вереница: реплика остановки {step.call.tool} {len(text)} зн., ждал её {waited:.1f} с, "
                     f"из них звучала {sounded:.1f} с turn={turn.turn_id}")
    return (speech_id,)


def asked_at_stop(step: "action_chain.Step", said: Sequence[str]) -> Tuple[str, ...]:
    """Готовая реплика остановки, после которой ждать ответа (стенд этажа 15.12.2026 15:17Z: коммивояжёр сказал
    в столовой «… Последний экземпляр. Берёте?» и уехал, не дождавшись ответа, хотя в задании было «жди ответа»):
    реплика с вопросом (``stop_talk.asks``) ждёт его, как слова хода остановки (:func:`talk_at_stop`); без вопроса
    (гид рассказал историю) - нет, маршрут едет дальше. ``said`` - реплика, что прозвучала (:func:`say_at_stop`)."""
    return tuple(said) if said and stop_talk.asks(step.call.say) else ()


async def speech_out(engine: "TurnEngine", chain_run: ChainRun, speech_id: str, chars: int) -> Tuple[float, float]:
    """Ждать реплику на остановке: сначала её начала, потом конца (:func:`stop_speech_over`); вереницу погасили - не
    ждёт. Возвращает, сколько секунд ждал и сколько из них реплика звучала."""
    import asyncio  # noqa: PLC0415 — asyncio тянет socket: импорт пакета чистый (test_purity)

    waited = sounded = 0.0
    while not _halted(engine, chain_run):
        state = speech_state(engine.log, speech_id)
        if stop_speech_over(state, waited, sounded, chars):
            break
        await asyncio.sleep(kn.STOP_SPEECH_POLL_S)
        waited += kn.STOP_SPEECH_POLL_S
        sounded += kn.STOP_SPEECH_POLL_S if state == SPEECH_SOUNDING else 0.0
    return waited, sounded


def stop_tools(turn: _Turn, offered: Sequence[Any], snap: SessionSnapshot) -> Sequence[Any]:
    """Срез тулов хода: у ходов на остановке маршрута (``knowledge.STOP_SOURCES``: по приезде и ответ человеку
    там) - ``tools_view.stop_slice`` поверх обычного среза, у остальных - как есть."""
    return stop_slice(offered, snap, snap.agent) if turn.source in kn.STOP_SOURCES else offered


#: Владелец памяти ходов на остановке маршрута - записная книжка робота (``knowledge.ROUTE_NOTES_PERSON``).
ROUTE_NOTES_OWNER = SpeakerRef(person_ref=kn.ROUTE_NOTES_PERSON)


def notes_side(turn: _Turn, snap: SessionSnapshot) -> SessionSnapshot:
    """Снимок, по которому тулам памяти хода ставится владелец (``memory.bind_person``, ``memory.memory_owner``): у
    ходов на остановке маршрута (``knowledge.STOP_SOURCES``) - записная книжка маршрута
    (``knowledge.ROUTE_NOTES_PERSON``), у остальных - собеседник снимка, как было. Раздел ``speaker`` запроса строит
    хост по настоящему снимку: записная книжка - владелец памяти, а не собеседник."""
    return replace(snap, speaker=ROUTE_NOTES_OWNER) if turn.source in kn.STOP_SOURCES else snap


async def recall_place(engine: "TurnEngine", turn: _Turn, step: "action_chain.Step", snap: SessionSnapshot,
                       place: Optional[str] = None) -> None:
    """Что робот записал об этом месте раньше (rob_box_project#5756 шаг 2в) - до первого вызова модели в ходе
    остановки: код читает записную книжку маршрута по имени точки (``knowledge.ROUTE_NOTES_READ_TOOL``), исход идёт
    модели разделом ``recent_actions`` этого хода. У поездки без имени точки (по координатам) искать нечем, у
    продукта без тула памяти читать нечем - чтения нет. Память отказала - ход идёт без записей: исход тула модель
    видит как есть. ``place`` - имя места остановки (:func:`stop_place`), не дано - имя точки шага."""
    place = action_chain.step_label(step.call) if place is None else place
    if place and kn.ROUTE_NOTES_READ_TOOL in tools_for(agent_spec(snap.agent), snap.owners):
        asked = MappingProxyType({"query": place, "limit": kn.ROUTE_NOTES_READ_LIMIT})
        await engine._execute(turn, (ToolCall(kn.ROUTE_NOTES_READ_TOOL, asked),), snap)


def stop_note(step: "action_chain.Step", place: Optional[str] = None) -> str:
    """Реплика хода остановки - пометка кода (``knowledge.STOP_NOTE``): куда приехал (``place``, :func:`stop_place`; не
    дано - имя точки из вызова) и что модель себе поручила. Слов человека в таком ходе нет."""
    place = action_chain.step_label(step.call) if place is None else place
    return kn.STOP_NOTE.format(place=place or kn.STOP_PLACE_UNNAMED, brief=step.call.then)


async def words_out(engine: "TurnEngine", chain_run: ChainRun, speech_ids: Sequence[str]) -> None:
    """Дождаться конца реплик хода на остановке по очереди (:func:`speech_out`)."""
    for speech_id in tuple(speech_ids):
        told = engine.log.speech(speech_id)
        await speech_out(engine, chain_run, speech_id, len(told[1]) if told is not None else 0)


async def brief_at_stop(engine: "TurnEngine", chain_run: ChainRun, step: "action_chain.Step",
                        place: Optional[str] = None) -> Tuple[str, ...]:
    """Поручение на остановке (``ToolCall.then``, rob_box_project#5756 шаг 2; слово владельца 14.12.2026: «едь до
    кафедры, глянь, Фёдор Иванович там? если там - передай, чтобы он шёл сюда»): шаг сделан - робот приехал, и модель
    получает ход, в котором реплика - пометка кода :func:`stop_note`, а не слова человека. Ход обычный (срок, проверка
    команды, запросы данных, речь), со своими отличиями: в срезе всегда тулы зрения и нет движения
    (``tools_view.stop_slice``), Tier-1 и вопрос тула по пометке не разбираются, промолчать можно
    (:func:`may_pass`). Собеседник хода по правам - тот, кто дал задание. Следующий шаг вереницы ждёт, пока слова хода
    отзвучат (:func:`words_out`). Вереницу погасили или тишина (В4) - хода нет. Возвращает реплики хода
    (``speech_id``, уже отзвучали): не пусто - ход что-то сказал, итог вереницы такую остановку сделанной не
    перечисляет, а вереница ждёт ответа (:func:`talk_at_stop`). ``place`` - имя места остановки (:func:`stop_place`:
    у разворота к гостям - место поездки перед ним)."""
    parent = chain_run.turn
    if not step.call.then or _halted(engine, chain_run) or engine.session.snapshot.top("Silence") is not None:
        return ()
    turn = _Turn(engine._new_id(), parent.epoch, stop_note(step, place), kn.STOP_SOURCE,
                 TurnDeadline(engine._deadline_s, clock=engine._clock), speaker=parent.speaker,
                 wake_words=parent.wake_words, goal_note=goal_note(chain_run))
    identity_ask.met(engine.session.identity_asked)  # приехал на остановку - перед роботом новые люди (A29)
    engine.log.begin(turn.turn_id, turn.epoch, turn.text)
    engine._log.info(f"{LOG_MARK} вереница: ход остановки {step.call.tool} «{turn.text[:120]}» turn={turn.turn_id} "
                     f"вереница={parent.turn_id}")
    engine._event("user", turn, text=turn.text, data={"source": turn.source})
    engine._ports.stage(turn.turn_id, turn.epoch, "addressed", "started", source=turn.source)
    try:
        await _paced(engine, turn, stop_turn(engine, turn, step, place))
    finally:
        engine._finish(turn)
    count_goal(engine, chain_run, turn)
    await words_out(engine, chain_run, turn.said)
    return tuple(turn.said)


async def stop_turn(engine: "TurnEngine", turn: _Turn, step: "action_chain.Step", place: Optional[str] = None) -> None:
    """Работа хода остановки под его сроком: сначала записи робота об этом месте (:func:`recall_place`), потом
    модель (:func:`understand`)."""
    snap = replace(engine.session.snapshot, epoch=turn.epoch)
    await recall_place(engine, turn, step, snap, place)
    await understand(engine, turn, snap)


async def talk_at_stop(engine: "TurnEngine", chain_run: ChainRun, words: Sequence[str]) -> int:
    """Разговор на остановке (rob_box_project#5756 шаг 2б; слова владельца 14.12.2026: «объехать кабинеты и
    продать», «общаться»): ход остановки сказал слова (``words`` - их ``speech_id``, уже отзвучали) - вереница не
    едет дальше, а ждёт ответа (:func:`reply_at_stop`); человек ответил и робот сказал своё - ждёт снова. Никто не
    ответил за окно - маршрут едет дальше. Ход остановки промолчал (в кабинете никого) - разговора нет. Не больше
    ``STOP_TALK_REPLIES_MAX`` реплик людей на остановку. Возвращает, сколько реплик выслушано."""
    heard, said = 0, (tuple(words) or None)
    while said is not None and heard < kn.STOP_TALK_REPLIES_MAX:
        said = await reply_at_stop(engine, chain_run, said)
        if said is not None:
            heard += 1
    if heard:
        engine._log.info(f"{LOG_MARK} вереница: разговор на остановке - реплик людей {heard} "
                         f"turn={chain_run.turn.turn_id}")
    return heard


async def reply_at_stop(engine: "TurnEngine", chain_run: ChainRun,
                        words: Sequence[str]) -> Optional[Tuple[str, ...]]:
    """Одно окно ответа на остановке. Вереница кладёт в сессию кадр ``StopTalk`` (``stop_talk.frame``: слова робота
    отзвучали сейчас; окно - ``stop_talk.window_s`` по последним словам робота: после вопроса дольше; робот на прошлую
    реплику промолчал, ``words`` пуст, - короткое): фраза без вейка в окне - ход (``address.STOP_REPLY``). Ход
    человека начался (:func:`heard_by_chains` снимает кадр) - вереница ждёт его конца и конца его слов и возвращает
    их (``speech_id``; пусто - робот промолчал: слова были не ему). Никто не заговорил за окно и запас на
    распознавание ``STOP_REPLY_STT_LAG_S`` - ``None``; вереницу погасили или тишина - ``None`` сразу. Срок меряется
    шагами опроса, а не часами сессии: они настенные, их правит синхронизация времени."""
    import asyncio  # noqa: PLC0415 — asyncio тянет socket: импорт пакета чистый (test_purity)

    session, seen, waited = engine.session, chain_run.ended, 0.0
    seconds = stop_talk.window_s(engine.log.last_spoken() if words else "")
    session.pop_scene(kn.STOP_TALK_SCENE)
    session.push_scene(kn.STOP_TALK_SCENE, "code", ttl_s=seconds + kn.STOP_REPLY_STT_LAG_S,
                       payload=stop_talk.frame(session.now(), seconds))
    engine._log.info(f"{LOG_MARK} вереница: на остановке жду ответа {seconds:.0f} с "
                     f"(+{kn.STOP_REPLY_STT_LAG_S:.0f} с на распознавание) turn={chain_run.turn.turn_id}")
    try:
        while not _halted(engine, chain_run) and session.snapshot.top("Silence") is None:
            idle = chain_run.begun == chain_run.ended
            if idle and chain_run.ended > seen:
                answered = chain_run.answered  # ход, что начнётся, пока слова звучат, - уже следующая реплика
                await words_out(engine, chain_run, answered)
                return answered
            if idle and waited >= seconds + kn.STOP_REPLY_STT_LAG_S:
                return None
            await asyncio.sleep(kn.STOP_SPEECH_POLL_S)
            waited += kn.STOP_SPEECH_POLL_S
        return None
    finally:
        session.pop_scene(kn.STOP_TALK_SCENE)


async def heard_by_chains(engine: "TurnEngine", turn: _Turn, work: Awaitable[None]) -> None:
    """Ход человека на глазах у идущих верениц (rob_box_project#5756 шаг 2б): вереница, что стоит на остановке и
    ждёт ответа (:func:`reply_at_stop`), по счётчикам ``ChainRun.begun``/``ended`` видит, что ход начался и кончился,
    а по ``answered`` - что робот в нём сказал. Кадр окна ответа ход снимает сам: вторая фраза подряд - не второй
    ответ, робот ещё не сказал своё на первую. Считаются все ходы людей (и с вейком): пока с роботом говорят, он не
    уезжает."""
    chain_runs = tuple(engine.chains.values())
    engine.session.pop_scene(kn.STOP_TALK_SCENE)
    for chain_run in chain_runs:
        chain_run.begun += 1
    goals = [run for run in chain_runs if run.goal is not None]
    if goals and not turn.goal_note:
        turn.goal_note = goal_note(goals[0])
    try:
        await work
    finally:
        for chain_run in chain_runs:
            chain_run.ended, chain_run.answered = chain_run.ended + 1, tuple(turn.said)
            count_goal(engine, chain_run, turn)  # «давайте две» на остановке - +2 к цели (#6270)


def stop_speech_over(state: str, waited_s: float, sounded_s: float, chars: int) -> bool:
    """Ждать реплику остановки больше нечего: она отзвучала (``SPEECH_OVER``), либо так и не зазвучала за
    ``STOP_SPEECH_START_WAIT_S`` (событие начала потеряно или владелец речи молчит), либо звучит дольше своей
    длительности по тексту (``SPEECH_CHARS_PER_S_GUESS``) с запасом ``STOP_SPEECH_SLACK_S`` (потеряно событие конца)."""
    if state == SPEECH_OVER:
        return True
    if state == SPEECH_SOUNDING:
        return sounded_s >= chars / kn.SPEECH_CHARS_PER_S_GUESS + kn.STOP_SPEECH_SLACK_S
    return waited_s >= kn.STOP_SPEECH_START_WAIT_S


def close_chain(engine: "TurnEngine", chain_run: ChainRun, outcomes: Sequence[action_chain.StepOutcome],
                timed_out: bool = False) -> str:
    """Итог вереницы - одна фраза кода (``action_chain.summary``, ADR-0165 §7). После стопа Tier-1 - «Остановился. …»
    в эпохе стопа (этап 4: ход вереницы переходит в неё, иначе владелец речи отбросил бы фразу старой эпохи); срок
    вышел - «Не успел за отведённое время.»; в тишине (В4), после новой сессии и у вереницы задания оператора
    (``knowledge.CHAIN_QUIET_SOURCES``) не звучит: строка журнала и метка ``CHAIN_UNVOICED_MARK`` в окне хода (после
    новой сессии хода в окне нет - только журнал). Итог пуст, когда всё сделано и каждый шаг сказал свою реплику
    остановки (``action_chain.summary``): тогда фразы нет. Возвращает фразу итога (``""`` - итога нет)."""
    turn, now = chain_run.turn, engine.session.snapshot.epoch
    said = action_chain.summary(outcomes, stopped=chain_run.stop_epoch is not None, timed_out=timed_out)
    said = " ".join(part for part in (said, goal_result(chain_run)) if part)  # «Продано 4 из 5.» (#6270)
    chain_event(engine, turn, "end", said, statuses=end_statuses(chain_run, outcomes),
                stopped=chain_run.stop_epoch is not None, timed_out=timed_out,
                **goal_data(chain_run.goal, chain_run.done))
    if chain_run.stop_epoch == now:
        turn.epoch = now
    quiet = (turn.epoch != now or engine.session.snapshot.top("Silence") is not None
             or turn.source in kn.CHAIN_QUIET_SOURCES)
    engine._log.info(f"{LOG_MARK} вереница итог{' (не звучит)' if quiet else ''}: "
                     f"{[(o.step.call.tool, o.status) for o in outcomes]} «{said}» turn={turn.turn_id}")
    if quiet:
        if said:  # итога нет, когда каждый шаг сказал своё сам (реплики остановки) - метить нечего
            engine.log.mark(turn.turn_id, kn.CHAIN_UNVOICED_MARK.format(summary=said))
        return said
    failed_any = any(o.status not in ("done", "pending") for o in outcomes)
    engine._say(turn, said, None, "sad" if failed_any else None)
    finish_stage(engine._ports, turn, engine.session.snapshot)
    return said


def mark_task(engine: "TurnEngine", turn: _Turn) -> None:
    """Ход - новое задание оператора или уточнение к нему (реплика ``source=operator``): у задания новый номер
    (``TurnEngine.task_gen``), прежнее задание больше не продолжается (:func:`task_goes_on`) - его заменило новое.
    Слова задания (``TurnEngine.task_words``, срез его ходов - :func:`slice_text`) новое задание заменяет, а уточнение
    (``knowledge.TASK_AMEND_HEAD``) дописывает: «уточнение: на каждой точке показывай победу» не отменяет «объезжай
    точки»."""
    if turn.source in kn.TASK_SOURCES:
        engine.task_gen += 1
        turn.task_gen = engine.task_gen
        amend = turn.text.startswith(kn.TASK_AMEND_HEAD) and engine.task_words
        engine.task_words = f"{engine.task_words}\n{turn.text}" if amend else turn.text
        turn.task_text = engine.task_words


def slice_text(turn: _Turn) -> str:
    """Слова, по которым ход выбирает срез тулов (``tools_view.available_tools``): реплика хода, а у хода задания
    оператора - слова задания (``_Turn.task_text``) и реплика. Ход продолжения задания (``knowledge.TASK_SOURCE``) -
    пометка кода ``knowledge.TASK_NOTE``: глаголов и предметов задания в ней нет, тулы движения (только по глаголу
    человека, ``tools_view.motion_named``) в срез не попадали, и продолжение «объезжай точки, находи людей» ехать не
    могло - видно было случайно, когда итогом стояло «все точки пройдены» (основа «пройд»). Ход-ответ на вопрос
    модели - ещё и слова хода, что спросил (``_Turn.asked_text``, :func:`mark_reply`): «доложи начальнику» → «Как
    зовут начальника?» → «Пётр Сергеевич» видит поиск знакомого, как видел его вопрос (rob_box_project#6159). Ход
    «куда ещё» цели маршрута (``knowledge.GOAL_SOURCE``) - только слова просьбы: имена мест в его пометке открывали чужие
    группы (стенд HIL 19.12.2026 03:59Z: «библиотека» открыла музыку и вытеснила ``list_waypoints``). Ход продолжения
    просьбы (``knowledge.REQUEST_SOURCE``) - тоже: итог маршрута в его пометке - не слова человека."""
    if turn.source in (kn.GOAL_SOURCE, kn.REQUEST_SOURCE) and turn.task_text:
        return turn.task_text
    words = "\n".join(part for part in (turn.asked_text, turn.task_text) if part)
    if not words:
        return turn.text
    return words if turn.text in words else f"{words}\n{turn.text}"


def remember_question(engine: "TurnEngine", turn: _Turn, cmd: Command, said: Sequence[Optional[str]] = ()) -> None:
    """Ход кончился вопросом модели без действий - ``Command.ask`` или реплика с «?» (``ask_reply.asked``): его слова
    среза (:func:`slice_text`) ждут ответа (:func:`mark_reply`), а последняя реплика хода ``said`` - вопрос, после
    которого ответ без вейка - ход (окно ``ask_reply``, rob_box_project#6125). Стенд HIL 18.12.2026 02:56Z: «из
    санузла сигаретами тянет - разберись и доложи начальнику» → «А как зовут начальника?» → «начальника зовут Пётр
    Сергеевич» - в срезе ответа поиска знакомого не было (слов доклада в ответе нет), и доклад ушёл словами остановки в
    пустой санузел. Вопрос ``ask`` без лица и вопрос словами речи мост отдаёт ходу голой речью
    (``command_bridge.for_turn``): ``Command.ask`` в ходе тогда нет, и вопрос виден только по «?»."""
    if ask_reply.asked(cmd):
        engine.asked_words = (slice_text(turn), engine._clock())
        ask_reply.offer(engine.session, said[-1] if said else None, turn.source)


def mark_reply(engine: "TurnEngine", turn: _Turn) -> None:
    """Ход после вопроса модели, не позже ``knowledge.ASKED_WORDS_TTL_S``: срез выбирается и по словам хода, что
    спросил (``_Turn.asked_text``). Слова отдаются одному ходу: дальше разговор идёт своими словами."""
    words, at = engine.asked_words
    engine.asked_words = ("", 0.0)
    if words and engine._clock() - at <= kn.ASKED_WORDS_TTL_S:
        turn.asked_text = words


def task_goes_on(engine: "TurnEngine", chain_run: ChainRun) -> bool:
    """Продолжать ли задание оператора после его вереницы (:func:`continue_task`): вереница хода задания
    (``knowledge.TASK_SOURCES``), её не гасили (стоп Tier-1, новая сессия), не тишина, продолжений ещё меньше
    ``knowledge.TASK_ROUNDS_MAX`` и задание - последнее (новое задание или уточнение его заменило)."""
    parent = chain_run.turn
    return (parent.source in kn.TASK_SOURCES and chain_run.stop_epoch is None and not _halted(engine, chain_run)
            and engine.session.snapshot.top("Silence") is None and parent.task_round < kn.TASK_ROUNDS_MAX
            and parent.task_gen == engine.task_gen)


async def continue_task(engine: "TurnEngine", chain_run: ChainRun, summary: str) -> None:
    """Ход продолжения задания оператора (``knowledge.TASK_SOURCE``, rob_box_project#5917): вереница хода задания
    кончилась сама (:func:`task_goes_on`) - модель получает ход, в котором реплика - пометка кода
    ``knowledge.TASK_NOTE`` с номером продолжения и итогом прошлой части, а не слова человека. Ход обычный (срок,
    проверка команды, запросы данных, речь), промолчать можно (``passed``: задание выполнено, :func:`may_pass`); его
    вереница - снова ход задания, и после неё задание продолжается, пока продолжений меньше
    ``knowledge.TASK_ROUNDS_MAX``. Собеседник хода - тот же, что у задания."""
    if not task_goes_on(engine, chain_run):
        return
    parent = chain_run.turn
    task_round = parent.task_round + 1
    note = kn.TASK_NOTE.format(round=task_round, limit=kn.TASK_ROUNDS_MAX, summary=summary or kn.TASK_NOTE_DONE)
    turn = _Turn(engine._new_id(), parent.epoch, note, kn.TASK_SOURCE,
                 TurnDeadline(engine._deadline_s, clock=engine._clock), speaker=parent.speaker,
                 wake_words=parent.wake_words, task_round=task_round, task_gen=parent.task_gen,
                 task_text=parent.task_text or parent.text)
    engine._log.info(f"{LOG_MARK} задание оператора: продолжение {task_round}/{kn.TASK_ROUNDS_MAX} "
                     f"turn={turn.turn_id} после вереницы={parent.turn_id}")
    await code_turn(engine, turn, understand(engine, turn, replace(engine.session.snapshot, epoch=turn.epoch)))


def request_goes_on(engine: "TurnEngine", chain_run: ChainRun, chain: "action_chain.Chain",
                    outcomes: Sequence["action_chain.StepOutcome"]) -> bool:
    """Давать ли ход продолжения просьбы (:func:`continue_request`): вереница хода по реплике человека или самого
    продолжения (``knowledge.REQUEST_FROM_SOURCES``) с поручением по приезде хоть у одного шага (маршрут с делами на
    местах - встреча, рассказ, доклад; голая поездка «съезди на кухню» хода не даёт) прошла вся - каждый шаг сделан
    (не доехал - итог сказал, почему; повторять провал продолжению незачем), без цели (у цели свой ход «куда ещё»),
    её не гасили (стоп Tier-1, новая сессия), не тишина, продолжений ещё меньше ``knowledge.REQUEST_ROUNDS_MAX``."""
    parent = chain_run.turn
    return (parent.source in kn.REQUEST_FROM_SOURCES and chain_run.goal is None
            and any(step.call.then for step in chain.steps) and all(o.status == "done" for o in outcomes)
            and chain_run.stop_epoch is None and not _halted(engine, chain_run)
            and engine.session.snapshot.top("Silence") is None and parent.request_round < kn.REQUEST_ROUNDS_MAX)


async def continue_request(engine: "TurnEngine", chain_run: ChainRun, chain: "action_chain.Chain",
                           outcomes: Sequence["action_chain.StepOutcome"], summary: str) -> None:
    """Ход продолжения просьбы человека (``knowledge.REQUEST_SOURCE``, rob_box_project#6270): вереница с поручениями
    по приезде кончилась сама (:func:`request_goes_on`) - модель получает ход, в котором реплика - пометка кода
    ``knowledge.REQUEST_NOTE`` с итогом и словами просьбы. Маршрут сделал не всё (встретил гостей, а по местам не
    провёл) - остаток одной командой; всё сделано - ``passed`` (:func:`may_pass`). Слова просьбы - срез хода вереницы
    (:func:`slice_text`: у ответа на вопрос модели - и слова хода, что спросил; у «да» на предложение поехать - слова
    хода, что предложил, :func:`answer_trip`); по ним и срез тулов продолжения: поездки, что открыл глагол просьбы,
    едут без вопроса. Модель продолжение ждёт молча (:func:`progress_due`). Собеседник хода - тот же, что у просьбы."""
    if not request_goes_on(engine, chain_run, chain, outcomes):
        return
    parent = chain_run.turn
    request = slice_text(parent)
    shown = kn.REQUEST_WORDS_JOIN.join(line.strip() for line in request.splitlines() if line.strip())
    note = kn.REQUEST_NOTE.format(summary=summary or kn.TASK_NOTE_DONE, request=shown)
    turn = _Turn(engine._new_id(), parent.epoch, note, kn.REQUEST_SOURCE,
                 TurnDeadline(engine._deadline_s, clock=engine._clock), speaker=parent.speaker,
                 wake_words=parent.wake_words, task_text=request, request_round=parent.request_round + 1)
    engine._log.info(f"{LOG_MARK} просьба: продолжение {turn.request_round}/{kn.REQUEST_ROUNDS_MAX} "
                     f"turn={turn.turn_id} после вереницы={parent.turn_id}")
    await code_turn(engine, turn, understand(engine, turn, replace(engine.session.snapshot, epoch=turn.epoch)))


async def code_turn(engine: "TurnEngine", turn: _Turn, work: Awaitable[None]) -> None:
    """Ход, который начал код, а не человек (продолжение задания оператора, «куда ещё» цели маршрута): начало в
    журнале хода, событие ``user`` с источником, стадия ``addressed``, работа ``work`` под сроком хода (:func:`_paced`)
    и конец хода."""
    engine.log.begin(turn.turn_id, turn.epoch, turn.text)
    engine._event("user", turn, text=turn.text, data={"source": turn.source})
    engine._ports.stage(turn.turn_id, turn.epoch, "addressed", "started", source=turn.source)
    try:
        await _paced(engine, turn, work)
    finally:
        engine._finish(turn)


async def _run_step(engine: "TurnEngine", chain_run: ChainRun, chain: action_chain.Chain, step: "action_chain.Step",
                    snap: SessionSnapshot, ref: str) -> "action_chain.StepOutcome":
    """Шаг вереницы (:func:`_chain_step`); первый шаг, чей план ждёт окно старта (``ChainRun.plan``), -
    :func:`_opening_step`."""
    if chain_run.plan is None:
        return await _chain_step(engine, chain_run.turn, step, snap, ref)
    return await _opening_step(engine, chain_run, chain, step, snap, ref)


async def _opening_step(engine: "TurnEngine", chain_run: ChainRun, chain: action_chain.Chain,
                        step: "action_chain.Step", snap: SessionSnapshot, ref: str) -> "action_chain.StepOutcome":
    """Первый шаг вереницы, чей план ждёт окно старта (:func:`holds_plan`): шаг уходит сразу, план - когда окно
    старта (``knowledge.TRIP_START_WINDOW_S``) прошло без исхода шага или шаг за окно сделан (:func:`release_plan`).
    Отказ за окно - плана нет: вереница на этом кончилась (провал поездки гасит остаток). Погасили вереницу, пока
    окно шло (отмена задачи), - шаг гасится с ней, как без ожидания плана."""
    import asyncio  # noqa: PLC0415 — asyncio тянет socket: импорт пакета чистый (test_purity)

    running = asyncio.ensure_future(_chain_step(engine, chain_run.turn, step, snap, ref))
    try:
        await asyncio.wait({running}, timeout=kn.TRIP_START_WINDOW_S)
    except asyncio.CancelledError:
        running.cancel()
        raise
    early = running.result() if running.done() else None
    release_plan(engine, chain_run, chain, refused=early is not None and early.status not in ("done", "pending"))
    return await running


async def _chain_step(engine: "TurnEngine", turn: _Turn, step: "action_chain.Step", snap: SessionSnapshot,
                      ref: str) -> "action_chain.StepOutcome":
    """Один шаг вереницы через исполнитель хода (``TurnEngine._execute``: окно, события, вопрос тула) со своим ``ref``
    запроса. Срок хода шагу не мешает: шаг получает срок своего класса (``TurnDeadline.grant``). Поездку шаг ждёт до
    настоящего итога (``execute.full_wait``, rob_box_project#5632): обещание «Еду к точке …» пустило бы следующий шаг
    в пути. Начало шага - событием ``action`` со статусом ``pending`` (:func:`step_started`); вышел срок - событие
    ``timeout`` закрывает его: итога владельца может не быть вовсе."""
    engine._event("action", turn, data=step_started(step.call))
    try:
        with full_wait():
            [result] = await engine._execute(turn, (step.call,), snap, ref=ref)
    except DeadlineExpired:
        engine._event("action", turn, data={**step_started(step.call), "status": "timeout"})
        return action_chain.StepOutcome(step, "timeout")
    status = action_chain.step_status(result.status, result.reason, result.data)
    told = phrase_from_result(result) if status not in ("done", "pending") else None
    return action_chain.StepOutcome(step, status, told.text if told is not None else "")


def note_late(engine: "TurnEngine", result: ActionResult) -> None:
    """Поздний итог действия (``Executor.on_late`` и ``on_quiet``) - журналу хода и событием хода. Запись в окне
    заменяется итогом владельца (``TurnLog.late``), событие ``action`` с итогом (тул, статус, причина, класс; ``late``)
    уходит тем же ходом, что начало действия (``pending``), - всегда, звучит фраза итога или нет: поездка доехала
    («Приехал…»), вытеснена новой целью, погашена своим стопом, тихий успех. Лента «что в голове у робота»
    (rob_box_project#5895) иначе держала поездку «в работе» после приезда или стопа: событие ``action`` было одно -
    ``pending`` в ходе. Слова итога - отдельно, своим каналом хоста (:func:`say_late`, чат)."""
    engine.log.late(result, lambda before: outcome_phrase([before]))
    final = classed(result, result.data)  # класс вызова по аргументам: ``music_library list`` - запрос
    engine._event_raw("action", result.turn_id.split("/")[0], result.epoch, "",
                      {"tool": final.tool, "status": final.status, "reason": final.reason, "cls": final.cls,
                       "late": True})


def say_late(engine: "TurnEngine", result: ActionResult) -> None:
    """Итог действия после закрытия его хода (``Executor.on_late``): фраза кода по событию владельца, если класс из
    ``LATE_SPOKEN_CLASSES`` (музыка заиграла после ``timeout`` - «Включаю музыку.») или тул из ``LATE_SPOKEN_TOOLS``
    (поездка после обещания «Еду к точке …» - «Приехал на точку …», rob_box_project#5632; вытесненная новой целью
    молчит - ``NAV_PREEMPTED``); тихие успехи и чужие классы молчат."""
    result = classed(result, result.data)  # аргументы вызова лежат в данных результата поверх ответа тула
    late = result.cls in kn.LATE_SPOKEN_CLASSES or result.tool in kn.LATE_SPOKEN_TOOLS
    text = outcome_phrase(audible([result], False, engine.log.performing())) if late else None  # рэп не рвём
    if not text:
        return
    turn_id = result.turn_id.split("/")[0]
    engine._log.info(f"{LOG_MARK} поздний итог {result.tool} {result.status} {result.reason or '-'} turn={turn_id}")
    speech_id = engine._ports.say(turn_id, result.epoch, text, None, outcome_emotion((result,)))
    engine.log.said(turn_id, speech_id, text)
    engine._event_raw("speech_requested", turn_id, result.epoch, text, {"speech_id": speech_id, "voice": ""})


async def _tier1_then_rest(engine: "TurnEngine", turn: _Turn, command: Tier1Command, snap: SessionSnapshot,
                           parsed: str) -> None:
    """Ясный стоп с продолжением («хватит, спой другую», ``Tier1Command.rest``, §6.2): стоп — кодом, остаток фразы —
    новая реплика того же хода (Tier-1, если он ею покрыт, иначе LLM), а не потерянные слова (живой прогон 23.10,
    акт 4 n410: «ладно, хватит тянуть, теперь наоборот» — стоп, 0 вызовов LLM, тишина). ``parsed`` — текст, по
    которому сработал ``command`` (:func:`tier1_of`)."""
    await engine._tier1(turn, command, snap, parsed)
    if not command.rest:
        return
    if stops_music(command) and same_stop_rest(command.rest):  # «хватит, диджей выключай»: тот же стоп (М11 n608)
        _close_same_stop(engine, turn, command.rest)
        return
    turn.text, turn.command = command.rest, ""
    snap = engine.session.snapshot
    engine._log.info(f"{LOG_MARK} остаток после стопа: {turn.text[:80]!r} turn={turn.turn_id}")
    follow, parsed = tier1_of(turn.text, turn.command, snap, engine._voices())
    if follow is not None and follow.kind == kn.MUSIC_OFF_KIND and stops_music(command):
        follow = None  # «хватит, выключи музыку и спой»: музыку уже гасит стоп, остаток - модели, как до #4349
    if follow is not None and not follow.disputed:
        await _tier1_then_rest(engine, turn, follow, snap, parsed)
    else:
        await understand(engine, turn, snap)


def _close_same_stop(engine: "TurnEngine", turn: _Turn, rest: str) -> None:
    """Остаток после Tier-1 стопа музыки - тот же стоп (``words.same_stop_rest``: «диджей выключай», М11 n608): LLM
    не зовётся, ход закрыт кодом. Человек назвал музыку словами - об исходе стопа, что Tier-1 не сказал (стоп молчит,
    ``_Turn.unvoiced``), говорит код по результату («Выключил музыку.»), а не модель после ``get_music_state``."""
    said = outcome_phrase(turn.unvoiced) if turn.unvoiced else None
    engine._log.info(f"{LOG_MARK} остаток после стопа - тот же стоп: {rest[:80]!r}, ход закрыт кодом "
                     f"said={said!r} turn={turn.turn_id}")
    if said and engine.session.snapshot.top("Silence") is None:
        engine._say(turn, said)
        turn.unvoiced = ()


def _forward_meter(turn: _Turn, snap: SessionSnapshot) -> Optional[Tier1Command]:
    """Создать один вызов владельцу по прямой голосовой команде, распознанной на этапе адресации."""
    if not turn.forward_meter or turn.source != VOICE or turn.pickup:
        return None
    if snap.top("Silence") is not None or snap.top("OperatorHold") is not None:
        return None
    if kn.MOVE_DIRECTION_TOOL not in tools_for(agent_spec(snap.agent), snap.owners):
        return None
    return Tier1Command(kn.MOVE_DIRECTION_TOOL, {"direction": "вперёд", "distance": 1.0})


def turn_work(engine: "TurnEngine", turn: _Turn, snap: SessionSnapshot) -> Awaitable[None]:
    """Чем ответить на адресованную реплику: ответ на открытый вопрос тула (``tool_ask.reply``) и Tier-1 -
    кодом, без LLM; иначе - ход к LLM. На вопрос тула отвечает только реплика из ``tool_ask.ANSWER_SOURCES`` (вейк,
    Telegram, оператор): «да» без вейка на другой вопрос робота и подхват бэклога необратимое не подтверждают; новый
    вопрос робота или модели, тишина и стоп окно снимают (``Session``, ``knowledge.TOOL_ASK_CLOSED_BY``).

    Ясный стоп Tier-1 при расхождении гипотез STT (#4017 C2, :func:`should_reask_stop`) — структурный переспрос
    кодом, без исполнения стопа и без «выполнил». Ответ на предложение поехать (``trip_ask.reply``, #6159) — раньше
    всего: реплика человека его снимает, «да»/«нет» решает код (:func:`answer_trip`)."""
    trip = trip_ask.reply(engine.session, turn.text, turn.source)
    if trip is not None:
        return answer_trip(engine, turn, trip, snap)
    reply = tool_ask.reply(engine.session, turn.text, turn.source)
    if reply is not None:
        return answer_tool(engine, turn, reply, snap)
    motion = _forward_meter(turn, snap)
    if motion is not None:
        return engine._tier1(turn, motion, snap, turn.text)
    tier1, parsed = tier1_of(turn.text, turn.command, snap, engine._voices())
    if tier1 is not None and not tier1.disputed:
        if should_reask_stop(tier1.kind, parsed, turn.hypotheses_alternatives, turn.wake_words):
            return _reask_stop(engine, turn, parsed)
        return _tier1_then_rest(engine, turn, tier1, snap, parsed)
    return understand(engine, turn, snap)


async def _reask_stop(engine: "TurnEngine", turn: _Turn, parsed: str) -> None:
    """Стоп не исполняем: гипотезы STT расходятся со стоп-смыслом. Фразу переспроса строит код, модель не зовётся."""
    said = stop_reask_phrase(turn.text or parsed)
    turn.stage, turn.reason = "done", STOP_REASK_REASON
    engine._log.info(
        f"{LOG_MARK} {HEARD_MARK} {STOP_REASK_REASON}: parsed={parsed[:80]!r} "
        f"alts={turn.hypotheses_alternatives!r} said={said!r} turn={turn.turn_id}")
    if engine.session.snapshot.top("Silence") is None:
        engine._say(turn, said)


async def answer_tool(engine: "TurnEngine", turn: _Turn, reply: tool_ask.Reply, snap: SessionSnapshot) -> None:
    """Ответ человека на вопрос тула (ADR-0148: решает код, 0 вызовов LLM). Окно снимается сразу. «Да» -
    подтверждённый вызов (``Asked.confirmed``: аргументы вопроса + ``confirm``) исполняет код, фраза об исходе - из
    РЕЗУЛЬТАТА тула (``respond.join``: «Удалил «X» из библиотеки.», отказ - своей фразой; тул спросил снова - вопрос и
    новое окно, ``TurnEngine._execute``). «Нет» - фраза ``ToolQuestion.declined`` («Не удаляю.»), тул не зовётся."""
    asked = reply.asked
    tool_ask.close(engine.session)
    turn.stage = "done"
    engine._log.info(f"{LOG_MARK} {ASK_MARK} ответ {'да' if reply.yes else 'нет'}: {tool_ask.describe(asked)} "
                     f"text={turn.text[:60]!r} turn={turn.turn_id}")
    if not reply.yes:
        turn.reason = "tool_ask:declined"
        engine._say(turn, phrases.text(asked.question.declined))
        return
    turn.reason = "tool_ask:confirmed"
    results = await engine._execute(turn, (asked.confirmed(),), snap)
    if engine._stale(turn, "results"):
        return
    emotion = outcome_emotion(results)  # тул спросил снова - эмоция вопроса, не грусть
    said = outcome_phrase(results) or phrases.text("local.rejected" if emotion == "sad" else "local.done")
    engine._say(turn, said, None, emotion)  # на ответ не молчим


async def answer_trip(engine: "TurnEngine", turn: _Turn, reply: trip_ask.Reply, snap: SessionSnapshot) -> None:
    """Ответ человека на предложение поехать (rob_box_project#6159; 0 вызовов LLM). «Да» - предложенную команду
    целиком (поездки, поручения по приезде, слова плана - ``TurnEngine._act``) исполняет код, как исполнил бы её ход
    с глаголом. «Нет» - фраза кода ``TRIP_ASK_DECLINED``, робот не едет."""
    turn.stage = "done"
    engine._log.info(f"{LOG_MARK} {TRIP_ASK_MARK} ответ {'да' if reply.yes else 'нет'}: "
                     f"{trip_ask.describe(reply.command)} text={turn.text[:60]!r} turn={turn.turn_id}")
    if not reply.yes:
        turn.reason = TRIP_DECLINED
        engine._say(turn, phrases.text(trip_ask.declined(reply.command)))  # «не еду» / «не ищу» (search_offer)
        return
    turn.reason = TRIP_CONFIRMED
    turn.task_text = reply.words  # слова просьбы, а не «да»: их увидит ход продолжения просьбы (continue_request)
    await engine._act(turn, reply.command, snap, last=True)


def provider_in_flight(ports: Any) -> str:
    """Провайдер, к которому идёт вызов LLM сейчас (необязательный ``Ports.provider``); порт не знает — «»."""
    current = getattr(ports, "provider", None)
    return str(current() or "") if callable(current) else ""


def orders_over_music(snap: SessionSnapshot, actions: Sequence[ToolCall]) -> bool:
    """Ход заказывает новую музыку (``MUSIC_STARTING_TOOLS``, не стоп), пока музыка играет (#4313)."""
    return snap.music_playing and any(a.tool in kn.MUSIC_STARTING_TOOLS and a.args.get("action") != "stop"
                                      for a in actions)


def replacing_music(engine: "TurnEngine", turn: Any) -> bool:
    """Ход ждёт новую музыку, а прежняя ещё звучит (#4313): заказ сделан под играющую музыку и она играет сейчас.
    Факт - из снимка плеера (``SessionSnapshot.music_playing``), не из слов модели; прежняя замолчала, а новая не
    встала - честно «не заиграла»."""
    return (getattr(turn, "replacing", False) and turn.waiting == "action.media"
            and engine.session.snapshot.music_playing)


def replace_timeout_outcome(engine: "TurnEngine", turn: Any, results: Sequence[ActionResult],
                            outcome: Optional[str]) -> Optional[str]:
    """Срок класса вышел (исполнитель закрыл ``action.media`` статусом ``timeout``), а ход заказал смену под играющую
    музыку (#4479): факт - из снимка плеера, не из слов модели; прежний сет звучит - фраза смены
    (``MUSIC_REPLACE_PHRASES``). Ничего не играет - исход как есть: для музыки это «ещё собираю»
    (:func:`respond.still_working`), не «не заиграла» (#5006)."""
    timed_out = any(r.cls == "action.media" and r.status == "timeout" for r in results)
    if timed_out and replacing_music(engine, turn):
        return phrases.text(kn.MUSIC_REPLACE_PHRASES["timeout"])
    return outcome


def progress_due(engine: "TurnEngine", turn: _Turn) -> Optional[str]:
    """Промежуточная фраза хода (В31) или ``None``: ход ещё молчит, речь идёт в динамики, не тишина. Ключ — по тому,
    чего ход ждёт (``knowledge.PROGRESS_PHRASES``: ответ LLM, старт музыки, движение). Ход ждёт окно старта поездки
    (``_Turn.promising``) - фразы нет: через секунды прозвучит её исход или обещание «Еду к точке …». Ход продолжения
    просьбы (``knowledge.REQUEST_SOURCE``) ждёт модель молча: его никто не спрашивал, и «Секунду, думаю.» после
    прощания на последней точке, а следом ``passed``, - пустые слова."""
    snap = engine.session.snapshot
    if turn.said or turn.promising or agent_spec(snap.agent).sink != Sink.SPEAKERS or snap.top("Silence") is not None:
        return None
    if getattr(turn, "source", "") == kn.REQUEST_SOURCE and turn.waiting == "llm":
        return None
    if replacing_music(engine, turn):
        return engine._pick(kn.MUSIC_REPLACE_PHRASES["progress"])
    tool = getattr(turn, "waiting_tool", "")
    if turn.waiting != "llm" and tool in kn.PROGRESS_TOOL_PHRASES:
        return engine._pick(kn.PROGRESS_TOOL_PHRASES[tool])
    return engine._pick(kn.PROGRESS_PHRASES.get(turn.waiting, kn.PROGRESS_LLM_PHRASE))


async def _progress(engine: "TurnEngine", turn: _Turn) -> None:
    import asyncio  # noqa: PLC0415

    await asyncio.sleep(kn.PROGRESS_AFTER_S)
    text = progress_due(engine, turn)
    if text:
        engine._log.info(f"{LOG_MARK} промежуточная фраза: ждём {turn.waiting} {turn.deadline.elapsed():.1f} с "
                         f"turn={turn.turn_id}")
        engine._say(turn, text, filler=True)  # заглушка: в окне есть, «повтори» её не повторяет (n808)


def cancel_filler(ports: Any, epoch: int, speech_id: str) -> bool:
    """Снять одну реплику-заглушку у владельца речи. Порт, чей ``cancel_speech`` не умеет назвать реплику (чат,
    оператор, старые хосты), не зовётся вовсе: гасить всю речь эпохи ради заглушки нельзя."""
    cancel = getattr(ports, "cancel_speech")
    if not _accepts(cancel, "speech_id"):
        return False
    cancel(epoch, "filler before clip", "as_requested", speech_id=speech_id)
    return True


async def settle_fillers(engine: "TurnEngine", turn: _Turn, actions: Sequence[ToolCall]) -> None:
    """Промежуточная фраза и клип вместе не звучат (rob_box_project#5572). Живой ход 12.12 14:15Z: на шестой
    секунде код отдал «Секунду, думаю.», через 0,9 с пришёл ответ модели — клип битбокса; фраза ещё синтезировалась
    и прозвучала уже поверх клипа (клип играет нода звука мимо очереди речи и приглушения). Перед действием из
    ``knowledge.CLIP_TOOLS`` незазвучавшая фраза хода снимается (она устарела: ответ готов), а уже звучащую клип
    ждёт до ``knowledge.FILLER_WAIT_S``. Остальные действия идут как раньше: речь и музыку разводят очередь речи и
    приглушение."""
    import asyncio  # noqa: PLC0415

    if not any(action.tool in kn.CLIP_TOOLS for action in actions):
        return
    for speech_id, sounding in pending_fillers(engine.log, turn.turn_id):
        if not sounding:
            taken = cancel_filler(engine._ports, turn.epoch, speech_id)
            engine._log.info(f"{LOG_MARK} промежуточная фраза {speech_id[:8]} перед клипом: "
                             f"{'снята' if taken else 'порт не умеет снять одну реплику'} turn={turn.turn_id}")
            continue
        waited = 0.0
        while engine.log.speech(speech_id) is not None and waited < kn.FILLER_WAIT_S:
            await asyncio.sleep(kn.FILLER_POLL_S)
            waited += kn.FILLER_POLL_S
        engine._log.info(f"{LOG_MARK} клип ждал конца промежуточной фразы {speech_id[:8]}: {waited:.2f} с "
                         f"turn={turn.turn_id}")


def ceiling_phrase(turn: _Turn, provider: str, replacing: bool = False) -> str:
    """Фраза потолка (В31): ждали действие — фраза его класса о таймауте, а не «не понял»; музыка, чей владелец ещё
    может сказать исход (#5006), — «ещё собираю», не «не заиграла»; ждали LLM — с именем провайдера; провайдер
    неизвестен — ``understand.timeout``."""
    action = kn.ACTION_CLASSES.get(turn.waiting)
    if replacing:
        return phrases.text(kn.MUSIC_REPLACE_PHRASES["timeout"])
    if action is not None:
        key = action.phrases.get("timeout") or TIMEOUT_PHRASE
        if key == kn.ACTION_CLASSES["action.media"].phrases.get("timeout"):
            key = kn.MEDIA_STILL_WORKING_PHRASE  # срок - не отказ: владелец ещё не сказал
        return phrases.text(key)
    return phrases.text(kn.CEILING_PHRASE, provider=provider) if provider else phrases.text(TIMEOUT_PHRASE)


def _close_ceiling(engine: "TurnEngine", turn: _Turn, expired: DeadlineExpired) -> None:
    provider = turn.provider or provider_in_flight(engine._ports)
    engine._log.warning(latency_line(provider, expired.what.split(":")[0], expired.waited_s * 1000, "timeout"))
    engine._say(turn, ceiling_phrase(turn, provider, replacing_music(engine, turn)))
    turn.stage, turn.status, turn.reason = "timeout", "failed", "deadline"


def _close_failed(engine: "TurnEngine", turn: _Turn, failed: ProviderFailed) -> None:
    engine._log.warning(latency_line(failed.provider, "llm", turn.deadline.elapsed() * 1000, "error"))
    engine._log.warning(f"{LOG_MARK} провайдер не ответил: {failed} turn={turn.turn_id}")
    text = phrases.text(kn.PROVIDER_FAILED_PHRASE, provider=failed.provider) if failed.provider else \
        phrases.text(TIMEOUT_PHRASE)
    engine._say(turn, text, None, "sad")
    turn.stage, turn.status, turn.reason = "timeout", "failed", "provider"


async def _paced(engine: "TurnEngine", turn: _Turn, work: Awaitable[None]) -> None:
    """Ход под потолком (В31): промежуточная фраза по таймеру, потолок и отказ провайдера закрывают ход фразой кода.
    Отмена (стоп человека) проходит насквозь — прерывает всегда."""
    import asyncio  # noqa: PLC0415

    progress = asyncio.ensure_future(_progress(engine, turn))
    try:
        await work
    except DeadlineExpired as expired:
        _close_ceiling(engine, turn, expired)
    except ProviderFailed as failed:
        _close_failed(engine, turn, failed)
    finally:
        progress.cancel()


class TurnEngine:
    """Ходы одного агента (личность): владелец сессии и журнала ходов — этот объект, транспорт — :class:`Ports`."""

    def __init__(self, session: Session, ports: Ports, *, system_prompt: str = "",
                 sections: Optional[Callable[[SessionSnapshot, str], Mapping[str, Any]]] = None,
                 voices: Optional[Callable[[], Voices]] = None, turn_log: Optional[TurnLog] = None,
                 events: Any = None, new_id: Callable[[], str] = lambda: uuid.uuid4().hex[:12],
                 clock: Callable[[], float] = time.monotonic, deadline_s: float = kn.TURN_CEILING_S,
                 log: Optional[logging.Logger] = None, rng: Optional[random.Random] = None,
                 sing: Optional[SingRouter] = None, phrase_voice: PhraseVoice = no_phrase_voice,
                 warm_voices: Callable[[], Tuple[str, ...]] = no_warm_voices) -> None:
        self.session = session
        self._warm_voices = warm_voices  # прогретые голоса без имени от хоста (``voice_warmth``, Шифу 05.11)
        self._sing = sing  # путь пения от хоста; нет — форма хода без пути пения
        self._phrase_voice = phrase_voice  # голос фразы по её id от хоста
        self._rng = rng
        self._pick = phrases.Picker(rng)
        self.log = turn_log or TurnLog()
        self._ports = ports
        self._system = system_prompt
        self._sections = sections or (lambda _snap, _text: {})
        self._voices = voices or (lambda: ())
        self._events = events
        self._new_id = new_id
        self._clock = clock
        self._deadline_s = deadline_s
        self._log = log or _LOG
        self._window = WindowGuard()
        self._generated = track_ref.GeneratedTopic(clock)  # тема последнего заказа генерации: «песня про енота» (n707)
        #: Счёт, что звучит выступлением (:func:`note_perform_count`): ход, чей старт открыл выступление, → сегменты
        #: счёта в форме, в которой он идёт сейчас (после правки - в новой, :func:`_merge_count_edit`).
        self._perform_counts: Dict[str, Tuple[str, ...]] = {}
        #: Источник прошлого хода и группы, что переносятся на следующий ход того же источника (:func:`carried_groups`).
        self._carry: Tuple[str, Tuple[str, ...]] = ("", ())
        #: Группа лиц этого источника для «их» без id (#4505).
        self._faces = face_group.FaceGroup("", ())
        #: Идущие вереницы (:func:`run_chain`): задача живёт после закрытия своего хода, ссылка держит её от сборщика.
        self.chains: Dict[Any, ChainRun] = {}
        #: Номер последнего задания оператора (:func:`mark_task`): продолжают только его (:func:`task_goes_on`).
        self.task_gen = 0
        #: Слова последнего задания оператора с уточнениями (:func:`mark_task`).
        self.task_words = ""
        #: Слова среза хода, что кончился вопросом модели, и когда (:func:`remember_question`, :func:`mark_reply`).
        self.asked_words: Tuple[str, float] = ("", 0.0)

    def reset_window(self, reason: str) -> None:
        """Сброс окна по смене режима e2e (#4258); хост зовёт в потоке цикла ходов."""
        reset_window(self.session, self.log, self._window, reason, self._clock(), self._log)
        face_group.dropped(self)  # id лиц — часть окна, не память процесса (#4694)

    async def run(self, addressed: Addressed) -> TurnAggregate:
        """Один адресованный ход до конца; итог — агрегат без текста (строка лога ``📊 [turn]``). Отмена задачи хода
        (перебивание стопом) — итог ``cancelled`` и ``CancelledError`` дальше, как положено задаче asyncio."""
        import asyncio  # noqa: PLC0415 — asyncio тянет socket: импорт пакета чистый (test_purity)

        if reset_if_idle(self.session, self.log, self._window, self._clock(), self._log):  # #4258
            face_group.dropped(self)  # ночь стирает и id лиц, не только журнал (#4694)
        self._window.touch(self._clock())
        alone.touch(self.session)  # «наедине»: адресованная реплика продлевает режим (#5972)
        speaker, snap, view = pickup_parts(addressed, self.session.snapshot, self._warm_voices())  # права - у автора
        turn = _Turn(self._new_id(), snap.epoch, addressed.text.strip(), addressed.source,
                     TurnDeadline(self._deadline_s, clock=self._clock), pickup=addressed.pickup,
                     heard=picked_heard(addressed), recent=recent_section(addressed),
                     background=background_section(addressed), background_summary=addressed.background_summary,
                     command=addressed.command, speaker=speaker, pickup_view=view, wake_words=snap.wake_words,
                     utterance_id=addressed.utterance_id, forward_meter=addressed.forward_meter,
                     hypotheses_alternatives=addressed.hypotheses.alternatives,
                     greeted=greeted_name(snap, addressed.source))
        self.log.begin(turn.turn_id, turn.epoch, turn.text, speaker_label(snap.speaker, snap.agent), turn.heard)
        mark_task(self, turn)
        mark_reply(self, turn)  # ответ на вопрос модели: срез и по словам хода, что спросил (#6159)
        ask_reply.close(self.session)  # окно ответа без вейка: этот ход - ответ или новый разговор (#6125)
        log_pickup(self._log, addressed, turn)
        log_stt_fixes(self._log, addressed, turn)
        self._event("user", turn, text=turn.text, data={"source": turn.source})
        self._ports.stage(turn.turn_id, turn.epoch, "addressed", "started", source=turn.source)
        if wordless(self, turn):
            return self._finish(turn)
        work = turn_work(self, turn, snap)
        try:
            await heard_by_chains(self, turn, _paced(self, turn, work))  # вереница на остановке ждёт конца хода
        except asyncio.CancelledError:
            turn.stage, turn.status, turn.reason = "done", "cancelled", "interrupt"
            self._log.info(f"{LOG_MARK} ход отменён перебиванием turn={turn.turn_id} epoch={turn.epoch}")
            self._finish(turn)
            raise
        return self._finish(turn)

    def speech_started(self, speech_id: str) -> None:
        """Владелец речи начал реплику хода (``SpeechEvent started``) — e2e-событие с её текстом."""
        said = self.log.speech(speech_id)
        note_started(self.log, speech_id)  # звучащую заглушку клип ждёт, незазвучавшую снимает (#5572)
        if said is not None:
            self._event_raw("speech_started", said[0], text=said[1])

    def speech_ended(self, speech_id: str, spoken_chars: int) -> None:
        """Реплика отзвучала (``finished``/``cancelled``/``rejected``): в окно — только озвученная часть."""
        said = self.log.speech(speech_id)
        part = self.log.spoken(speech_id, spoken_chars)
        trip_ask.spoken(self.session, speech_id, spoken_chars)  # вопрос «Поехать: …?» отзвучал - окно ответа (#6159)
        ask_reply.spoken(self.session, speech_id, spoken_chars)  # вопрос робота отзвучал - окно ответа (#6125)
        if said is not None and part:
            self._event_raw("speech_spoken", said[0], text=part, data={"spoken_chars": int(spoken_chars)})

    async def _tier1(self, turn: _Turn, command: Tier1Command, snap: SessionSnapshot, parsed: str) -> None:
        """Tier-1 кодом: сессия — здесь, действия — владельцам, речь и движение — через порты. 0 вызовов LLM.
        Политика перебивания читает тот же текст, по которому сработал ``command`` (``parsed``, :func:`tier1_of`)."""
        self._log.info(f"{LOG_MARK} tier1 kind={command.kind} args={dict(command.args)} turn={turn.turn_id}")
        turn.stage = "done"
        answer_performance(self, command, snap)
        actions = tier1_actions(command, snap)
        stop = interrupt_for(command, parsed, snap)
        if stop.interrupts:
            snap = self._interrupt(turn, stop)
            actions = () if stop_performance(self._ports, str(stop.perform), stop.keep_backing) else stop.music
        if command.kind == "silence" and snap.top("Silence") is None:
            self.session.push_scene("Silence", "user")
        elif command.kind == "unsilence":
            self.session.pop_scene("Silence", "user")
        elif command.kind == "new_session":
            self.session.reset(speaker_memory_visible=False)
            self.log.reset()
            face_group.dropped(self)  # «их» новой сессии — не лица прошлой (#4694)
            turn.epoch = self.session.snapshot.epoch  # сам ход — в новой сессии: его подтверждение не «устарело»
        alone.apply(self.session, command.kind)  # «наедине» вкл/выкл (#5972); другие виды не трогает
        self.log.mark(turn.turn_id, kn.WINDOW_SILENCE_MARKS.get(command.kind, ""))  # тишина вкл/выкл без слов
        results = await self._execute(turn, actions, snap)
        turn.expression = tier1_face(command, results, turn.text)  # очередь показа красит итог done
        said = tier1_phrase(command, results, self._pick, self.log.last_spoken(exclude=turn.turn_id))  # повтор
        if said and self.session.snapshot.top("Silence") is None:
            self._say(turn, said)
            note_stop_said(turn, command)
        turn.unvoiced += unvoiced(said, results)  # стоп молчит: исход скажет код, если модель повторит то же (n608)

    def _interrupt(self, turn: _Turn, stop: Interrupt) -> SessionSnapshot:
        """REPLACE (§6.2): речь эпохи хода — отмена (граница по слову), движение — ``stop_motion``, эпоха + 1.
        Ход сам переходит в новую эпоху: его стоп музыки — действие новой эпохи, а не отброшенное."""
        self._ports.cancel_speech(turn.epoch, f"tier1 {stop.kind}", stop.speech_boundary)
        if stop.stop_motion:
            self._ports.intent(turn.turn_id, turn.epoch, "stop_motion")
        old, turn.epoch = turn.epoch, self.session.replace_epoch()
        steer_chains(self, stop.kind, old, turn.epoch)  # стоп гасит вереницу, «замолчи» - нет (ADR-0165 §6)
        self._log.info(f"{LOG_MARK} interrupt policy={stop.policy} kind={stop.kind} boundary={stop.speech_boundary} "
                       f"epoch {old}→{turn.epoch} keep={sorted(stop.keep)} turn={turn.turn_id}")
        return self.session.snapshot

    def _stale(self, turn: _Turn, what: str) -> bool:
        """Эпоха сменилась, пока ход ждал (перебили стопом, новая сессия): его ``what`` не исполняется."""
        now = self.session.snapshot.epoch
        if now == turn.epoch:
            return False
        self._log.warning(f"{LOG_MARK} stale_epoch {what} turn={turn.turn_id} epoch={turn.epoch} now={now} — отброшено")
        turn.stage, turn.status, turn.reason = "done", "cancelled", "stale_epoch"
        return True

    async def _understand(self, turn: _Turn, snap: SessionSnapshot) -> None:
        """Команда модели: ≤ ``LLM_QUERY_ITERATIONS_MAX`` итераций ``query``, затем действия и/или речь; последняя без
        слов после запроса - ещё ≤ ``SPEECH_PUSHES_MAX`` вызовов за словами (:func:`_push_for_words`)."""
        self._ports.stage(turn.turn_id, turn.epoch, "thinking", "started")
        carry = self._carry[1] if self._carry[0] == turn.source else ()
        offered = available_tools(snap, None, snap.agent, slice_text(turn), carry=carry,
                                  asked=tool_ask.asked_tools(self.session),
                                  moving=bool(trips_in_flight(self._ports)))
        offered = stop_tools(turn, offered, snap)  # ход остановки: зрение есть всегда, движения нет (#5756)
        offered = proposed_trips(turn, offered, snap)  # без глагола движения - поездка предложением (#6159)
        tools = form_tools(offered, current_form(), snap.agent, snap.owners)
        messages: List[Any] = self._messages(turn, snap)
        if await read_memory_condition(self, turn, snap, messages):
            return
        for iteration in range(kn.LLM_QUERY_ITERATIONS_MAX + 1 + kn.SPEECH_PUSHES_MAX):  # + повторы за словами
            last = iteration >= kn.LLM_QUERY_ITERATIONS_MAX
            answer = await _ask_iteration(self, turn, messages, tools, last)
            turn.llm_calls += answer.calls
            turn.provider, turn.tokens = answer.provider or turn.provider, turn.tokens + answer.tokens
            if self._stale(turn, "answer"):
                return
            data = answer.result.reason if isinstance(answer.result, Invalid) else None
            self._event("command", turn, data={"provider": answer.provider, "valid": data is None, "reason": data,
                                               "tools": command_tools(answer.result),
                                               **command_perform(answer.result)})
            result = silence_insisted(answer.result)
            more = await act_on_result(self, turn, result, snap, last)
            if more is None:
                return
            messages.extend(answer.follow(more))

    async def _act(self, turn: _Turn, cmd: Command, snap: SessionSnapshot, last: bool) -> Optional[str]:
        """Исполнить команду. В исходах есть ``query`` и итерации ещё есть — вернуть его данные модели
        (:func:`query_more`), и рядом с действиями тоже (``[play_animation, music_library list]`` без речи
        молчал); слова команды, написанные до данных, не звучат — модель ответит по данным, и экспрессия такой команды
        итог не красит: красит исполненное (сцена ``play_animation``, :func:`command_face`), голый ``query`` лицо
        итога не трогает. Голый неслышимый ответ на адресованную реплику — нарушение для модели
        вместо исполнения. Действие, уже исполненное в этом ходе, второй раз не исполняется
        (:func:`unrepeated`)."""
        turn.stage = "done"
        note_goal_done(turn, cmd)  # сделанное по цели маршрута (#6270)
        if cmd.passed:
            close_passed(self, turn, cmd)
            return None
        fresh, names = considered(self, turn, cmd, last)
        owed = owed_now(self.session.snapshot, turn, cmd, fresh, names, last)
        if owed:
            return await _answer_owed(self, turn, fresh, snap, last, owed)
        runnable = _runnable(fresh.actions, last)
        if action_chain.runs_as_chain(runnable):  # два и больше шагов: план, ход закрыт, шаги - вереницей (ADR-0165)
            start_chain(self, turn, fresh, runnable, snap)
            return None
        note_owed(turn, runnable)
        fresh = voice_trip_plan(self, turn, fresh, runnable)  # «Еду в деканат.» звучит до поездки, не после (#5789)
        promise_observation(self, turn, runnable)  # «Понаблюдаю.» до наблюдения: робот смотрит до минуты (#6158)
        results = await self._execute(turn, runnable, snap)
        if self._stale(turn, "results"):
            return None
        if returns_to_model(turn, last, results):
            turn.expression = command_face(turn.expression, results, turn.text, earlier=turn.expression,
                                           wake_words=turn.wake_words)
            return results_to_model(self, turn, results, cmd.expression.emotion)
        self._speak(turn, fresh, results, unread=unanswered(cmd, fresh, runnable))
        return None

    def _speak(self, turn: _Turn, cmd: Command, results: Sequence[ActionResult], unread: bool = False) -> None:
        """Сначала фраза кода об исходе (провал — грустно), затем слова модели, что звучат (§4.1). Экспрессия команды
        запоминается для рефлекса ``done`` (:func:`command_face`; сцены прошлых итераций - ``earlier``).
        ``unread`` — модель не дала ответа сверх сделанного (:func:`unanswered`: на последней итерации ещё просила
        ``query`` или только повторила исполненное): слов её не слышно — говорит код по данным хода
        (:func:`_close_unread`), без грусти, если это ответ по данным (:func:`query_emotion`)."""
        turn.expression = command_face(cmd.expression, results, turn.text, earlier=turn.expression,
                                       wake_words=turn.wake_words)
        heard = unsaid_notes(turn, unsaid_trips(turn, unsaid_stops(turn, results)))
        outcome = _spoken_outcome(cmd, heard, self.session.snapshot.agent, self.log.performing(), turn.text)
        outcome = replace_timeout_outcome(self, turn, results, outcome)  # прежний сет звучит - не «не заиграла» (#4479)
        # провал - грустно, вопрос тула («Удалить «X»?») - эмоцией вопроса, иначе лицом модели; подъезд к знакомому не в
        # кадре - вопрос «Поискать?» и кадр поиска (search_offer, #6159); пустая фраза не звучит (_say)
        outcome, emotion, search = search_offer.ask(self.session.snapshot, turn.source, results, outcome,
                                                    outcome_emotion(results, cmd.expression.emotion))
        search_offer.arm(self.session, search, self._say(turn, outcome or "", None, emotion))
        cmd = count_edit(self, turn, cmd)  # правка звучащего счёта: продолжение, а не счёт с начала (#4207)
        speaker = turn_speaker(self.session.snapshot, turn)
        cmd = identity_ask.limited(cmd, self.session.identity_asked, speaker)
        identity_ask.note(cmd, self.session.identity_asked, speaker)
        cmd = given_song(self, turn, cmd)  # слова песни, которые дал человек, - сегменты кода (#6327)
        asked = over_ordered_music(asked_voice(cmd), results)  # голос и подложка, о которых просил человек
        owned, refusal = hand_perform(self._ports, turn.turn_id, turn.epoch, asked, self._log)
        note_perform_start(self.log, turn.turn_id, cmd, owned and not refusal)
        note_perform_count(self, turn.turn_id, cmd, owned and not refusal)  # счёт сегментами правится как счёт (#4342)
        self._say(turn, refusal, None, "sad")  # отказ владельца выступления — фраза кода, а не тишина ("" — нет)
        lines = _content_lines(
            cmd, self.session.snapshot.agent, segments=not owned, text=turn.text, results=unsaid_notes(turn, results))
        said = [self._say(turn, text, voice or None, cmd.expression.emotion) for text, voice in lines]
        if cmd.ask is not None and not cmd.actions:
            self.session.set_pending_ask(cmd.ask)
        remember_question(self, turn, cmd, said)  # слова хода - срезу ответа (#6159), окно ответа без вейка (#6125)
        if unread and not lines and not owned:  # модель ещё читала (query сверх лимита) или повторила исполненное
            said, emotion = _close_unread(turn, results)
            self._say(turn, said, None, emotion)

    async def _execute(self, turn: _Turn, actions: Sequence[ToolCall], snap: SessionSnapshot,
                       ref: Optional[str] = None) -> List[ActionResult]:
        """Действия владельцам разом; ``ref`` - свой ``turn_id`` запросов (шаг вереницы: ``<ход>/c<k>``), иначе ход."""
        if not actions:
            return []
        await settle_fillers(self, turn, actions)  # «Секунду, думаю.» поверх клипа не звучит (#5572)
        # «эта песня» / «песня про <тему заказа>» - сочинённая только что (#4216, М11 n707): ссылку ставит код
        actions = track_ref.bind_last_generated(actions, turn.text, self._generated.stems(), wake_words=turn.wake_words)
        cls = kn.call_class(actions[0].tool, actions[0].args)
        turn.waiting, turn.waiting_tool = cls, actions[0].tool
        turn.called += tuple(a.tool for a in actions)
        turn.replacing = orders_over_music(self.session.snapshot, actions)
        turn.promising = promises_trip(actions)  # окно старта поездки: «Секунду, думаю.» перед «Еду к точке …» не звучит
        self._ports.stage(turn.turn_id, turn.epoch, "executing", "started", cls=cls)
        # свой срок класса целиком (исполнитель закроет честным timeout), а не остаток хода после LLM и его повтора
        turn.deadline.grant(action_term(actions))
        now = pickup_parties.own_snapshot(self.session.snapshot, turn.speaker)  # подхват: собеседник - автор фразы
        snap, now = notes_side(turn, snap), notes_side(turn, now)  # на остановке память - записная книжка маршрута
        run = execute_for_speaker(self._ports, actions, snap, now, request_ref(turn, ref), self._log)
        results = pickup_parties.intro_reasons(await turn.deadline.wait(run, "actions"), turn.pickup_view)
        turn.promising = False
        self._generated.note(actions, results)
        face_group._noted(self, turn, actions, results)  # «их» следующего хода (#4505)
        turn.music_stopped, results = reconcile_stops(turn.music_stopped, results)  # фраза стопа - правда о ходе
        turn.acted += acted_calls(actions, results)  # повтор в этом ходе не исполняется
        turn.read += read_calls(actions, results)  # повтор чтения в этом ходе не исполняется
        owner = memory.memory_owner(snap)  # чья память у хода при исполнении: исход - только ей в окне
        for call, result in zip(actions, results):  # результаты - в порядке вызовов (:func:`acted_calls`)
            self.log.result(turn.turn_id, result, owner)
            turn.acted_tools += (result.tool,)
            self._event("action", turn, data=action_data(call, result))
        self._note_asked(turn, actions, results)
        identity_ask.note_results(results, self.session.identity_asked)  # подъехал к человеку - новый собеседник
        return results

    def _note_asked(self, turn: _Turn, actions: Sequence[ToolCall], results: Sequence[ActionResult]) -> None:
        """Окно вопроса тула по исходам хода (``tool_ask.note``). Эпоха сменилась, пока тул отвечал (стоп, новая
        сессия): вопрос не прозвучит (``_stale``) - и окна под него нет."""
        if self.session.snapshot.epoch != turn.epoch:
            return
        asked = tool_ask.note(self.session, actions, results)
        if asked is not None:
            self._log.info(f"{LOG_MARK} {ASK_MARK} открыт: {tool_ask.describe(asked)} ttl={kn.TOOL_ASK_TTL_S:.0f}с "
                           f"turn={turn.turn_id}")

    def _messages(self, turn: _Turn, snap: SessionSnapshot) -> List[Any]:
        """Запрос: системный промпт, окно истории (``user``/``assistant``: озвученное и метки кода «[ответ действием:
        …]», «[ответ лицом: …]», «[рот заклеен — молчу]» вместо ответа без слов), снимок хода + реплика человека.
        Исходы прошлых действий — разделом снимка :data:`RECENT_ACTIONS`, а не репликами (§7.3); исход тула памяти
        другого владельца памяти (спорный голос, другой человек) туда не идёт (``memory.foreign_result``)."""
        past = self.log.window(exclude=turn.turn_id)  # реплика этого хода — последним сообщением, со снимком
        history = [e for e in past if e.role != TOOL]
        sections = greeting_sections(dict(self._sections(snap, turn.text)), snap, turn.greeted)
        if turn.music_stopped:  # стоп этого хода: снимок плеера придёт позже, а модель не должна читать «играет»
            sections["music_state"] = after_stop(sections.get("music_state"))
        recent = recent_results(past, results_of(self.log, turn.turn_id), memory.memory_owner(notes_side(turn, snap)))
        turn.seen = tuple(recent[-kn.TURN_WINDOW_MAX_TURNS:])  # опора слов о состоянии (``state_claim``)
        context = build_context({**sections, TRIP: trip_view(trips_in_flight(self._ports)),
                                 RECENT_UNADDRESSED: list(turn.recent),
                                 BACKGROUND_SINCE_REPLY: list(turn.background),
                                 BACKGROUND_SUMMARY: dict(turn.background_summary),
                                 pickup_parties.PICKUP_SECTION: dict(turn.pickup_view),
                                 RECENT_ACTIONS: recent[-kn.TURN_WINDOW_MAX_TURNS:]})
        messages: List[Any] = [{"role": "system", "content": self._system}] if self._system else []
        messages += [{"role": e.role, "content": e.for_llm()} for e in history]
        messages.append({"role": "user", "content": f"{context}\n\n{user_text(turn)}"})
        return messages

    def _say(self, turn: _Turn, text: str, voice: Optional[str] = None, emotion: Optional[str] = None,
             filler: bool = False) -> Optional[str]:
        """Реплика хода владельцу речи; возвращает её ``speech_id`` (``None`` - не отдана: текста нет или эпоха хода
        ушла)."""
        if not text or self._stale(turn, "speech"):
            return None
        turn.sad |= emotion == "sad"  # лицо итога без лица команды - по грустной фразе
        speech_id = send_speech(self._ports, turn.turn_id, turn.epoch, text, voice, emotion)
        # реплика не в динамики (чат, шлем оператора) — SpeechEvent о ней не придёт: в окне она сразу, как отдана
        delivered = agent_spec(self.session.snapshot.agent).sink != Sink.SPEAKERS
        self.log.said(turn.turn_id, speech_id, text, delivered=delivered, filler=filler)
        turn.said.append(speech_id)
        self._event("speech_requested", turn, text=text,
                    data={"speech_id": speech_id, "voice": voice or "", "awaits_start": not delivered})
        return speech_id

    def _finish(self, turn: _Turn) -> TurnAggregate:
        latency = int(turn.deadline.elapsed() * 1000)
        face = finish_stage(self._ports, turn, self.session.snapshot)
        if face is not None:  # ответ одним лицом: без записи в окне реплика человека висит без ответа
            self.log.faced(turn.turn_id, face_label(face.emotion, face.gesture, face.face))
        status = turn_kept(turn.status, turn.owed_tools, turn.acted_tools)
        agg = TurnAggregate(turn.turn_id, turn.epoch, self.session.snapshot.agent, turn.stage, status,
                            latency, turn.llm_calls, turn.provider, turn.tokens, turn.reason)
        self._log.info(agg.log_line())
        self._event("turn", turn, data={**{k: v for k, v in vars(agg).items() if k != "turn_id"},
                                        "source": turn.source})
        self._window.touch(self._clock())  # долгий ход (выступление) пауза не считается
        self._carry = (turn.source, carried_groups(turn.called))
        face_group._kept(self, turn)  # журнал помнит лица, ход их не звал (#4505)
        return agg

    def _event(self, kind: str, turn: _Turn, text: str = "", data: Optional[Mapping[str, Any]] = None) -> None:
        self._event_raw(kind, turn.turn_id, turn.epoch, text, data)

    def _event_raw(self, kind: str, turn_id: str, epoch: Optional[int] = None, text: str = "",
                   data: Optional[Mapping[str, Any]] = None) -> None:
        """Событие в e2e-БД (прод: писателя нет — ничего не пишется)."""
        if self._events is None:
            return
        try:
            self._events.write(kind, turn_id=turn_id, epoch=self.session.snapshot.epoch if epoch is None else epoch,
                               agent=self.session.snapshot.agent, text=text, data=dict(data or {}))
        except Exception as exc:  # noqa: BLE001 — сбой e2e-БД не роняет ход робота
            self._log.warning(f"{LOG_MARK} e2e-событие {kind} не записано: {exc}")


__all__ = ["ASK_MARK", "Answer", "ChainRun", "chain_event", "chain_steps", "close_chain", "command_tools", "note_late", "settle", "start_chain", "steer_chains", "run_chain", "LOG_MARK", "Ports", "RECENT_ACTIONS", "RECENT_UNADDRESSED", "BACKGROUND_SINCE_REPLY",
           "BACKGROUND_SUMMARY", "SAD_FACE", "Shown", "TurnEngine", "answer_recognized", "command_face", "command_form", "done_expression",
           "asked_voice", "finish_stage", "hand_perform", "held_expression", "host_sections", "shown_face",
           "foreign_keys", "invalid_emotion", "outcome_phrase", "over_ordered_music", "owed_reason", "query_answer",
           "music_promise_key", "start_unasked", "query_fallback", "recent_results", "considered", "owed_now", "read_calls", "reread_reason", "unbacked_claims", "unclaimed_without_retry",
           "unnamed_without_retry", "unreread", "robot_owed", "show_queue_phrase", "stop_performance", "tier1_actions", "tier1_face", "tier1_for",
           "tier1_phrase", "turn_kept", "turn_work", "answer_tool", "unrepeated", "voices_passed", "words_owed",
           "TRIP_ASK_MARK", "answer_trip", "offer_trip", "proposed_trips", "trips_offered", "unasked_by_words"]

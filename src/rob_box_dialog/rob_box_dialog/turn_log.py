"""Журнал ходов сессии и окно истории для LLM из того, что прозвучало (ADR-0150 §2.1 п.8, §7.3, §7.4; PR-8).

В историю модели попадает то, что человек услышал, структурные результаты действий и метки кода в квадратных скобках
вместо реплики робота, когда ход ответил без слов (действием, лицом, молчанием тишины):

* ``user`` — текст хода как его взял код (без вейка и без маркеров ``[Spkr:]``/``[TG]``/``[URGENT_BACKLOG]``: кто
  говорил и откуда — в снимке сессии, не в тексте); ход подхвата бэклога (В12″) пишет вместо одной реплики все
  подхваченные фразы, каждую с её автором на момент самой фразы;
* ``assistant`` — ``text[:spoken_chars]`` по событию владельца речи (``SpeechEvent`` ``finished/cancelled``): не
  прозвучало — нет и в истории; у текстового канала (телеграм) — весь текст, он доставлен. Озвученное помечено
  (``WindowEntry.voiced``): его, и только его, повторяет «повтори» (:meth:`TurnLog.last_spoken`). Реплика ещё звучит
  (отдана, конца нет) - в окне её текст под меткой ``knowledge.WINDOW_SOUNDING_REPLY`` (#4207), а не «ответ лицом»;
  озвученной она не считается. Ход отработан
  действиями, а ответа словами в окне нет — реплику робота строит код из исходов этих действий
  (``knowledge.WINDOW_ACTIONS_REPLY``: «[ответ действием: play_animation sad — сделано]»; исход по данным —
  «stop_music — сделано, ничего не играло»), иначе реплика человека висит в истории без ответа и модель
  повторяет прошлое действие; ход отвечен одним лицом (``command.expression`` без действий и слов) -
  ``knowledge.WINDOW_FACE_REPLY``: «[ответ лицом: sad — показано]» (:meth:`TurnLog.faced`);
* ``tool`` — :class:`~rob_box_dialog.respond.ActionResult` структурой (тул, статус, причина, данные); поздний итог
  действия (:meth:`TurnLog.late`) заменяет его запись на месте, а фраза кода об опровергнутом ``timeout`` из окна
  уходит («Музыка пока не заиграла.», а трек заиграл через 1,4 с);
* ``tool`` ``perform`` — исход выступления (:meth:`TurnLog.performed`): сегменты его владельца звучат мимо реплик хода,
  и без этой записи просьба «расскажи сказку» висит в окне неотвеченной — модель исполняет её заново на чужую реплику. Статус пишет код из события владельца (:func:`perform_status`), одна запись на выступление.

Ход тишины (ход, проглоченный кадром ``Silence``, и Tier-1 включения/снятия тишины) ничего не говорит и не вызывает:
реплику робота после реплики человека ставит метка кода (:meth:`TurnLog.mark`, ``knowledge.WINDOW_MUTED_MARK``:
«[рот заклеен — молчу]», решение Шифу 27.10), иначе реплика висит без ответа, и после «говори» модель отвечает на
старое.

Отвергнутые команды и невалидный ответ модели в окно не попадают, как и отказ памяти
``no_person``/``speaker_changed`` — только в агрегат хода. Окно — не больше
``knowledge.TURN_WINDOW_MAX_TURNS`` ходов и ``TURN_WINDOW_MAX_TOKENS`` токенов, старые ходы выпадают целиком;
:meth:`TurnLog.reset` (новая сессия) очищает всё, и поздние события речи старой эпохи ничего не добавляют.

Журнал живёт в памяти процесса (директива Шифу 02.09, решение В8): на диск в проде уходят только агрегаты без
текста — :class:`TurnAggregate` (строка лога :data:`AGGREGATE_MARK`); текст хода пишет только e2e-БД (PR-8 ч.8c).
"""

from __future__ import annotations

import json
from collections import OrderedDict
from dataclasses import dataclass, field, replace
from types import MappingProxyType
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Set, Tuple

from rob_box_core.token_estimate import estimate_tokens
from rob_box_dialog import knowledge as kn
from rob_box_dialog.respond import ActionResult, phrase_key

#: Строка лога агрегата хода (читает ``scripts/dialog`` для метрик §14 без текста турнов).
AGGREGATE_MARK = "📊 [turn]"
USER, ASSISTANT, TOOL = "user", "assistant", "tool"
#: Тул-запись исхода выступления в окне (``recent_actions``: ``{"tool": "perform", "status": ..., "data": {"kind"}}``).
PERFORM_TOOL = "perform"
#: Класс исхода выступления для наблюдателя исходов (``knowledge.ACTION_CLASSES``).
PERFORM_CLASS = "action.perform"
#: Статус выступления в окне: идёт / досказано / остановил человек («хватит», «стой») / оборвано без его слова.
PERFORM_STARTED, PERFORM_DONE = "started", "done"
PERFORM_STOPPED, PERFORM_INTERRUPTED = "stopped_by_user", "interrupted"
#: ``block_end.reason`` выступления (``plan.perform.PerformBlock``) → статус окна. Причина вне таблицы — «оборвано».
PERFORM_END_STATUS: Mapping[str, str] = MappingProxyType(
    {"done": PERFORM_DONE, "stopped": PERFORM_STOPPED, "halt": PERFORM_STOPPED})


def perform_status(end_reason: str) -> str:
    """Статус выступления в окне по причине конца блока: досказано - ``done``, «хватит»/«стой» - ``stopped_by_user``,
    остальное (потеряна подложка, сбой) - ``interrupted``. Фраза об исходе строится кодом, не словами модели."""
    return PERFORM_END_STATUS.get(end_reason, PERFORM_INTERRUPTED)


@dataclass(frozen=True)
class WindowEntry:
    """Запись окна LLM: ``content`` — строка у ``user``/``assistant``, данные результата у ``tool``."""

    role: str
    content: Any
    speaker: str = ""  # у ``user``: кто говорил в этот ход (метка кода из снимка)
    #: у ``assistant``: реплика прозвучала (или доставлена текстом) - не метка кода; в сравнении записей не участвует
    voiced: bool = field(default=False, compare=False)
    #: У ``tool``: чья память была у хода, когда тул исполнялся (``memory.memory_owner`` снимка исполнения): исход тула
    #: памяти другого владельца в ``recent_actions`` не идёт (``memory.foreign_result``).
    owner: Optional[str] = None
    #: у ``assistant``: прозвучавшая реплика - заглушка ожидания («Сейчас, соображаю.», ``knowledge.PROGRESS_PHRASES``):
    #: в окне модели она есть, а в «повтори» (:meth:`TurnLog.last_spoken`) не входит - это не ответ (n808)
    filler: bool = field(default=False, compare=False)

    def text(self) -> str:
        """Как запись уходит модели (и как считается её размер): данные ``tool`` — компактным JSON."""
        if isinstance(self.content, str):
            return self.content
        return json.dumps(self.content, ensure_ascii=False, separators=(",", ":"), default=_plain)

    def for_llm(self) -> Any:
        """Как запись уходит модели в истории: реплика человека - с тегом авторства."""
        if self.role == USER and self.speaker:
            return kn.SPEAKER_TAG.format(who=self.speaker, text=self.content)
        return self.content


def speaker_label(speaker: Any, agent: str = "") -> str:
    """Кто говорит в ход, словами кода: имя из снимка; без имени метку задаёт агент хода
    (``knowledge.AGENT_SPEAKER_LABELS``): у ТАРС - «оператор» (тот, кто в шлеме или у пульта), у чата Telegram -
    «человек в чате» (текст, а не голос у робота); у Личности - по голосу: профиль голоса без имени
    (``person_ref`` есть, #3858) - «голос без имени, запомнен» (#4314, n211: не «незнакомый» - профиль заведён); нет и
    профиля - «незнакомый голос»."""
    name = getattr(speaker, "name", None)
    if name:
        return name.strip()
    by_agent = kn.AGENT_SPEAKER_LABELS.get(agent)
    if by_agent:
        return by_agent
    return kn.NAMELESS_SPEAKER_LABEL if getattr(speaker, "person_ref", None) else kn.UNKNOWN_SPEAKER_LABEL


def phrase_label(speaker: Mapping[str, Any]) -> str:
    """Кто сказал фразу бэклога (метка ``speaker_adapter.phrase_speaker`` на момент самой фразы) словами
    той же схемы, что :func:`speaker_label`: узнан — имя; голос свой, а имени нет и гипотезы нет (``bio=known`` без
    ``candidate``) — «голос без имени, запомнен»; иначе «незнакомый голос» (гипотеза голоса — не имя, A30)."""
    name = speaker.get("name") if speaker.get("identified") else None
    if name:
        return name.strip()
    nameless = speaker.get("bio") == "known" and not speaker.get("candidate")
    return kn.NAMELESS_SPEAKER_LABEL if nameless else kn.UNKNOWN_SPEAKER_LABEL


def _plain(value: Any) -> Any:
    """JSON для неизменяемых данных результата: ``MappingProxyType`` — словарём, остальное — строкой."""
    return dict(value) if isinstance(value, Mapping) else str(value)


@dataclass(frozen=True)
class TurnAggregate:
    """Агрегат хода без текста — единственное, что о ходе пишется на диск в проде (§7.4)."""

    turn_id: str
    epoch: int
    agent: str
    stage: str
    status: str
    latency_ms: int = 0
    llm_calls: int = 0
    llm_provider: str = ""
    tokens: int = 0
    #: код итога хода (``turn.reason``: ``silenced``, ``interrupt``, ``deadline``, ``query_fallback:…``); у обычного
    #: ответа пуст -- в строке ``-``. Известный коду, не новая логика (#4512)
    reason: str = ""

    def log_line(self) -> str:
        return (f"{AGGREGATE_MARK} turn_id={self.turn_id} epoch={self.epoch} agent={self.agent} stage={self.stage} "
                f"status={self.status} latency_ms={self.latency_ms} llm_calls={self.llm_calls} "
                f"llm_provider={self.llm_provider or '-'} tokens={self.tokens} "
                f"reason={'_'.join(self.reason.split()) or '-'}")


@dataclass
class _Turn:
    turn_id: str
    epoch: int
    user: str
    speaker: str = ""
    entries: List[WindowEntry] = field(default_factory=list)
    heard: Tuple[WindowEntry, ...] = ()  # подхват бэклога: фразы с их авторами вместо реплики хода
    superseded: Tuple[str, ...] = ()  # фразы кода об исходе, которые опроверг поздний итог (:meth:`TurnLog.late`)
    faced: str = ""  # лицо, которым ход ответил без действий и слов (:meth:`TurnLog.faced`)


def _is_perform(entry: WindowEntry) -> bool:
    return entry.role == TOOL and isinstance(entry.content, Mapping) and entry.content.get("tool") == PERFORM_TOOL


def _unsaid(entry: WindowEntry, superseded: Sequence[str]) -> Optional[WindowEntry]:
    """Реплика робота без фраз кода, которые опроверг поздний итог; от неё ничего не осталось - ``None``.
    Чужие записи и реплики без этих фраз - как есть."""
    if entry.role != ASSISTANT or not any(said in entry.content for said in superseded):
        return entry
    rest = entry.content
    for said in superseded:
        rest = rest.replace(said, " ")
    rest = " ".join(rest.split())
    return WindowEntry(ASSISTANT, rest, voiced=entry.voiced, filler=entry.filler) if rest else None


def _supersede(turn: "_Turn", said: Optional[str]) -> None:
    """Фраза кода, которую опроверг поздний итог (``TurnLog.late``), уходит из реплик хода: из окна модели и из
    того, что повторит «повтори». Фразы нет - ничего не меняется."""
    if said:
        turn.superseded += (said,)
        turn.entries = [e for e in (_unsaid(e, turn.superseded) for e in turn.entries) if e is not None]


def _last_voiced(turns: Sequence["_Turn"], exclude: str) -> str:
    """Озвученные реплики робота последнего хода, где он говорил (кроме ``exclude``), по порядку - одной строкой.
    Заглушки ожидания (``WindowEntry.filler``) - не ответ: ход, который сказал одну заглушку, не «говорил»."""
    for turn in reversed(turns):
        said = " ".join(e.content for e in turn.entries if e.voiced and not e.filler)
        if said and turn.turn_id != exclude:
            return said
    return ""


def _action_head(tool: str, data: Mapping[str, Any]) -> str:
    """Тул, ключевой аргумент (``knowledge.WINDOW_ACTION_ARG``) и что именно заказано
    (``knowledge.WINDOW_ACTION_DETAILS``): ``request_music track (text: ровный ритм; mood: спокойная)``."""
    field_name = kn.WINDOW_ACTION_ARG.get(tool)
    arg = data.get(field_name) if field_name else None
    head = f"{tool} {arg}" if arg not in (None, "") else tool
    named = kn.WINDOW_ACTION_DETAILS.get(tool, ())
    details = [f"{name}: {data[name]}" for name in named if data.get(name) not in (None, "")]
    return f"{head} ({'; '.join(details)})" if details else head


def _outcome_note(tool: str, status: str, reason: Any, data: Mapping[str, Any]) -> str:
    """Исход по ДАННЫМ результата словами окна (``knowledge.WINDOW_OUTCOME_NOTES``): по ключу фразы исхода
    (``respond.phrase_key`` - одна таблица ``TOOL_PHRASES`` по данным и для речи, и для окна). Тула нет в каталоге
    (запись выступления ``perform``) - слов нет."""
    if tool not in kn.TOOL_CLASSES:
        return ""
    result = ActionResult("", 0, "", tool, kn.call_class(tool, data), status, reason, data)
    return kn.WINDOW_OUTCOME_NOTES.get(phrase_key(result) or "", "")


def _action_label(record: Mapping[str, Any]) -> str:
    """Одно действие хода словами кода: ``play_animation sad — сделано``, ``play_sound robot_alert — отказ (busy)``,
    ``stop_music — сделано, ничего не играло`` (исход по данным)."""
    tool, status, reason = str(record.get("tool", "")), str(record.get("status", "")), record.get("reason")
    data = record.get("data") or {}
    note = _outcome_note(tool, status, reason, data)
    said = kn.WINDOW_ACTION_STATUS.get(status, status) + (f", {note}" if note else "")
    return f"{_action_head(tool, data)} — {said}" + (f" ({reason})" if reason else "")


def _action_reply(lead: Sequence[WindowEntry], entries: Sequence[WindowEntry], face: str = "") -> List[WindowEntry]:
    """Ход отработан действиями, а ответа словами в окне нет: реплика робота из исходов этих действий.
    Без неё реплика человека висит в истории без ответа, и модель «догоняет» её - повторяет прошлое действие. Строится
    при каждой выдаче окна, поэтому поздний итог (:meth:`TurnLog.late`) и конец выступления видны в ней сразу. Действий
    нет, но ход ответил лицом (``face``, :meth:`TurnLog.faced`) - реплика о показанном лице (ответ одним лицом
    тоже ответ, иначе модель «догоняет» его - победа → грусть). Ход без реплики человека, без действий и лица или с
    прозвучавшим ответом - без неё. Заглушка ожидания (``WindowEntry.filler``) - не ответ: ход «Секунду, думаю.» +
    клип Химеры без неё выглядел в окне ходом без действия, и на «так что будет битбокс или нет» модель ответила
    «зажевало» (rob_box_project#5572, живые ходы 12.12 14:15Z и 14:18Z)."""
    if not lead or any(e.role == ASSISTANT and not e.filler for e in entries):
        return []
    labels = [_action_label(e.content) for e in entries if e.role == TOOL]
    if labels:
        return [WindowEntry(ASSISTANT, kn.WINDOW_ACTIONS_REPLY.format(actions="; ".join(labels)))]
    return [WindowEntry(ASSISTANT, kn.WINDOW_FACE_REPLY.format(face=face))] if face else []


def _sounding(speech: Mapping[str, Tuple[str, str]], fillers: Set[str], turn_id: str,
              heard_user: bool) -> List[WindowEntry]:
    """Реплики хода, отданные владельцу речи и ещё не отзвучавшие, - меткой ``WINDOW_SOUNDING_REPLY`` (#4207).
    Ход без реплики человека (приветствие, #4751) метку не ставит: в историю входит только ``spoken``."""
    if not heard_user:
        return []
    return [WindowEntry(ASSISTANT, kn.WINDOW_SOUNDING_REPLY.format(text=text))
            for speech_id, (owner, text) in speech.items() if owner == turn_id and speech_id not in fillers]


def _tool_content(result: Any) -> Mapping[str, Any]:
    """Исход тула для окна модели: ``data`` обрезано до ``kn.WINDOW_TOOL_DATA_CHARS``.

    Полный ответ тула в окне не нужен, а стоит дорого: один поиск в интернете (5 результатов со сниппетами) —
    ~4000 токенов и больше бюджета окна ``TURN_WINDOW_MAX_TOKENS``, после чего ``TurnLog.window`` выбрасывает
    всю историю разговора целиком (живой замер 08.11 на колонке: ``окно после хода: записей 3, токенов 3994``,
    и следующий ход модель видела без прошлого). Что искали и что вышло — в записи остаётся.
    """
    data = dict(getattr(result, "data", None) or {})
    out: Dict[str, Any] = {"tool": result.tool, "status": result.status}
    if getattr(result, "reason", None):
        out["reason"] = result.reason
    if data:
        out["data"] = dict(_bounded_data(data, kn.WINDOW_TOOL_DATA_CHARS))
    return MappingProxyType(out)


def _bounded_data(data: Mapping[str, Any], limit: int) -> Mapping[str, Any]:
    """Сжатие ответа тула для окна: полный JSON не влезает — оставляем структуру, но короче.

    Не режем текст посередине (модель получала бы битый JSON): у списков остаются первые
    ``kn.WINDOW_TOOL_ITEMS`` элементов, у строк — первые ``kn.WINDOW_TOOL_TEXT_CHARS`` знаков,
    в ``truncated`` видно, сколько было и сколько осталось. Совсем не влезло — плоский ``preview``.
    """
    text = json.dumps(data, ensure_ascii=False, separators=(",", ":"), default=_plain)
    if len(text) <= limit:
        return data
    compact = dict(_compact(data))
    compact["truncated"] = {"chars": len(text), "kept_items": kn.WINDOW_TOOL_ITEMS,
                            "kept_text_chars": kn.WINDOW_TOOL_TEXT_CHARS}
    squeezed = json.dumps(compact, ensure_ascii=False, separators=(",", ":"), default=_plain)
    if len(squeezed) <= limit:
        return MappingProxyType(compact)
    return MappingProxyType({"truncated": {"chars": len(text)}, "preview": squeezed[:limit]})


def _compact(value: Any) -> Any:
    """Компактная копия данных тула: списки — первые ``WINDOW_TOOL_ITEMS``, строки — до ``WINDOW_TOOL_TEXT_CHARS``."""
    if isinstance(value, str):
        return value if len(value) <= kn.WINDOW_TOOL_TEXT_CHARS else value[:kn.WINDOW_TOOL_TEXT_CHARS] + "…"
    if isinstance(value, Mapping):
        return {key: _compact(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        head = [_compact(item) for item in value[: kn.WINDOW_TOOL_ITEMS]]
        if len(value) > kn.WINDOW_TOOL_ITEMS:
            head.append({"omitted": len(value) - kn.WINDOW_TOOL_ITEMS})
        return head
    return value


#: Наблюдатель исходов (``TurnLog(on_outcome=...)``): исход как его отдал исполнитель (``ActionResult``, ``turn_id`` —
#: id вызова ``<ход>/<n>``), выступление — ``ActionResult`` тула ``perform`` класса ``PERFORM_CLASS`` с id
#: ``<ход>/perform`` и видом в ``data["kind"]``. Наблюдатель судит исход сам (``respond.failed``/``asks``), поэтому
#: получает результат целиком, а не запись окна. Его ведёт журнал смены (``shift_log``).
OnOutcome = Callable[[ActionResult], None]


class TurnLog:
    """Ходы одной сессии агента: что сказал человек, что прозвучало, чем кончились действия.

    ``on_outcome`` получает каждый исход, что журнал принял (результат, выступление; поздний итог — даже когда ход уже
    выпал из окна): журнал смены живёт дольше сессии и окна."""

    def __init__(self, max_turns: int = kn.TURN_WINDOW_MAX_TURNS, max_tokens: int = kn.TURN_WINDOW_MAX_TOKENS,
                 estimate: Callable[[str], int] = estimate_tokens, on_outcome: Optional[OnOutcome] = None) -> None:
        self._max_turns = max_turns
        self._max_tokens = max_tokens
        self._estimate = estimate
        self._on_outcome = on_outcome
        self._turns: "OrderedDict[str, _Turn]" = OrderedDict()
        self._speech: Dict[str, Tuple[str, str]] = {}  # speech_id → (turn_id, текст)
        self._fillers: Set[str] = set()  # speech_id реплик, отданных как заглушка ожидания (:meth:`said`, ``filler``)
        self._started: Set[str] = set()  # speech_id реплик, которые владелец речи уже начал (:meth:`started`)
        self._performs: Dict[str, str] = {}  # turn_id → kind выступления, запись которого в окне ещё можно обновить
        #: ``ActionResult.turn_id`` действия (``<ход>/<n>``) → (ход, его запись в окне, исход) — для :meth:`late`.
        self._actions: Dict[str, Tuple[str, WindowEntry, Any]] = {}

    def begin(self, turn_id: str, epoch: int, text: str, speaker: str = "",
              heard: Sequence[Tuple[str, str]] = ()) -> None:
        """Ход начался: ``text`` — реплика человека, как её взял код (пустая — ход без слов, в окно не идёт).
        ``heard`` — подхват бэклога ``(кто, фраза)``: в окно идут эти фразы со своими авторами, а не ``text``."""
        lead = tuple(WindowEntry(USER, t.strip(), who) for who, t in heard if t and t.strip())
        self._turns[turn_id] = _Turn(turn_id, int(epoch), (text or "").strip(), speaker, heard=lead)
        self._trim()

    def said(self, turn_id: str, speech_id: str, text: str, delivered: bool = False, filler: bool = False) -> None:
        """Агент отдал реплику владельцу речи. В окно она попадёт по :meth:`spoken`; ``delivered`` — текстовый
        канал (телеграм): текст доставлен целиком сразу. ``filler`` — заглушка ожидания (промежуточная фраза кода,
        ``turn.progress_due``): в окне есть, повтором («повтори») не становится (n808)."""
        if turn_id not in self._turns or not text:
            return
        if delivered:
            self._add(turn_id, WindowEntry(ASSISTANT, text, voiced=True, filler=filler))
        else:
            self._speech[speech_id] = (turn_id, text)
            if filler:
                self._fillers.add(speech_id)

    def spoken(self, speech_id: str, spoken_chars: int) -> Optional[str]:
        """Реплика отзвучала (``finished``/``cancelled``/``rejected``): в окно — озвученная часть. Чужая или
        старой сессии реплика — ``None``, ничего не меняется."""
        turn_id, text = self._speech.pop(speech_id, (None, ""))
        filler = speech_id in self._fillers
        self._fillers.discard(speech_id)
        self._started.discard(speech_id)
        part = text[:max(0, int(spoken_chars or 0))].strip()
        if turn_id is None or not part:
            return None
        self._add(turn_id, WindowEntry(ASSISTANT, part, voiced=True, filler=filler))
        return part

    def speech(self, speech_id: str) -> Optional[Tuple[str, str]]:
        """``(turn_id, текст)`` реплики, которая ещё не отзвучала; чужая или уже отзвучавшая — ``None``."""
        return self._speech.get(speech_id)

    def last_spoken(self, exclude: str = "") -> str:
        """Последняя ОЗВУЧЕННАЯ реплика робота в журнале сессии (Tier-1 «повтори»): то, что прозвучало
        (:meth:`spoken`; у текстового канала - доставленный текст) в последнем ходе, где робот говорил, по порядку.
        Метки кода в окне («[ответ действием: …]», «[рот заклеен — молчу]») - не слова робота, их не повторяем; фразу,
        которую опроверг поздний итог (:meth:`late`), - тоже; заглушку ожидания («Сейчас, соображаю.», ``filler``) -
        тоже: повтор говорит ответ, а не «соображаю» (n808). ``exclude`` - ход, который просит повтор. Робот ещё
        ничего не сказал (новая сессия) - «»."""
        return _last_voiced(list(self._turns.values()), exclude)

    def mark(self, turn_id: str, mark: str) -> bool:
        """Ход закрыт без слов робота по причине кода: ``mark`` (``knowledge.WINDOW_MUTED_MARK``,
        ``WINDOW_SILENCE_MARKS``) - реплика робота в окне после реплики человека (ход тишины - «рот заклеен»).
        Решает код по событию хода (``hold_silence``, Tier-1 тишины), не слова модели. Пустая метка или хода нет в
        журнале (выпал из окна, новая сессия) - ``False``, не пишется."""
        return bool(mark) and self._add(turn_id, WindowEntry(ASSISTANT, mark)) is not None

    def result(self, turn_id: str, result: Any, owner: Optional[str] = None) -> None:
        """Результат действия хода (``ActionResult``) — структурой; ``owner`` — чья память была у хода при исполнении
        (``memory.memory_owner``). Отказ памяти из ``WINDOW_DROPPED_REJECTS`` в окно не идёт: модель не должна
        помнить отклонённый факт, чтобы не перенести его в ход другого человека."""
        if result.status == "rejected" and result.reason in kn.WINDOW_DROPPED_REJECTS.get(result.tool, ()):
            return
        self._outcome(result)
        entry = self._add(turn_id, WindowEntry(TOOL, _tool_content(result), owner=owner))
        if entry is not None:
            self._actions[result.turn_id] = (turn_id, entry, result)

    def late(self, result: Any, phrase_of: Callable[[Any], Optional[str]]) -> bool:
        """Поздний итог действия (``Executor.on_late``: ``done``/``rejected`` после ``timeout`` или ``pending``):
        запись его исхода в окне заменяется итогом владельца на месте. Фраза кода о прежнем ``timeout`` («Музыка пока
        не заиграла.», ``phrase_of`` — как её строит ход) из окна уходит — и прозвучавшая, и та, что ещё звучит: модель
        на следующем ходу видит правду, а не таймаут (n809). Фраза позднего итога входит в окно обычным путём
        (:meth:`said` → :meth:`spoken`). Действия нет в журнале (ход выпал из окна, новая сессия) — ``False``."""
        self._outcome(result)
        known = self._actions.get(result.turn_id)
        turn = self._turns.get(known[0]) if known is not None else None
        if turn is None:
            return False
        _, entry, before = known
        fresh = WindowEntry(TOOL, _tool_content(result), owner=entry.owner)
        turn.entries = [fresh if e is entry else e for e in turn.entries]
        self._actions[result.turn_id] = (turn.turn_id, fresh, result)
        _supersede(turn, phrase_of(before) if before.status == "timeout" else None)
        return True

    def performed(self, turn_id: str, kind: str, status: str, segments_done: Optional[int] = None) -> bool:
        """Исход выступления хода (``kind`` - сказка/рэп/..., ``status`` - ``PERFORM_*``): запись ``tool`` ``perform``
        закрывает просьбу, на которую выступление отвечает. Одна запись на выступление: старт кладёт её,
        конец/стоп обновляет на месте. Хода нет в журнале (выпал из окна, новая сессия) - ``False``, в окно не пишется,
        но наблюдатель исходов исход получает: журнал смены живёт дольше окна, и его запись «идёт» иначе висела бы
        вечно."""
        turn = self._turns.get(turn_id)
        data: Dict[str, Any] = {"kind": kind or self._performs.get(turn_id, "")}
        if segments_done is not None:
            data["segments_done"] = int(segments_done)
        self._outcome(ActionResult(f"{turn_id}/{PERFORM_TOOL}", turn.epoch if turn is not None else 0, "",
                                   PERFORM_TOOL, PERFORM_CLASS, status, data=MappingProxyType(dict(data))))
        if turn is None:
            return False
        entry = WindowEntry(TOOL, MappingProxyType({"tool": PERFORM_TOOL, "status": status, "data": data}))
        slot = next((i for i, e in enumerate(turn.entries) if _is_perform(e)), None)
        if slot is None:
            turn.entries.append(entry)
        else:
            turn.entries[slot] = entry
        self._performs[turn_id] = data["kind"]
        return True

    def performance_ended(self, turn_id: str, end_reason: str, segments_done: int = 0) -> bool:
        """Выступление кончилось (``block_end`` владельца: ``done``/``stopped``/``halt``/``lost``): статус строит
        код (:func:`perform_status`), а не слова модели. ``turn_id`` - ход, чей старт открыл блок (его id несёт
        ``block_end``), но выступление одно за раз, и конец закрывает все записи ``PERFORM_STARTED``: правка идущего
        («добавь куплет», «добавь бит») тоже записана «идёт» своим ходом (``note_perform_start``), а владелец её конец
        под её ход не присылает. Без этого запись правки висела бы «идёт» до выпадения хода из окна, и
        :meth:`performing` молчал бы об успехе музыки уже после выступления. Закрыта хоть одна запись -
        ``True``."""
        status = perform_status(end_reason)
        closed = self.performed(turn_id, "", status, segments_done)
        for other in self._started_performs():
            closed = self.performed(other, "", status, segments_done) or closed
        return closed

    def faced(self, turn_id: str, face: str) -> bool:
        """Ход ответил лицом: ``face`` - показанное словами кода (``expression.face_label``), как его показал итог хода
        (``turn.done_expression``). Запись в окне - реплика робота после реплики человека, если у хода нет ни действий,
        ни прозвучавшей речи (:func:`_action_reply`). Хода нет в журнале (выпал из окна, новая сессия) или
        показывать нечего (``face`` пусто) - ``False``, не пишется."""
        turn = self._turns.get(turn_id)
        if turn is None or not face:
            return False
        turn.faced = face
        return True

    def performing(self) -> bool:
        """Выступление идёт: его запись в окне стоит на ``PERFORM_STARTED`` - старт владельцем взят
        (``note_perform_start``), конца (:meth:`performance_ended`: ``block_end`` владельца) ещё не было. Решает код по
        событиям владельца: по этому признаку исход «музыка пошла» посреди выступления не озвучивается."""
        return bool(self._started_performs())

    def _started_performs(self) -> List[str]:
        """Ходы, чья запись выступления в окне стоит на ``PERFORM_STARTED`` (старт владелец взял, конца не было)."""
        return [turn.turn_id for turn in self._turns.values()
                if any(_is_perform(e) and e.content.get("status") == PERFORM_STARTED for e in turn.entries)]

    def window(self, exclude: str = "") -> Tuple[WindowEntry, ...]:
        """Окно для LLM: ходы по порядку, новые важнее; лишние по числу и токенам выпадают целиком с начала.
        ``exclude`` — ход, который сейчас спрашивает модель: он считается в размер, но в окно не выдаётся."""
        turns = [(t.turn_id, self._entries(t)) for t in self._turns.values()]
        turns = [t for t in turns if t[1]][-self._max_turns:]
        while len(turns) > 1 and self._tokens([t[1] for t in turns]) > self._max_tokens:
            turns.pop(0)
        return tuple(e for turn_id, t in turns if turn_id != exclude for e in t)

    def tokens(self) -> int:
        """Оценка размера окна в токенах (то, что уйдёт модели)."""
        return sum(self._estimate(e.text()) for e in self.window())

    def reset(self) -> None:
        """Новая сессия: окно и ожидающие реплики очищены."""
        self._turns.clear()
        self._speech.clear()
        self._fillers.clear()
        self._started.clear()
        self._performs.clear()
        self._actions.clear()

    def _outcome(self, result: ActionResult) -> None:
        if self._on_outcome is not None:
            self._on_outcome(result)

    def _entries(self, turn: _Turn) -> List[WindowEntry]:
        lead = list(turn.heard) or ([WindowEntry(USER, turn.user, turn.speaker)] if turn.user else [])
        entries = list(turn.entries) + _sounding(self._speech, self._fillers, turn.turn_id, bool(lead))
        return lead + entries + _action_reply(lead, entries, turn.faced)

    def _tokens(self, turns: List[List[WindowEntry]]) -> int:
        return sum(self._estimate(e.text()) for t in turns for e in t)

    def _add(self, turn_id: str, entry: WindowEntry) -> Optional[WindowEntry]:
        """Запись в окно хода; реплика робота — без фраз, опровергнутых поздним итогом. Что легло — или ``None``."""
        turn = self._turns.get(turn_id)
        kept = _unsaid(entry, turn.superseded) if turn is not None else None
        if turn is not None and kept is not None:
            turn.entries.append(kept)
        return kept

    def _trim(self) -> None:
        """Память журнала ограничена окном: старше ``max_turns`` ходов не хранится (и их реплики — тоже)."""
        while len(self._turns) > self._max_turns:
            gone, _ = self._turns.popitem(last=False)
            self._speech = {sid: v for sid, v in self._speech.items() if v[0] != gone}
            self._fillers &= set(self._speech)
            self._started &= set(self._speech)
            self._actions = {ref: v for ref, v in self._actions.items() if v[0] != gone}
            self._performs.pop(gone, None)


def results_of(log: TurnLog, turn_id: str) -> Tuple[WindowEntry, ...]:
    """Записи ``tool`` самого хода ``turn_id``: исходы, что он уже исполнил. Окно (:meth:`TurnLog.window`) их не выдаёт -
    ход, что спрашивает модель, из него исключён; нужны остатку фразы после ясного стопа (``turn._tier1_then_rest``), чьё
    стоп-действие исполнено ДО вызова модели в том же ходе (n709). Хода нет в журнале - ``()``. Свободная
    функция модуля журнала, а не метод: класс журнала на пороге бюджета (``class_budget``)."""
    turn = log._turns.get(turn_id)
    return tuple(e for e in turn.entries if e.role == TOOL) if turn is not None else ()


def action_ended(log: TurnLog, ref: str, status: str, reason: Optional[str] = None) -> bool:
    """Действие шло (исход ``pending``), и его владелец сообщил конец событием своего запроса ``ref`` - id из поля
    ``knowledge.OWNER_REQUEST_FIELD`` данных исхода (клип Химеры: запрос звука, rob_box_project#5748). Запись действия
    в окне заменяется итогом на месте, как у позднего итога (:meth:`TurnLog.late`): ``done`` - доиграл, ``cancelled`` -
    оборвали, ``rejected`` - не вышло; наблюдатель исходов итог получает. Слов об итоге нет: звук и его обрыв человек
    слышит сам, а модель на следующем ходу видит правду. Эпоху журнал не спрашивает: «стоп» посреди клипа начинает
    новую эпоху, а запись о клипе закрыть всё равно надо. Идущего действия с таким запросом нет (чужой звук, конец уже
    записан, ход выпал из окна, новая сессия) - ``False``. Свободная функция, как :func:`results_of`: класс журнала
    на пороге бюджета."""
    if not ref:
        return False
    for _, _, before in tuple(log._actions.values()):
        if before.status == "pending" and before.data.get(kn.OWNER_REQUEST_FIELD) == ref:
            return log.late(_ended(before, status, reason), lambda _before: None)
    return False


def _ended(before: ActionResult, status: str, reason: Optional[str]) -> ActionResult:
    """Итог действия, что шло: данные вызова те же, а копии статуса и причины, которые тул сам положил в данные
    (``status: pending``, ``reason: started``), - по итогу: запись окна не называет двух разных статусов."""
    data = dict(before.data)
    for key, value in (("status", status), ("reason", reason or "")):
        if key in data:
            data[key] = value
    return replace(before, status=status, reason=reason, data=MappingProxyType(data))


def note_started(log: TurnLog, speech_id: str) -> None:
    """Владелец речи начал реплику (``SpeechEvent started``): она звучит. Чужая или уже отзвучавшая — мимо.
    Свободная функция, как :func:`results_of`: класс журнала на пороге бюджета."""
    if speech_id in log._speech:
        log._started.add(speech_id)


#: Где реплика, отданная владельцу речи (:func:`speech_state`).
SPEECH_WAITING, SPEECH_SOUNDING, SPEECH_OVER = "waiting", "sounding", "over"


def speech_state(log: TurnLog, speech_id: str) -> str:
    """Где реплика: :data:`SPEECH_WAITING` - отдана владельцу речи и ещё не зазвучала (синтез, очередь, смена
    провайдера), :data:`SPEECH_SOUNDING` - звучит (``SpeechEvent started``), :data:`SPEECH_OVER` - отзвучала, снята или
    чужая. Свободная функция, как :func:`results_of`: класс журнала на пороге бюджета."""
    if speech_id not in log._speech:
        return SPEECH_OVER
    return SPEECH_SOUNDING if speech_id in log._started else SPEECH_WAITING


def pending_fillers(log: TurnLog, turn_id: str) -> Tuple[Tuple[str, bool], ...]:
    """Заглушки ожидания хода, которые ещё не отзвучали: ``(speech_id, уже звучит)`` по порядку отдачи. Нужны
    ходу перед клипом (``turn.settle_fillers``, rob_box_project#5572): незазвучавшую он снимает, звучащую — ждёт."""
    return tuple((speech_id, speech_id in log._started) for speech_id, (owner, _) in list(log._speech.items())
                 if owner == turn_id and speech_id in log._fillers)


def note_proactive(log: TurnLog, turn_id: str, epoch: int, speech_id: str, text: str) -> bool:
    """Реплика робота без реплики человека (#4751): тот же ``said``, в окно только по ``spoken``.

    Повтор ``speech_id``, пустой текст или чужая эпоха уже начатого хода — ``False``."""
    if not turn_id or not speech_id or not (text or "").strip() or log.speech(speech_id) is not None:
        return False
    started = log._turns.get(turn_id)
    if started is not None and started.epoch != int(epoch):
        return False
    if started is None:
        log.begin(turn_id, epoch, "")
    log.said(turn_id, speech_id, text)
    return log.speech(speech_id) is not None


def drop_proactive(log: TurnLog, speech_id: str) -> bool:
    """Приветствие не прозвучало: снять его из ожидания ``spoken`` до записи в окно. Чужого id нет — ``False``."""
    if log.speech(speech_id) is None:
        return False
    log.spoken(speech_id, 0)
    return True


def note_heard(log: TurnLog, turn_id: str, speech_id: str, text: str, spoken_chars: int) -> str:
    """Прозвучавшая часть реплики выступления — в журнал хода (n808, ADR-0148).

    Сегмент звучит у владельца выступления, мимо ``TurnEngine._say``. Без этой записи «повтори» берёт обещание
    хода или «повторять нечего», хотя человек слышал куплет. ``spoken_chars`` — сколько символов назвал владелец
    речи (``finished`` — длина текста, ``cancelled`` — оборванная часть). Пустой текст, ноль символов, чужой
    ``speech_id`` или ход вне окна — ``""``, журнал не меняется. Тот же ``speech_id`` второй раз не пишется.
    """
    part = (text or "")[:max(0, int(spoken_chars or 0))].strip()
    turn = log._turns.get(turn_id)
    if not part or not speech_id or turn is None or log.speech(speech_id) is not None:
        return ""
    if any(e.role == ASSISTANT and e.voiced and e.content == part for e in turn.entries):
        return ""
    log.said(turn_id, speech_id, text)
    return log.spoken(speech_id, spoken_chars) or ""


__all__ = ["AGGREGATE_MARK", "ASSISTANT", "OnOutcome", "PERFORM_CLASS", "PERFORM_DONE", "PERFORM_INTERRUPTED",
           "PERFORM_STARTED", "PERFORM_STOPPED", "PERFORM_TOOL", "SPEECH_OVER", "SPEECH_SOUNDING", "SPEECH_WAITING",
           "TOOL", "TurnAggregate", "TurnLog", "USER",
           "WindowEntry", "drop_proactive", "note_heard", "note_proactive", "note_started", "pending_fillers",
           "perform_status", "phrase_label", "results_of", "speaker_label", "speech_state"]

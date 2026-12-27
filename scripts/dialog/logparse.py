"""Разбор лога ``voice-assistant`` (ROS launch) на ходы диалога — общий для turn_metrics и honesty_audit.

ADR-0150 PR-0 (#3684). Только чтение лога: рантайм робота этот модуль не импортирует.

Формат строки лога::

    [dialog_node-4] [INFO] [1792499438.750290025] [dialog_node]: 📥 LLM INPUT: '...'

Строки без метки времени (дамп ``🔎 LLM REQUEST``, ``tools(48): ...``) тоже читаются: ts = None.

Ход v1 = строка ``🚀 [turn] calling process_input``. Окно хода начинается с последней фразы ``🎤 STT:`` перед ним
(якорь) и кончается перед якорем следующего хода; без STT окно начинается со строки ``🚀``.

Ход v2 = строка-агрегат ``📊 [turn]`` (:data:`rob_box_dialog.turn_log.AGGREGATE_MARK`). Итог робот пишет РАНЬШЕ
озвучки, поэтому реплика хода (``🔊 TTS``) и поздний итог его тула стоят после агрегата: окно хода кончается перед
первой строкой следующего — фразой роботу (:func:`_own_phrases`) или, у хода по поводу (встреча, приезд), формой
команды и вызовом LLM (:func:`_thinks`). Якорь — последняя фраза роботу до обдумывания; поля ``agent``/``llm_calls`` —
из самой строки. Лог супервизора с ``🛰 [tars-v2] request=`` режет :func:`split_supervisor_turns`, не этот путь.

Лог ``avatar-supervisor`` (ТАРС, оператор на движке v2) - другой формат (#4286): ход кончается строкой
``🛰 [tars-v2] request=… tools=[…]``, речь модели - поле ``speech`` в ``🔎 LLM RESPONSE``, реплика оператора - последний
``user`` первого запроса хода (:func:`split_supervisor_turns`).
"""

from __future__ import annotations

import ast
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

_TS_LINE = re.compile(
    r"^\[(?P<node>[^\]]+)\] \[(?P<level>[A-Z]+)\] \[(?P<ts>\d+\.\d+)\] \[[^\]]*\]: (?P<msg>.*)$"
)
_RAW_LINE = re.compile(r"^\[(?P<node>[^\]]+)\] (?P<msg>.*)$")

STT_MARK = "🎤 STT:"
TURN_START_MARK = "🚀 [turn] calling process_input"
TURN_END_MARK = "✅ [turn] process_input returned"
#: Итог хода v2 — тот же маркер, что ``rob_box_dialog.turn_log.AGGREGATE_MARK`` (копия строки, без импорта пакета).
TURN_AGGREGATE_MARK = "📊 [turn]"
#: Лог ``avatar-supervisor`` (ТАРС v2, #4286): конец хода; при наличии — :func:`split_turns` не режет по ``📊``.
SUPERVISOR_END_MARK = "🛰 [tars-v2] request="
LLM_REQUEST_MARK = "🔎 LLM REQUEST START"
TTS_MARK = "🔊 TTS: speech_id="
#: Реплика зазвучала (нода речи). Между ``🔊 TTS`` и ею — синтез: у потокового MiniMax около секунды.
SPEECH_STARTED_MARK = "SpeechEvent started"
LLM_OUTPUT_MARK = "📤 LLM OUTPUT:"
CODE_PHRASE_MARK = "фраза кода вместо ответа модели:"
#: Записи бэклога, отданные LLM в ход: до ADR-0150 PR-5 — блок «flushed», после — снимок ``recent_unaddressed`` (≤ 1),
#: у движка v2 — подхват по голому «робот» (``rob_box_dialog.turn.PICKUP_MARK``).
BACKLOG_FLUSH_MARKS = ("[backlog] flushed", "[backlog] recent_unaddressed", "[backlog] pickup")
BACKLOG_ACC_MARK = "[backlog] accumulated"
#: Строки движка v2 (копия ``rob_box_dialog.turn.LOG_MARK``): команда кодом без вызова LLM и форма команды — первая
#: строка обдумывания. Остальные ``[turn-v2]`` началом хода не служат: «поздний итог», «вереница» идут и после него.
TURN_V2_MARK = "🧭 [turn-v2]"
TIER1_MARK = f"{TURN_V2_MARK} tier1 kind="
TURN_FORM_MARK = f"{TURN_V2_MARK} форма команды"
#: Узел ходов v2: вызовы LLM из ``mcp_server`` (реплики диджея) — не ход.
TURN_NODE = "dialog_node"
#: ADR-0150 A5 (#3696): строка на каждый вызов LLM — ``rob_box_dialog.context.PROMPT_TOKENS_MARK``.
PROMPT_TOKENS_MARK = "🧮 [prompt] tokens="

_TOOLS_VISIBLE = re.compile(r"tools\((\d+)\):")
_TOOL_DONE = re.compile(r"Инструмент (\w+) выполнен успешно")
_TOOL_FAILED = re.compile(r"Инструмент (\w+) завершился с ошибкой")
_TURN_TOOLS = re.compile(r"tools=(\[[^\]]*\])")
_BACKLOG_ENTRIES = re.compile(r"\b(?:entries|n)=(\d+)")
_PROMPT_OVER = re.compile(r" over=(\S+)")
_TTS_TEXT = re.compile(r"text='(?P<text>.*)$")
_QUOTED_TAIL = re.compile(r"'(?P<text>.*)$")
_LLM_CALLS = re.compile(r"llm_calls=(\d+)")
_SPEECH_ID = re.compile(r"speech_id=(\w+)")
_TURN_AGENT = re.compile(r"\bagent=(\S+)")


@dataclass(frozen=True)
class LogLine:
    lineno: int
    node: str
    ts: Optional[float]
    msg: str


@dataclass(frozen=True)
class Speech:
    """Реплика, которую робот произнёс или собирался произнести; ``lines`` — все строки лога с ней."""

    text: str
    lines: Tuple[int, ...]
    kinds: Tuple[str, ...]


@dataclass
class Turn:
    index: int
    anchor_line: int  # строка 🎤 STT (или сама 🚀, если STT нет)
    start_line: int  # строка 🚀
    end_line: int  # последняя строка окна
    stt_ts: Optional[float] = None
    start_ts: Optional[float] = None
    stt_text: str = ""
    llm_calls: int = 0
    tools_visible: Optional[int] = None
    prompt_tokens: List[int] = field(
        default_factory=list
    )  # 🧮 [prompt] tokens=N — по вызову LLM (A5)
    prompt_over: List[str] = field(
        default_factory=list
    )  # блоки сверх бюджета (over=system,tools) по всем вызовам
    tools_requested: List[str] = field(
        default_factory=list
    )  # из ✅ [turn] ... tools=[...]
    tools_executed: List[str] = field(
        default_factory=list
    )  # «Инструмент X выполнен успешно» в окне
    tools_failed: List[str] = field(default_factory=list)
    first_tts_ts: Optional[float] = None
    first_tts_line: Optional[int] = None
    first_sound_ts: Optional[float] = None
    tts_texts: List[Tuple[int, str]] = field(default_factory=list)
    backlog_entries: int = 0
    speeches: List[Speech] = field(default_factory=list)
    retry: bool = (
        False  # ход без своей фразы STT (синтетический ретрай): STT-якорь унаследован от предыдущего
    )
    agent: str = (
        ""  # агент хода, если его называет формат лога (супервизор - ``operator``)
    )

    @property
    def stt_to_first_tts_ms(self) -> Optional[float]:
        if self.stt_ts is None or self.first_tts_ts is None:
            return None
        return (self.first_tts_ts - self.stt_ts) * 1000.0

    @property
    def stt_to_first_sound_ms(self) -> Optional[float]:
        """A2 (ADR-0150 §14): от распознанной фразы до первого звука ответа, мс."""
        if self.stt_ts is None or self.first_sound_ts is None:
            return None
        return (self.first_sound_ts - self.stt_ts) * 1000.0


def read_lines(path: Path) -> List[LogLine]:
    out: List[LogLine] = []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for lineno, raw in enumerate(fh, start=1):
            raw = raw.rstrip("\n")
            m = _TS_LINE.match(raw)
            if m:
                out.append(LogLine(lineno, m["node"], float(m["ts"]), m["msg"]))
                continue
            m = _RAW_LINE.match(raw)
            out.append(
                LogLine(lineno, m["node"] if m else "", None, m["msg"] if m else raw)
            )
    return out


def _speech_text(line: LogLine) -> Optional[Tuple[str, str]]:
    """``(вид, текст)`` для строки с речью, иначе ``None``. Хвостовую кавычку убираем."""
    msg = line.msg
    if TTS_MARK in msg:
        m = _TTS_TEXT.search(msg)
        return ("tts", m["text"].rstrip("'")) if m else None
    if msg.startswith(LLM_OUTPUT_MARK):
        m = _QUOTED_TAIL.search(msg)
        return ("llm_output", m["text"].rstrip("'")) if m else None
    if CODE_PHRASE_MARK in msg:
        m = _QUOTED_TAIL.search(msg.split(CODE_PHRASE_MARK, 1)[1])
        return ("code_phrase", m["text"].rstrip("'")) if m else None
    return None


def _norm(text: str) -> str:
    return " ".join(text.lower().replace("ё", "е").split())[:40]


def _group_speeches(items: Sequence[Tuple[int, str, str]]) -> List[Speech]:
    """Склеивает строки с одной и той же репликой (LLM OUTPUT → TTS) по первым 40 символам."""
    order: List[str] = []
    grouped: Dict[str, List[Tuple[int, str, str]]] = {}
    for lineno, kind, text in items:
        key = _norm(text)
        if key not in grouped:
            grouped[key] = []
            order.append(key)
        grouped[key].append((lineno, kind, text))
    result = []
    for key in order:
        rows = grouped[key]
        full = max((r[2] for r in rows), key=len)
        result.append(
            Speech(full, tuple(r[0] for r in rows), tuple(r[1] for r in rows))
        )
    return result


def _fill_window(turn: Turn, window: Sequence[LogLine]) -> None:
    speech_items: List[Tuple[int, str, str]] = []
    own_speech: Set[str] = set()  # реплики этого хода: в его окне может зазвучать и хвост прошлого
    in_turn = False
    for line in window:
        msg = line.msg
        if line.lineno == turn.start_line:
            in_turn = True
        if in_turn and LLM_REQUEST_MARK in msg:
            turn.llm_calls += 1
        if in_turn:
            m = _TOOLS_VISIBLE.search(msg)
            if m:
                turn.tools_visible = max(turn.tools_visible or 0, int(m[1]))
            if PROMPT_TOKENS_MARK in msg:
                _note_prompt(turn, msg)
        # v1 «returned» и v2-агрегат — конец учёта LLM этого хода (после — ретрай/следующий)
        if TURN_END_MARK in msg or TURN_AGGREGATE_MARK in msg:
            in_turn = False
            m = _TURN_TOOLS.search(msg)
            if m:
                turn.tools_requested = [str(t) for t in ast.literal_eval(m[1])]
        m = _TOOL_DONE.search(msg)
        if m:
            turn.tools_executed.append(m[1])
        m = _TOOL_FAILED.search(msg)
        if m:
            turn.tools_failed.append(m[1])
        if any(mark in msg for mark in BACKLOG_FLUSH_MARKS):
            m = _BACKLOG_ENTRIES.search(msg)
            turn.backlog_entries += int(m[1]) if m else 0
        speech = _speech_text(line)
        if speech:
            speech_items.append((line.lineno, speech[0], speech[1]))
            if speech[0] == "tts":
                turn.tts_texts.append((line.lineno, speech[1]))
                if turn.first_tts_ts is None and line.ts is not None:
                    turn.first_tts_ts, turn.first_tts_line = line.ts, line.lineno
        speech_id = _SPEECH_ID.search(msg)
        if speech_id and TTS_MARK in msg:
            own_speech.add(speech_id[1])
        elif speech_id and SPEECH_STARTED_MARK in msg and speech_id[1] in own_speech:
            if turn.first_sound_ts is None:
                turn.first_sound_ts = line.ts
    turn.speeches = _group_speeches(speech_items)


def _note_prompt(turn: Turn, msg: str) -> None:
    """``🧮 [prompt] tokens=N … over=a,b`` — токены вызова и блоки сверх бюджета (``-`` — нет)."""
    turn.prompt_tokens.append(int(msg.split(PROMPT_TOKENS_MARK, 1)[1].split()[0]))
    m = _PROMPT_OVER.search(msg)
    if m and m[1] != "-":
        turn.prompt_over.extend(m[1].split(","))


def _stt_anchor(lines: Sequence[LogLine], start: int, stop: int) -> int:
    """Индекс последней ``🎤 STT:`` в ``[start, stop)``; иначе ``stop`` (сама граница хода)."""
    for j in range(stop - 1, start - 1, -1):
        if STT_MARK in lines[j].msg:
            return j
    return stop


def _split_v1_turns(lines: Sequence[LogLine], starts: Sequence[int]) -> List[Turn]:
    """Ходы v1: граница — ``🚀 [turn] calling process_input``; окно от якоря STT до якоря следующего."""
    anchors: List[int] = []
    prev = -1
    for s in starts:
        anchors.append(_stt_anchor(lines, prev + 1, s))
        prev = s
    turns: List[Turn] = []
    for n, (s, a) in enumerate(zip(starts, anchors)):
        end = anchors[n + 1] - 1 if n + 1 < len(anchors) else len(lines) - 1
        stt = lines[a] if a != s else None
        turn = Turn(
            index=n + 1,
            anchor_line=lines[a].lineno,
            start_line=lines[s].lineno,
            end_line=lines[end].lineno,
            stt_ts=stt.ts if stt else None,
            start_ts=lines[s].ts,
            stt_text=stt.msg.split(STT_MARK, 1)[1].strip() if stt else "",
        )
        if stt is None and turns:
            turn.retry, turn.stt_ts, turn.stt_text = (
                True,
                turns[-1].stt_ts,
                turns[-1].stt_text,
            )
        _fill_window(turn, lines[a : end + 1])
        turns.append(turn)
    return turns


def _apply_aggregate(turn: Turn, msg: str) -> None:
    """Поля агрегата v2 (``turn_log.TurnAggregate.log_line``) — источник llm_calls/agent, не эвристика окна."""
    m = _LLM_CALLS.search(msg)
    if m:
        turn.llm_calls = int(m[1])
    m = _TURN_AGENT.search(msg)
    if m:
        turn.agent = m[1]


def _thinks(line: LogLine) -> bool:
    """Строка обдумывания хода v2: форма команды, команда кодом или вызов LLM узлом диалога."""
    if TURN_FORM_MARK in line.msg or TIER1_MARK in line.msg:
        return True
    return LLM_REQUEST_MARK in line.msg and line.node.startswith(TURN_NODE)


def _own_phrases(lines: Sequence[LogLine]) -> List[int]:
    """Индексы фраз, принятых роботом на свой счёт: чужую речь он следом за ``🎤 STT:`` отмечает строкой бэклога."""
    own: List[int] = []
    for j, line in enumerate(lines):
        if STT_MARK in line.msg:
            own.append(j)
        elif BACKLOG_ACC_MARK in line.msg and own:
            own.pop()
    return own


def _first(indexes: Sequence[int], start: int, stop: int) -> int:
    """Первый индекс из ``indexes`` в ``[start, stop)``; нет такого — ``stop``."""
    return next((j for j in indexes if start <= j < stop), stop)


def _split_v2_turns(lines: Sequence[LogLine], ends: Sequence[int]) -> List[Turn]:
    """Ходы v2: у каждого один ``📊 [turn]``; окно — от своей первой строки до первой строки следующего хода."""
    phrases = _own_phrases(lines)
    thoughts = [j for j, line in enumerate(lines) if _thinks(line)]
    begins = sorted(phrases + thoughts)
    turns: List[Turn] = []
    lo = heard = 0
    for n, e in enumerate(ends):
        after = ends[n + 1] if n + 1 < len(ends) else len(lines)
        stop = _first(begins, e + 1, after)
        # Фраза, сказанная посреди прошлого хода, лежит в его окне: ищем её после фразы прошлого хода, а не после окна.
        a = _first(phrases[::-1], heard, _first(thoughts, lo, e))
        stt = lines[a] if a in phrases else None
        if stt:
            heard = a + 1
        # start_line — начало окна (не агрегат): _fill_window считает LLM/тулы до 📊
        turn = Turn(
            index=n + 1,
            anchor_line=lines[a].lineno if stt else lines[e].lineno,
            start_line=lines[lo].lineno,
            end_line=lines[stop - 1].lineno,
            stt_ts=stt.ts if stt else None,
            start_ts=lines[e].ts,
            stt_text=stt.msg.split(STT_MARK, 1)[1].strip() if stt else "",
        )
        _fill_window(turn, lines[lo:stop])
        _apply_aggregate(turn, lines[e].msg)
        turns.append(turn)
        lo = stop
    return turns


def split_turns(lines: Sequence[LogLine]) -> List[Turn]:
    """Режет лог на ходы v1 (``🚀 process_input``) или v2 (``📊 [turn]``). Супервизор ТАРС — не здесь."""
    starts = [i for i, ln in enumerate(lines) if TURN_START_MARK in ln.msg]
    if starts:
        return _split_v1_turns(lines, starts)
    # Супервизор пишет и 📊, и 🛰: 📊 без tools/speech супервизора — ложный ход; его режет split_supervisor_turns.
    if any(SUPERVISOR_END_MARK in ln.msg for ln in lines):
        return []
    ends = [i for i, ln in enumerate(lines) if TURN_AGGREGATE_MARK in ln.msg]
    return _split_v2_turns(lines, ends) if ends else []


def load_turns(path: Path) -> List[Turn]:
    return split_turns(read_lines(path))


#: Лог ``avatar-supervisor`` (ТАРС v2, #4286): ответ модели, история запроса (конец хода — SUPERVISOR_END_MARK).
LLM_RESPONSE_MARK = "🔎 LLM RESPONSE:"
_RESPONSE_SPEECH = re.compile(r'"speech": "(?P<text>(?:[^"\\]|\\.)*)')
_HISTORY = re.compile(r"^\s*\[\d+\] (?P<role>user|assistant): '(?P<text>.*?)'?$")
_SPEAKER_TAG = re.compile(r"^\[говорит: [^\]]*\]\s*")
CONTEXT_OPEN = "<system_context>"


def _first_request(window: Sequence[LogLine]) -> List[Tuple[str, str]]:
    """``(роль, текст)`` сообщений ``user``/``assistant`` первого запроса LLM хода по порядку (история окна, последним -
    реплика этого хода)."""
    users: List[Tuple[str, str]] = []
    inside = False
    for line in window:
        if LLM_REQUEST_MARK in line.msg:
            if inside:
                break
            inside = True
            continue
        if not inside:
            continue
        if line.msg.lstrip().startswith("tools("):
            break
        m = _HISTORY.match(line.msg)
        if m:
            users.append((m["role"], m["text"]))
    return users


def _asked_before(history: Sequence[Tuple[str, str]], answer: str) -> str:
    """Реплика, на которую в истории ответ ``answer`` (его начало), - пусто, если такого ответа в истории нет."""
    head = answer[:30]
    for (role, text), (next_role, reply) in zip(history, history[1:]):
        if (
            role == "user"
            and next_role == "assistant"
            and head
            and reply.startswith(head)
        ):
            return _user_text(text)
    return ""


def _user_text(raw: str) -> str:
    """Реплика без снимка ``<system_context>`` (перевод строки в логе - экранированный repr) и метки голоса;
    снимок, обрезанный логом раньше реплики, - пусто."""
    if raw.startswith(CONTEXT_OPEN):
        raw = raw.split("\\n\\n", 1)[1] if "\\n\\n" in raw else ""
    return _SPEAKER_TAG.sub("", raw).strip()


def _supervisor_speech(window: Sequence[LogLine]) -> List[Speech]:
    """Речь модели хода: ``speech`` последнего ответа LLM с речью (строка лога обрезана - текст может быть неполным)."""
    found = [
        (ln.lineno, m["text"])
        for ln in window
        if LLM_RESPONSE_MARK in ln.msg
        for m in [_RESPONSE_SPEECH.search(ln.msg)]
        if m
    ]
    return [Speech(found[-1][1], (found[-1][0],), ("llm_response",))] if found else []


def split_supervisor_turns(lines: Sequence[LogLine]) -> List[Turn]:
    """Режет лог супервизора на ходы ТАРС: окно хода - от строки после конца прошлого хода до ``🛰 [tars-v2] request=``
    включительно. Тулы - список ``tools=[…]`` этой строки (их вызвал ход; статус по тулу супервизор не пишет).
    """
    ends = [i for i, ln in enumerate(lines) if SUPERVISOR_END_MARK in ln.msg]
    turns: List[Turn] = []
    prev = -1
    for n, e in enumerate(ends):
        window = lines[prev + 1 : e + 1]
        prev = e
        history = _first_request(window)
        if (
            turns and not turns[-1].stt_text and turns[-1].speeches
        ):  # снимок обрезал реплику: она - в истории
            turns[-1].stt_text = _asked_before(history, turns[-1].speeches[0].text)
        own = [text for role, text in history if role == "user"][-1:]
        turn = Turn(
            index=n + 1,
            anchor_line=window[0].lineno,
            start_line=window[0].lineno,
            end_line=lines[e].lineno,
            stt_text=_user_text(own[0]) if own else "",
            agent="operator",
        )
        m = _TURN_TOOLS.search(lines[e].msg)
        try:
            tools = [str(t) for t in ast.literal_eval(m[1])] if m else []
        except (ValueError, SyntaxError):
            tools = []
        turn.tools_requested, turn.tools_executed = list(tools), list(tools)
        calls = _LLM_CALLS.search(lines[e].msg)
        turn.llm_calls = int(calls[1]) if calls else 0
        turn.speeches = _supervisor_speech(window)
        turns.append(turn)
    return turns


def load_any_turns(path: Path) -> List[Turn]:
    """Ходы лога ``voice-assistant``, а если их нет - лога супервизора ТАРС."""
    lines = read_lines(path)
    return split_turns(lines) or split_supervisor_turns(lines)


def count_marks(lines: Sequence[LogLine], mark: str) -> int:
    return sum(1 for ln in lines if mark in ln.msg)

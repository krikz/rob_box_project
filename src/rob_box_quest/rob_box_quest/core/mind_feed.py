"""Экран «ГОЛОВА» мостика: события хода робота из ``/dialog/mind`` (issue #5895).

Чистая логика без ROS. Робот публикует по сообщению на событие хода (``dialog_node`` — личность, ``avatar_supervisor``
— ТАРС; ``std_msgs/String``, JSON, тема не защёлкнутая):

    {"v": 1, "t": 1797353562.5, "agent": "personality", "turn": "1fe9e2130048", "kind": "user",
     "text": "выведи задержки ллм стт ттс", "data": {"source": "voice"}}

Виды событий (``kind``):

* ``heard``   — фраза услышана, но не адресована роботу (``data.reason``: ``no_wake`` …), ``turn`` пустой;
* ``user``    — реплика хода (``data.source``: ``voice``, ``stop_reply`` …);
* ``command`` — решение модели (``data.valid``, ``reason``, ``provider``, ``tools`` — имена тулов; ``perform`` — вид
  выступления, если команда его несёт: ``song``, ``rap``, ``tale``, ``poem`` — ядро 0.7.187);
* ``action``  — тул (``data.tool``, ``status``: ``start | ok | rejected | error``, ``reason``, ``cls``);
* ``speech``  — что робот сказал (``text``, ``data.speech_id``);
* ``turn``    — итог хода (``data.latency_ms``, ``llm_calls``, ``llm_provider``, ``tokens``, ``stage``, ``status``,
  ``reason``, ``source``);
* ``chain``   — вереница (ядро 0.7.77): ``data.phase`` ``plan`` (``task``, ``steps`` — имена точек или тулов шагов),
  ``step`` (``n``, ``tool``, ``place``, ``status``) и ``end`` (``statuses``, ``stopped``, ``timed_out``); ``text`` —
  фраза плана или итога, которую робот говорит вслух. Цель маршрута (#6270, ядро 0.7.163–0.7.165): ``goal`` —
  ``{kind, target, item, done}`` (что, сколько, предмет, сколько сделано) у ``plan``, у фазы ``goal`` (новый счёт) и
  у ``end``; ``handed`` у ``end`` — вереница отдала цель новой (ход «куда ещё», ``user`` с ``source: goal``); статусы
  шага ``goal_met`` (цель выполнена — остановку не поехал) и ``goal_more`` (дорога обратно ушла новой веренице).

Здесь сообщение проверяется и превращается в событие ``mind_event`` для клиента мостика; последние события
держатся, чтобы клиент, вошедший позже, получил их снимком ``mind_snapshot``.

Безопасность — как у консоли ТАРС (``core/tars_console.py``): на шлем идут только имена тулов и коды причин.
Параметры тулов могут нести подписи и секреты, текст ошибки не пересылается. Поле ``data`` собирается по белому
списку полей своего вида; значение, не похожее на код или имя, отбрасывается целиком, а не обрезается; пустое
(``None``, ``""``) — просто не передаётся. Исключение — подписи шагов вереницы (``steps``, ``place``): это короткие
имена точек, которые робот называет вслух («208», «деканат»), до 60 знаков. Так же подписан тул встречи с человеком
(:data:`PERSON_TOOLS`) — ``label`` у ``action``: имя, к кому робот едет («Нашёл: Пётр Сергеевич» он скажет вслух);
по нему мостик знает адресата и без вереницы (#5767, стенд 18.12.2026). У прочих тулов ``label`` отбрасывается.
Счёт гостей ``group`` у ``action`` разворота к людям (ядро 0.7.183) — ``{seen, expected}`` целыми, иначе отбрасывается.
Цель маршрута ``goal`` — объект только своих полей: вид — код, числа — целые, предмет — подпись (как имя точки);
цель без вида или числа либо с негодным полем отбрасывается целиком, лишние поля объекта не передаются.
Текст есть только у ``heard``, ``user``, ``speech`` и ``chain`` — это сказанное вслух. Неизвестный ``kind`` — без
события.
"""

from __future__ import annotations

import json
import math
import re
import time
from collections import deque
from typing import Any, Callable, Iterable, Optional

SUPPORTED_VERSION = 1
KINDS = ("heard", "user", "command", "action", "speech", "turn", "chain")
# Текст на экран — только у сказанного вслух; у решений и действий текста нет (там могли бы оказаться параметры).
TEXT_KINDS = frozenset({"heard", "user", "speech", "chain"})
# Длиннее реплика в блок экрана не помещается; издатель режет до того же.
MAX_TEXT = 300
# Сколько имён тулов одного решения и шагов вереницы показывать.
MAX_TOOLS = 8
MAX_STEPS = 16
# Подпись шага вереницы (имя точки) длиннее не бывает: ядро режет до того же.
MAX_LABEL = 60
# Сколько последних событий получает клиент, вошедший позже.
KEEP_EVENTS = 30
# Тулы встречи с человеком: у них подпись (``label``) — имя человека, у прочих тулов подпись — параметр и не идёт.
PERSON_TOOLS = frozenset({"find_person", "approach_person", "follow_person"})
# Больше событий в секунду — это сбой издателя, а не разговор: лишние не рассылаются.
MAX_EVENTS_PER_S = 20

# Код: причина, источник, стадия, статус — строчные латинские слова без пробелов.
_CODE = re.compile(r"[a-z0-9_.:-]{1,48}")
# Имя: тул, поставщик модели, агент; регистр любой, без пробелов и знаков присваивания.
_NAME = re.compile(r"[A-Za-z0-9_.:/-]{1,48}")
_ID = re.compile(r"[A-Za-z0-9_.:-]{1,64}")
_MAX_INT = 10**9


def _code(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and _CODE.fullmatch(value) else None


def _name(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and _NAME.fullmatch(value) else None


def _ident(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and _ID.fullmatch(value) else None


def _flag(value: Any) -> Optional[bool]:
    return value if isinstance(value, bool) else None


def _number(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return round(number, 1) if math.isfinite(number) and 0 <= number < _MAX_INT else None


def _count(value: Any) -> Optional[int]:
    if isinstance(value, bool) or not isinstance(value, int):
        return None
    return value if 0 <= value < _MAX_INT else None


def _names(value: Any) -> Optional[list[str]]:
    if not isinstance(value, (list, tuple)):
        return None
    return [name for name in (_name(item) for item in value) if name is not None][:MAX_TOOLS]


def _codes(value: Any) -> Optional[list[str]]:
    if not isinstance(value, (list, tuple)):
        return None
    return [code for code in (_code(item) for item in value) if code is not None][:MAX_STEPS]


def _label(value: Any) -> Optional[str]:
    """Имя точки шага: печатный текст без переводов строк, пробелы схлопнуты, до :data:`MAX_LABEL` знаков."""
    if not isinstance(value, str) or not value.isprintable():
        return None
    label = " ".join(value.split())
    return label if 0 < len(label) <= MAX_LABEL else None


def _labels(value: Any) -> Optional[list[str]]:
    if not isinstance(value, (list, tuple)):
        return None
    return [label for label in (_label(item) for item in value) if label is not None][:MAX_STEPS]


def _goal(value: Any) -> Optional[dict[str, Any]]:
    """Цель маршрута (ядро 0.7.163, #6270): ``kind`` (код), ``target`` (целое больше нуля), ``item`` (подпись, по
    желанию), ``done`` (целое, по желанию). Без вида или числа, с негодным полем — None; лишние поля не идут."""
    if not isinstance(value, dict):
        return None
    kind, target = _code(value.get("kind")), _count(value.get("target"))
    if kind is None or target is None or target < 1:
        return None
    goal: dict[str, Any] = {"kind": kind, "target": target}
    for field, check in (("item", _label), ("done", _count)):
        raw = value.get(field)
        if raw in (None, ""):
            continue
        checked = check(raw)
        if checked is None:
            return None
        goal[field] = checked
    return goal


def _group(value: Any) -> Optional[dict[str, Any]]:
    """Счёт гостей у разворота к людям (``face_group``, ядро 0.7.183): ``seen`` — целое (люди в группе), ``expected`` —
    целое больше нуля или нет (не ждали числа). Что-то другое — None; лишние поля не идут."""
    if not isinstance(value, dict):
        return None
    seen = _count(value.get("seen"))
    expected = value.get("expected")
    if seen is None:
        return None
    if expected is None:
        return {"seen": seen, "expected": None}
    expected = _count(expected)
    if expected is None or expected < 1:
        return None
    return {"seen": seen, "expected": expected}


_CHECKS: dict[str, Callable[[Any], Any]] = {
    "code": _code,
    "name": _name,
    "id": _ident,
    "bool": _flag,
    "num": _number,
    "int": _count,
    "names": _names,
    "codes": _codes,
    "label": _label,
    "labels": _labels,
    "goal": _goal,
    "group": _group,
}

# Белый список полей data на вид события: имя поля -> проверка значения.
DATA_FIELDS: dict[str, dict[str, str]] = {
    "heard": {"reason": "code"},
    "user": {"source": "code"},
    # perform — вид выступления команды (ядро 0.7.187): код ``song | rap | tale | poem``; слова — у клиента
    "command": {"valid": "bool", "reason": "code", "provider": "name", "tools": "names", "perform": "code"},
    "action": {"tool": "name", "status": "code", "reason": "code", "cls": "code", "label": "label", "group": "group"},
    "speech": {"speech_id": "id"},
    "turn": {
        "latency_ms": "num",
        "llm_calls": "int",
        "llm_provider": "name",
        "tokens": "int",
        "stage": "code",
        "status": "code",
        "reason": "code",
        "source": "code",
    },
    "chain": {
        "phase": "code",
        "task": "code",
        "steps": "labels",
        "n": "int",
        "tool": "name",
        "place": "label",
        "status": "code",
        "statuses": "codes",
        "stopped": "bool",
        "timed_out": "bool",
        "goal": "goal",
        "handed": "bool",
    },
}


def _data(kind: str, raw: Any) -> tuple[dict[str, Any], int]:
    """Поля ``data`` по белому списку вида и число отброшенных значений."""
    if not isinstance(raw, dict):
        return {}, 0
    data: dict[str, Any] = {}
    dropped = 0
    for field, check in DATA_FIELDS[kind].items():
        if raw.get(field) in (None, ""):
            continue  # пустое — «нет значения», а не мусор: ядро шлёт reason=None у годной команды
        if field == "label" and raw.get("tool") not in PERSON_TOOLS:
            continue  # подпись не тула встречи — его параметр: на шлем не идёт и мусором не считается
        value = _CHECKS[check](raw[field])
        if value is None:
            dropped += 1
        else:
            data[field] = value
    return data, dropped


def _text(kind: str, raw: Any) -> str:
    if kind not in TEXT_KINDS or not isinstance(raw, str):
        return ""
    text = " ".join(raw.split())
    return text if len(text) <= MAX_TEXT else text[: MAX_TEXT - 1] + "…"


def _robot_time(raw: Any) -> Optional[float]:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(float(raw)):
        return None
    return round(float(raw), 3)


def _header(payload: dict) -> tuple[Optional[tuple[str, str, str, float]], Optional[str]]:
    """Вид, агент, ход и время события — или замечание, почему события нет."""
    if payload.get("v") != SUPPORTED_VERSION:
        return None, f"версия {payload.get('v')!r}, нужна {SUPPORTED_VERSION}"
    kind = payload.get("kind")
    if kind not in KINDS:
        return None, f"неизвестный вид {str(kind)[:24]!r}"
    agent = _name(payload.get("agent"))
    if agent is None:
        return None, f"агент {str(payload.get('agent'))[:24]!r} — не имя"
    turn = payload.get("turn", "")
    if turn != "" and _ident(turn) is None:
        return None, "ход — не идентификатор"
    robot_time = _robot_time(payload.get("t"))
    if robot_time is None:
        return None, "нет времени t"
    return (kind, agent, turn, robot_time), None


def parse_mind(text: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """Сообщение темы → (событие, замечание).

    Событие — ``{"agent", "turn", "kind", "text", "t", "data"}`` или None, если сообщение не годится. Замечание — что
    в сообщении не так (None — всё годно); отброшенное поле ``data`` события не прячет, о нём говорит замечание.
    """
    try:
        payload = json.loads(text or "")
    except (json.JSONDecodeError, TypeError):
        return None, "не JSON"
    if not isinstance(payload, dict):
        return None, "не объект JSON"
    header, note = _header(payload)
    if header is None:
        return None, note
    kind, agent, turn, robot_time = header
    data, dropped = _data(kind, payload.get("data"))
    event = {
        "agent": agent,
        "turn": turn,
        "kind": kind,
        "text": _text(kind, payload.get("text")),
        "t": robot_time,
        "data": data,
    }
    return event, (f"{kind}: отброшено полей data, не похожих на код или имя: {dropped}" if dropped else None)


class MindRelay:
    """Связка темы ``/dialog/mind`` с клиентами мостика: колбэки подписки и таймера (ADR-0145 — вне QuestNode).

    ``tasks`` — доска задач ``/dialog/tasks`` (core/mind_tasks.py, ``MindTasks``): её колбэк — :meth:`on_tasks`,
    а вошедший позже получает её вместе со снимком событий."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], Any],
        session_ids: Callable[[], Iterable[Any]],
        log_warning: Callable[[str], Any],
        now: Callable[[], float] = time.time,
        tasks: Any = None,
    ) -> None:
        self._broadcast = broadcast
        self._session_ids = session_ids
        self._log_warning = log_warning
        self._now = now
        self._tasks = tasks
        self._events: deque[dict[str, Any]] = deque(maxlen=KEEP_EVENTS)
        self._seq = 0
        self._sessions: frozenset = frozenset()
        self._window_start = 0.0
        self._window_count = 0
        self._last_note: Optional[str] = None

    @property
    def seq(self) -> int:
        return self._seq

    def _note(self, note: Optional[str]) -> None:
        """Замечание уходит в журнал один раз подряд, а не с каждым сообщением."""
        if note is not None and note != self._last_note:
            self._log_warning(f"🧠 [#5895] ГОЛОВА: {note}")
        self._last_note = note

    def _send(self, event: dict[str, Any]) -> None:
        try:
            self._broadcast(event)
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять узел
            self._note(f"{event.get('type')} не разослан: {error}")

    def _over_rate(self, now: float) -> bool:
        if now - self._window_start >= 1.0:
            self._window_start = now
            self._window_count = 0
        self._window_count += 1
        return self._window_count > MAX_EVENTS_PER_S

    def on_message(self, msg: Any) -> None:
        """Колбэк ``/dialog/mind``: событие — всем клиентам и в память для вошедших позже."""
        event, note = parse_mind(getattr(msg, "data", None))
        self._note(None if note is None else f"/dialog/mind: {note}")
        if event is None:
            return
        now = self._now()
        if self._over_rate(now):
            self._note(f"/dialog/mind: больше {MAX_EVENTS_PER_S} событий в секунду — лишние не рассылаются")
            return
        self._seq += 1
        out = {"type": "mind_event", "seq": self._seq, **event, "ts_ms": int(now * 1000)}
        self._events.append(out)
        self._send(out)

    def on_tasks(self, msg: Any) -> None:
        """Колбэк ``/dialog/tasks``: доска задач — всем клиентам (тема шлёт только перемены, частоты нет)."""
        if self._tasks is None:
            return
        event, note = self._tasks.on_message(getattr(msg, "data", None))
        self._note(None if note is None else f"/dialog/tasks: {note}")
        if event is not None:
            self._send(event)

    def snapshot(self) -> Optional[dict[str, Any]]:
        """Последние события одним сообщением; событий не было — None."""
        if not self._events:
            return None
        return {
            "type": "mind_snapshot",
            "seq": self._seq,
            "events": list(self._events),
            "ts_ms": int(self._now() * 1000),
        }

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: подключился новый клиент — всем уходит снимок (у кого он есть, тот пропустит)."""
        try:
            sessions = frozenset(self._session_ids())
        except Exception as error:  # noqa: BLE001 — сервер сеансов ещё не поднят или уже остановлен
            self._note(f"нет списка сеансов: {error}")
            return
        joined = sessions - self._sessions
        self._sessions = sessions
        if not joined:
            return
        # Сначала события, потом доска: доска — «сейчас», она поправляет то, что клиент собрал из событий.
        for event in (self.snapshot(), self._tasks.event() if self._tasks is not None else None):
            if event is not None:
                self._send(event)

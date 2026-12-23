"""Панель «КОД» мостика: живой код трека, который робот играет прямо сейчас (#6949, Ж4).

Плеер (``mcp_server``, ``engine/live_set.LiveConductor``) на старте трека и на каждой смене вариации публикует карточку
кода в ``/voice/music/code`` (``std_msgs/String``, «защёлкнутая»); контракт — ядро,
``music_player_state.build_music_code_payload``::

    {"v": 1, "set": "set14725" | null, "track": "set14725:01:A:4ad4a752", "section": "drop" | null, "t": 1798014726.7,
     "lines": ["Clock.bpm = 102", "p1 >> jbass(offbeat, amp=0.20)", …], "changed": [1]}

``changed`` — номера строк, переписанных этим шагом. Отдельного «код погас» плеер не шлёт: карточка верна, только пока
снимок плеера ``/voice/music/state`` говорит, что играет именно этот трек. Здесь обе темы сводятся в одно событие
клиентам ``music_code``: ``playing: true`` — карточка играющего трека (на старте и на каждую смену), ``playing: false``
— код больше не звучит. Вошедший клиент получает то, что верно сейчас, по таймеру.

Порядок двух тем не обещан. Карточка нового трека может обогнать снимок плеера — тогда она ждёт снимка; может отстать
— тогда прежний код держится на экране ещё :data:`SWITCH_HOLD_S`, иначе на каждом переходе диджей-сета панель мигала
бы. Музыка смолкла — код гаснет сразу.

Ядра (``rob_box_dialog_host``) в образе консоли нет (#2138), поэтому разбор свой, по тому же контракту. Отдельный
модуль, а не методы ``QuestNode``: класс-бюджет ADR-0145.
"""

from __future__ import annotations

import json
import math
import time
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any, Callable, Iterable, Optional

#: Версия контракта карточки (``music_player_state.MUSIC_CODE_VERSION`` ядра).
CODE_VERSION = 1
#: Пределы ядра: больше строк и знаков плеер не шлёт; пришло больше — лишнее отрезается.
MAX_LINES = 60
MAX_CHARS = 120
NAME_MAX = 80
TITLE_MAX = 120
#: Сколько держать на экране прежний код, пока у нового трека карточки ещё нет, с.
SWITCH_HOLD_S = 5.0
#: Запас после ``stops_at``: конечный трек уже смолк, даже если снимок ``idle`` не дошёл (в ядре — 1 с), с.
STOPS_AT_GRACE_S = 3.0
#: Карточек в памяти: играющий трек, следующий (карточка обогнала снимок) и прежний.
KEEP_CARDS = 3


def _name(value: Any, limit: int = NAME_MAX) -> str:
    """Короткий текст одной строкой; не строка — пусто."""
    if not isinstance(value, str):
        return ""
    clean = " ".join(value.split())
    return clean if len(clean) <= limit else clean[: limit - 1].rstrip() + "…"


def _code_line(value: str) -> str:
    """Строка кода: пробелы внутри сохраняются (вид кода), непечатное — пробел."""
    return "".join(char if char.isprintable() else " " for char in value[:MAX_CHARS]).rstrip()


def _code_lines(value: Any) -> list[str]:
    """Строки кода карточки; не список строк — пусто."""
    if not isinstance(value, list) or not all(isinstance(line, str) for line in value):
        return []
    return [_code_line(line) for line in value[:MAX_LINES]]


def _changed(value: Any, count: int) -> list[int]:
    """Номера переписанных строк; не номер или вне строк — отброшено."""
    marks = value if isinstance(value, list) else []
    return sorted({mark for mark in marks if type(mark) is int and 0 <= mark < count})


def parse_music_code(raw: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """JSON ``/voice/music/code`` → карточка ``{set, track, section, lines, changed}`` и замечание для журнала."""
    try:
        data = json.loads(raw) if isinstance(raw, (str, bytes)) else None
    except ValueError:
        data = None
    if not isinstance(data, dict):
        return None, "карточка не JSON-объект"
    if data.get("v") != CODE_VERSION:
        return None, f"карточка версии {data.get('v')!r}, понимаю {CODE_VERSION}"
    track = data.get("track")
    if not isinstance(track, str) or not track.strip():
        return None, "карточка без трека"
    lines = _code_lines(data.get("lines"))
    if not lines:
        return None, "карточка без строк кода"
    return {
        "set": _name(data.get("set")) or None,
        "track": track,
        "section": _name(data.get("section")) or None,
        "lines": lines,
        "changed": _changed(data.get("changed"), len(lines)),
    }, None


@dataclass(frozen=True)
class PlayerSnapshot:
    """Нужное панели из снимка плеера ``/voice/music/state``."""

    playing: bool
    track: Optional[str] = None
    stops_at: Optional[float] = None
    title: str = ""

    def sounds(self, now: float) -> bool:
        """Музыка звучит: ``stops_at`` давно позади — трек смолк, даже если ``idle`` потерялся."""
        return self.playing and (self.stops_at is None or now <= self.stops_at + STOPS_AT_GRACE_S)


def parse_music_state(raw: Any) -> Optional[PlayerSnapshot]:
    """Снимок плеера; мусор — ``None`` (прежний снимок в силе). Старый плоский вид ``playing``/``idle`` понятен тоже."""
    text = raw.strip() if isinstance(raw, str) else ""
    if text in ("playing", "idle"):
        return PlayerSnapshot(playing=text == "playing")
    try:
        data = json.loads(text)
    except ValueError:
        return None
    if not isinstance(data, dict) or data.get("state") not in ("playing", "idle"):
        return None
    track = data.get("track_id")
    stops_at = data.get("stops_at")
    dj = data.get("dj") if isinstance(data.get("dj"), dict) else {}
    finite = isinstance(stops_at, (int, float)) and not isinstance(stops_at, bool) and math.isfinite(stops_at)
    # Сет называет себя сам («тема · трек 2 из 6»), у одиночного трека вместо названия — заказ словами.
    titles = [_name(dj.get(key), TITLE_MAX) for key in ("title", "brief", "theme")]
    return PlayerSnapshot(
        playing=data["state"] == "playing",
        track=track if isinstance(track, str) and track else None,
        stops_at=float(stops_at) if finite else None,
        title=next(filter(None, titles), ""),
    )


class MusicCodeRelay:
    """Связка тем плеера с клиентами мостика: колбэки подписок и таймера (ADR-0145 — вне QuestNode)."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], Any],
        session_ids: Callable[[], Iterable[Any]],
        log_warning: Callable[[str], Any],
        now: Callable[[], float] = time.time,
    ) -> None:
        self._broadcast = broadcast
        self._session_ids = session_ids
        self._log_warning = log_warning
        self._now = now
        self._cards: OrderedDict[str, dict[str, Any]] = OrderedDict()
        self._player: Optional[PlayerSnapshot] = None
        #: Что сейчас на экранах клиентов; ``None`` — код не звучит.
        self._shown: Optional[dict[str, Any]] = None
        self._hold_until: Optional[float] = None
        self._sessions: frozenset = frozenset()
        self._last_note: Optional[str] = None

    def _note(self, note: Optional[str]) -> None:
        """Замечание уходит в журнал один раз подряд, а не с каждым сообщением."""
        if note is not None and note != self._last_note:
            self._log_warning(f"🎛 [#6949] КОД: {note}")
        self._last_note = note

    def _send(self) -> None:
        event = {"type": "music_code", "playing": self._shown is not None, **(self._shown or {})}
        event["ts_ms"] = int(self._now() * 1000)
        try:
            self._broadcast(event)
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять узел
            self._note(f"событие не разослано: {error}")

    def _wanted(self) -> Optional[dict[str, Any]]:
        """Что должно быть на экране сейчас: карточка играющего трека, прежняя (на переходе) или ничего."""
        now = self._now()
        player = self._player
        if player is None or not player.sounds(now):
            self._hold_until = None
            return None
        card = self._cards.get(player.track) if player.track is not None else None
        if card is not None:
            self._hold_until = None
            return {**card, "title": player.title}
        if self._shown is None:
            return None
        if self._hold_until is None:
            self._hold_until = now + SWITCH_HOLD_S
        return self._shown if now < self._hold_until else None

    def _refresh(self) -> bool:
        """Разослать, если на экране должно быть другое; ``True`` — разослано."""
        wanted = self._wanted()
        if wanted == self._shown:
            return False
        self._shown = wanted
        self._send()
        return True

    def on_code(self, msg: Any) -> None:
        """Колбэк ``/voice/music/code``: карточка трека на старте и на каждой смене вариации."""
        card, note = parse_music_code(getattr(msg, "data", None))
        self._note(note)
        if card is None:
            return
        self._cards[card["track"]] = card
        self._cards.move_to_end(card["track"])
        while len(self._cards) > KEEP_CARDS:
            self._cards.popitem(last=False)
        self._refresh()

    def on_state(self, msg: Any) -> None:
        """Колбэк ``/voice/music/state``: какой трек играет; мусор прежний снимок не трогает."""
        player = parse_music_state(getattr(msg, "data", None))
        if player is None:
            return
        self._player = player
        self._refresh()

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: истёк срок трека или перехода — код гаснет; вошёл новый клиент — ему карточка."""
        sent = self._refresh()
        try:
            sessions = frozenset(self._session_ids())
        except Exception as error:  # noqa: BLE001 — сервер сеансов ещё не поднят или уже остановлен
            self._note(f"нет списка сеансов: {error}")
            return
        joined = sessions - self._sessions
        self._sessions = sessions
        # И «код не звучит» тоже: у клиента, который терял связь, на экране мог остаться код, который уже доиграл.
        if joined and not sent:
            self._send()

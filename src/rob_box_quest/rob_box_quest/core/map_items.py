"""Мебель, стены и прочитанные надписи карты на мостике (#5473, #7302, ADR-0169).

Чистая логика без ROS. Слой карты на Main рассказывает о Предметах и стенах защёлкнутой темой ``/map_layer/items``
(``rob_box_nav_common.map_layer_status``): полными записями, с позами камеры и приметами. Плану этажа нужно меньше —
как предмет зовут, где он стоит, какой он ширины и на месте ли. Надпись на плане — такой же предмет, а зовут его
текстом с таблички в кавычках. Здесь сообщение сжимается до этого и становится событием ``map_items`` для клиента
мостика; здесь же решается, пора ли событие слать.

Правило ADR-0018: нет источника — нет события. Пропавшие предметы (``gone``) на план не идут. Тема говорит только о
переменах, поэтому тишина — не признак беды: мебель и стены остаются, пока слой не расскажет о другой карте.
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Optional

from rob_box_nav_common import map_layer_status
from rob_box_nav_common.map_item_words import item_word

#: Больше на плане не читается; лишнее отбрасывается с записью в журнал.
MAX_ITEMS = 200
MAX_WALLS = 400
#: Длиннее имя в подпись не помещается.
MAX_NAME_CHARS = 48
#: Повтор без изменений: клиент, вошедший позже, получает предметы не дольше чем через столько секунд.
HEARTBEAT_S = 5.0


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return round(number, 3) if math.isfinite(number) else None


def _name(raw: dict[str, Any]) -> str:
    """Как предмет зовут: «диван Барсик», а клички нет — «диван». Те же слова, что у тулов карты."""
    class_name = raw.get("class_name")
    if not isinstance(class_name, str) or not class_name:
        return ""
    portrait = raw.get("portrait")
    nickname = portrait.get("nickname") if isinstance(portrait, dict) else ""
    return _fit(" ".join([item_word(class_name), *str(nickname or "").split()]), MAX_NAME_CHARS)


def _fit(name: str, limit: int) -> str:
    """Имя не длиннее подписи; лишнее — многоточием."""
    return name if len(name) <= limit else name[: limit - 1] + "…"


def _item(raw: Any) -> Optional[dict[str, Any]]:
    """Предмет для плана или None, если его нельзя положить на карту."""
    if not isinstance(raw, dict):
        return None
    name, x, y = _name(raw), _finite(raw.get("x")), _finite(raw.get("y"))
    if not name or x is None or y is None:
        return None
    return {
        "name": name,
        "x": x,
        "y": y,
        "width": max(0.0, _finite(raw.get("extent_m")) or 0.0),
        "stale": raw.get("state") == map_layer_status.STALE,
    }


def _sign(raw: Any) -> Optional[dict[str, Any]]:
    """Прочитанная надпись — предметом плана: «Склад № 3» в кавычках."""
    if not isinstance(raw, dict):
        return None
    text, x, y = " ".join(str(raw.get("text") or "").split()), _finite(raw.get("x")), _finite(raw.get("y"))
    if not text or x is None or y is None:
        return None
    width = max(0.0, _finite(raw.get("width_m")) or 0.0)
    return {"name": f"«{_fit(text, MAX_NAME_CHARS - 2)}»", "x": x, "y": y, "width": width, "stale": False}


def _wall(raw: Any) -> Optional[list[float]]:
    """Концы стены ``[x1, y1, x2, y2]`` или None."""
    if not isinstance(raw, dict):
        return None
    ends = [_finite(raw.get(key)) for key in ("x1", "y1", "x2", "y2")]
    return None if None in ends else ends


def _is_gone(raw: Any) -> bool:
    return isinstance(raw, dict) and raw.get("state") == map_layer_status.GONE


def _fitting(raw: Any, convert: Callable[[Any], Any], limit: int, what: str, notes: list[str]) -> list[Any]:
    """Годные записи списка, не больше ``limit``; о негодных и лишних — замечание."""
    source = raw if isinstance(raw, list) else []
    fitting = [entry for entry in map(convert, source) if entry is not None]
    if len(fitting) != len(source):
        notes.append(f"{what} — пропущено негодных записей: {len(source) - len(fitting)}")
    if len(fitting) > limit:
        notes.append(f"{what} — {len(fitting)}, показаны первые {limit}")
    return fitting[:limit]


def parse_layer(text: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """Сообщение темы → (снимок ``{"items", "walls"}``, замечание).

    Снимка нет — сообщение не годится целиком. Негодная запись остальных не прячет: её пропускают, и об этом говорит
    замечание.
    """
    layer = map_layer_status.parse(text)
    if layer is None:
        return None, "сообщение чужого формата"
    notes: list[str] = []
    present = [raw for raw in layer["items"] if not _is_gone(raw)]
    furniture = _fitting(present, _item, MAX_ITEMS, "предметы", notes)
    snapshot = {
        "items": furniture + _fitting(layer.get("signs"), _sign, MAX_ITEMS - len(furniture), "надписи", notes),
        "walls": _fitting(layer.get("walls"), _wall, MAX_WALLS, "стены", notes),
    }
    return snapshot, "; ".join(notes) or None


class MapItemsRelay:
    """Связка темы с клиентами мостика: колбэки подписки и таймера (ADR-0145 — вне QuestNode)."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], None],
        log_warning: Callable[[str], None],
        now: Callable[[], float] = time.monotonic,
    ) -> None:
        self._broadcast = broadcast
        self._log_warning = log_warning
        self._now = now
        self._snapshot: Optional[dict[str, Any]] = None
        self._sent: Optional[dict[str, Any]] = None
        self._sent_at = 0.0
        self._last_note: Optional[str] = None

    def _note(self, note: Optional[str]) -> None:
        """Замечание уходит в журнал один раз, а не с каждым сообщением темы."""
        if note is not None and note != self._last_note:
            self._log_warning(f"🛋️ [#5473] {map_layer_status.TOPIC}: {note}")
        self._last_note = note

    def on_message(self, msg: Any) -> None:
        """Колбэк ``/map_layer/items``."""
        snapshot, note = parse_layer(getattr(msg, "data", None))
        self._note(note)
        if snapshot is not None:
            self._snapshot = snapshot  # негодное сообщение прежних предметов не стирает

    def poll(self, ts_ms: int) -> Optional[dict[str, Any]]:
        """Событие ``map_items`` к отправке или None. Вызывать по таймеру."""
        now = self._now()
        if self._snapshot is None or (self._snapshot == self._sent and now - self._sent_at < HEARTBEAT_S):
            return None
        self._sent = self._snapshot
        self._sent_at = now
        return {"type": "map_items", **self._snapshot, "ts_ms": ts_ms}

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: событие уходит, только если пора."""
        event = self.poll(int(time.time() * 1000))
        if event is None:
            return
        try:
            self._broadcast(event)
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять таймер узла
            self._log_warning(f"🛋️ [#5473] map_items не разослан: {error}")

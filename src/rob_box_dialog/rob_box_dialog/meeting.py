"""Встреча лицом (ADR-0123 §3): маркер из ``VisionEvent`` и приветствие знакомого после долгой разлуки.

Перенесено из v1 ``rob_box_voice/core/meeting.py`` как есть (решение Шифу 23.10 D1): v1 импортирует отсюда,
реализация одна. Приветствие вернули по решению товарища Шифу 21.10 (~11:10Z): «когда он меня не видел давно, он
должен поздороваться» — это главная фича, и она ИСКЛЮЧЕНИЕ из В12′ (робот сам в разговор не вступает; ADR-0150
§18.3). Рамки исключения: одна фраза по имени и времени суток, без вейка, без вопроса и без продолжения разговора.
Незнакомое и безымянное лицо не приветствуется вовсе: вопрос об имени — только по В17 (после N фраз диалога).
Фразу строит код (ADR-0148, тексты — ``phrases/ru.yaml``), не LLM: приветствие обязано звучать, даже когда у облака
кончились деньги.
"""

from __future__ import annotations

import json
import logging
import math
import os
import random
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, Mapping, Optional

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases

_LOG = logging.getLogger(__name__)

#: Порог «давно не виделись» (``knowledge.MEETING_LONG_ABSENCE_S``). Ниже — тот же день, молчим.
DEFAULT_LONG_ABSENCE_SEC = kn.MEETING_LONG_ABSENCE_S
#: Поводы приветствия (:meth:`MeetingGreeter.occasion`) — хвосты ключей фраз ``meeting.<повод>``: не видели
#: ``long_absence_sec`` — «Сколько лет, сколько зим»; знакомый, а сколько не виделись, неизвестно — без слов о разлуке.
LONG_ABSENCE, HELLO = 'long_absence', 'hello'


@dataclass(frozen=True)
class MeetingMarker:
    """Разобранный маркер Встречи из ``VisionEvent.attributes_json``."""

    person_id: str
    name: str
    is_new: bool
    similarity: float
    encounter_count: int
    face_px: float
    privacy_mode: str
    #: Реальный источник кадра из VisionEvent (стаб-фильтр v1 ``OccasionGate`` и :func:`parse_meeting_marker`).
    source_camera: str = ''
    #: Кличка лица (ADR-0164 §4.1). Только для рассказа о человеке другим: приветствие и обращение её не берут.
    epithet: str = ''

    @property
    def is_named(self) -> bool:
        return bool(self.name.strip())


def parse_meeting_marker(
    event_type: str,
    attributes_json: str,
    source_camera: str = '',
) -> Optional[MeetingMarker]:
    """Вернуть маркер Встречи или ``None``, если это рядовое событие.

    Возвращает ``None`` (а не бросает) на любом мусоре: топик ``/vision/hailo/events`` общий с person-детекцией, и
    сюда приезжает много того, что Встречей не является.

    **Выдумка не проходит** (ADR-0089 §2.2): ``source_camera`` «stub»/«unknown» отсекается здесь же — иначе
    Личность начнёт здороваться с несуществующими людьми, а это хуже, чем молчать. Пустая строка означает «источник
    не передали» — это не утверждение о стабе, поэтому не отсекаем.
    """
    if event_type != 'face':
        return None
    if source_camera in ('stub', 'unknown'):
        return None
    if not attributes_json:
        return None
    try:
        payload = json.loads(attributes_json)
    except (ValueError, TypeError):
        return None
    if not isinstance(payload, dict) or payload.get('encounter') != 'start':
        return None
    person_id = str(payload.get('person_id') or '')
    if not person_id:
        return None
    return MeetingMarker(
        person_id=person_id,
        name=str(payload.get('name') or ''),
        is_new=bool(payload.get('is_new', False)),
        similarity=float(payload.get('similarity') or 0.0),
        encounter_count=int(payload.get('encounter_count') or 0),
        face_px=float(payload.get('face_px') or 0.0),
        privacy_mode=str(payload.get('privacy_mode') or ''),
        source_camera=source_camera,
        epithet=str(payload.get('epithet') or ''),
    )


def time_of_day_greeting(hour: int) -> str:
    """«Доброе утро» / «Добрый день» / «Добрый вечер» / «Доброй ночи»."""
    if 5 <= hour < 12:
        part = 'morning'
    elif 12 <= hour < 18:
        part = 'day'
    elif 18 <= hour < 23:
        part = 'evening'
    else:
        part = 'night'
    return phrases.text(f'meeting.tod.{part}')


def _is_time(value: Any) -> bool:
    """Время стены из файла: конечное положительное число (``bool`` — не число)."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value > 0


def load_seen(path: str) -> Dict[str, float]:
    """Память «когда видели» из файла ``{"seen": {person_id: время стены}}``. Нет файла, не JSON, не тот вид — пусто;
    запись не время — пропущена. Пустая память — правило без памяти (:meth:`MeetingGreeter.due`)."""
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    seen = payload.get("seen") if isinstance(payload, dict) else None
    if not isinstance(seen, dict):
        return {}
    return {str(person_id): float(at) for person_id, at in seen.items() if _is_time(at)}


def save_seen(path: str, seen: Mapping[str, float], keep: int = kn.MEETING_SEEN_MAX_PEOPLE) -> bool:
    """Записать память в файл: ``keep`` самых свежих, через временный файл и ``os.replace`` — оборванная запись не
    оставит полфайла. Сбой диска — ``False`` и строка в лог: приветствие из-за файла не падает."""
    fresh = dict(sorted(seen.items(), key=lambda item: item[1], reverse=True)[:max(0, int(keep))])
    target = Path(path)
    draft = target.with_name(target.name + ".tmp")
    try:
        draft.write_text(json.dumps({"seen": fresh}, ensure_ascii=False), encoding="utf-8")
        os.replace(draft, target)
    except OSError as exc:
        _LOG.warning("встреча: память «когда видели» не записана в %s: %r", path, exc)
        return False
    return True


class MeetingGreeter:
    """Решает, здороваться ли с этим человеком и какими словами.

    Здороваемся только с ЗНАКОМЫМ ПО ИМЕНИ: не видели ``long_absence_sec`` (:data:`LONG_ABSENCE`) или это первая
    встреча в новом дне робота — с ``knowledge.MEETING_DAY_START_HOUR`` местного (:data:`HELLO`: вечером виделись,
    утром «Доброе утро, Денчик!» без «сколько лет»). «Видели» — любой маркер Встречи, не только приветствие: вышел и
    вернулся через час — это тот же день, молчим. Безымянные и новые лица — никогда.

    Память «когда видели» — время стены (``clock``, по умолчанию ``time.time``), с ``seen_file`` — и в файле: перезапуск
    процесса её не стирает. Без файла каждый перезапуск ``voice-assistant`` (15–25 в сутки при выкатках и стенде) давал
    знакомому «Сколько лет, сколько зим» — 15.12.2026 Денчику четыре раза за день, через 1,5–3 ч. Памяти о человеке нет
    (первая встреча в запуске без файла, файл пуст или испорчен) или часы позади записи (часы платы до синхронизации,
    #5349) — сколько не виделись, неизвестно: знакомого с ``encounter_count > 1`` приветствуем (:data:`HELLO`), но без
    слов о разлуке — «сколько лет, сколько зим» только когда правда не видели ``long_absence_sec``.
    """

    def __init__(
        self,
        *,
        long_absence_sec: float = DEFAULT_LONG_ABSENCE_SEC,
        clock: Callable[[], float] = time.time,
        wall_clock: Callable[[], Any] = time.localtime,
        rng: Any = None,
        seen_file: str = "",
        local_time: Callable[[float], Any] = time.localtime,
    ) -> None:
        self._long_absence_sec = float(long_absence_sec)
        self._clock = clock
        self._wall_clock = wall_clock
        self._rng = rng or random.Random()
        self._seen_file = seen_file
        self._local_time = local_time
        self._last_seen_at: Dict[str, float] = load_seen(seen_file) if seen_file else {}

    def occasion(self, marker: MeetingMarker) -> str:
        """Повод поздороваться (без побочных эффектов): :data:`LONG_ABSENCE`, :data:`HELLO` или ``""`` — молчим."""
        if not marker.is_named:
            return ''
        last = self._last_seen_at.get(marker.person_id)
        away = None if last is None else self._clock() - last
        if away is None or away < 0:
            return HELLO if marker.encounter_count > 1 else ''
        if away >= self._long_absence_sec:
            return LONG_ABSENCE
        return HELLO if self._day(last) != self._day(self._clock()) else ''

    def _day(self, at: float) -> tuple:
        """День робота момента ``at``: дата местного времени со сдвигом на ``MEETING_DAY_START_HOUR`` (02:00 — ещё
        вчера)."""
        return tuple(self._local_time(at - kn.MEETING_DAY_START_HOUR * 3600.0)[:3])

    def due(self, marker: MeetingMarker) -> bool:
        """Пора ли здороваться (без побочных эффектов)."""
        return bool(self.occasion(marker))

    def note_seen(self, marker: MeetingMarker) -> None:
        """Запомнить, что видели человека сейчас; с ``seen_file`` — и в файле."""
        self._last_seen_at[marker.person_id] = self._clock()
        if self._seen_file:
            save_seen(self._seen_file, self._last_seen_at)

    def compose(self, marker: MeetingMarker, occasion: str = LONG_ABSENCE) -> str:
        """Фраза повода ``occasion`` по имени и времени суток."""
        tod = time_of_day_greeting(self._wall_clock().tm_hour)
        text, _ = phrases.pick(f'meeting.{occasion}', rng=self._rng, tod=tod, name=marker.name.strip())
        return text


def greet_on_meeting(
    greeter: MeetingGreeter,
    marker: MeetingMarker,
    *,
    idle: bool,
    allowed: Callable[[MeetingMarker], bool],
    speak: Callable[[str], Any],
) -> Optional[str]:
    """Встреча → максимум одна фраза-приветствие. Вернуть сказанное или ``None``.

    ``idle`` — диалог не идёт (перебивать говорящего хуже, чем промолчать). ``allowed`` — шов «можно ли заговорить».
    Если приветствие положено, но заблокировано, человека НЕ отмечаем «виденным» — следующая Встреча попробует
    снова. Во всех остальных случаях отмечаем.
    """
    occasion = greeter.occasion(marker)
    if not occasion:
        greeter.note_seen(marker)
        return None
    if not idle or not allowed(marker):
        return None
    phrase = greeter.compose(marker, occasion)
    greeter.note_seen(marker)
    speak(phrase)
    return phrase


def unprompted_quiet(snapshot: Any, turn_busy: bool) -> bool:
    """Роботу сейчас нельзя заговорить самому (v2-аналог «автомат диалога не в IDLE» v1): идёт ход или в стеке сцен
    тишина/удержание оператором (``knowledge.UNPROMPTED_QUIET_SCENES``; в v1 оба — SILENCED)."""
    return bool(turn_busy) or any(snapshot.top(kind) is not None for kind in kn.UNPROMPTED_QUIET_SCENES)


__all__ = ["DEFAULT_LONG_ABSENCE_SEC", "HELLO", "LONG_ABSENCE", "MeetingGreeter", "MeetingMarker", "greet_on_meeting",
           "load_seen", "parse_meeting_marker", "save_seen", "time_of_day_greeting", "unprompted_quiet"]

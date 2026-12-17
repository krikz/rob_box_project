"""Тихий старт (#5725): отметка, при которой робот после перезапуска не заговаривает первым.

Зачем. Пока владелец на созвоне, выкатка и стенд стояли: каждое пересоздание ``voice-assistant`` звучит. Через 12 с
после старта идут два сигнала и фраза приветствия (#1003). Знакомого в кадре ``dialog_node`` после перезапуска
приветствовал заново — памяти о встречах у нового процесса не было; с ядром 0.7.117 она в файле
``meeting_seen_file`` (``/data/meeting_seen.json``), и встреча после перезапуска молчит, если человека видели
недавно.

Как. Тот, кто пересоздаёт контейнер в окно тишины, кладёт в том ``/data`` файл ``quiet_start.json``::

    {"until_epoch": 1797251400, "boot_id": "b2cecf69-…", "set_by": "vector2", "reason": "созвон владельца"}

Отметка жива, пока часы платы меньше ``until_epoch`` и ``boot_id`` — этой загрузки платы
(``/proc/sys/kernel/random/boot_id``; в контейнере файл тот же, что на плате). Срок вышел или плату перезагрузили —
отметки нет, стирать её никому не надо. ``boot_id`` нужен из-за часов: при холодном старте они до синхронизации идут
неверно (#5349), и один срок по ним ненадёжен.

Сомнение решается в сторону звука. Нет файла, не JSON, нет одного из двух полей, срок не число или дальше суток,
загрузка платы неизвестна — отметки нет, старт обычный. Молчащий без причины робот хуже, чем лишнее приветствие.

Кто читает. Только ``dialog_node``: приветствие при старте и приветствие по встрече лицом
(``core/dialog_v2_parity``). На обращение человека робот отвечает как всегда. Речь других узлов отметка не глушит:
от имени ``system`` говорит и сторож близости, его фраза — тревога.

Чистый Python: правило — :func:`judge`, чтение файлов — :func:`read`.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Optional

#: Файл отметки в томе ``/data`` контейнера ``voice-assistant`` (на Sound Pi — ``docker/sound/data/voice``).
#: Путь — договор с выкаткой: она пишет отметку сюда же.
MARK_FILE = "/data/quiet_start.json"
#: Номер загрузки платы: ядро меняет его при каждой загрузке.
BOOT_ID_FILE = "/proc/sys/kernel/random/boot_id"
#: Срок дальше этого — ошибка писателя, не отметка: забытый файл не должен глушить приветствие неделями.
#: Выкатка ставит окно не длиннее 240 минут, сутки — запас с избытком.
MAX_AHEAD_S = 24 * 3600.0
#: Слово, по которому выкатка находит строку узла в журнале: ``quiet_start=on`` — старт тихий,
#: ``quiet_start=off`` — отметка есть, но не действует.
LOG_KEY = "quiet_start"
#: Длина поля отметки в строке журнала: файл пишет не узел, длинный текст в журнал не идёт.
_FIELD_MAX_CHARS = 80


@dataclass(frozen=True)
class Mark:
    """Что отметка значит сейчас. ``quiet`` — молчать; ``why`` — почему нет (пусто: файла нет)."""

    quiet: bool
    why: str = ""
    until_epoch: float = 0.0
    set_by: str = ""
    reason: str = ""


#: Файла отметки нет — обычный случай, в журнал о нём не пишут.
NO_MARK = Mark(quiet=False)


def _utc(epoch: float) -> str:
    """Момент словами для журнала; число вне календаря — как есть."""
    try:
        return datetime.fromtimestamp(epoch, timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    except (OverflowError, OSError, ValueError):
        return repr(epoch)


def _field(value: Any) -> str:
    """Поле отметки для журнала: одна строка, не длиннее ``_FIELD_MAX_CHARS``; не строка — пусто."""
    if not isinstance(value, str):
        return ""
    return " ".join(value.split())[:_FIELD_MAX_CHARS]


def _number(value: Any) -> Optional[float]:
    """Срок как число; ``true``, строка и NaN — не число. Целое больше любого float — бесконечно далёкий срок."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return math.inf
    return None if math.isnan(number) else number


def judge(raw: str, now_epoch: float, boot_id: str) -> Mark:
    """Жива ли отметка с содержимым ``raw`` в момент ``now_epoch`` в загрузке платы ``boot_id``."""
    try:
        data = json.loads(raw)
    except (ValueError, RecursionError):
        return Mark(False, "не JSON")
    if not isinstance(data, dict):
        return Mark(False, "не объект JSON")
    missing = [key for key in ("until_epoch", "boot_id") if key not in data]
    if missing:
        return Mark(False, f"нет поля {missing[0]}")
    until = _number(data["until_epoch"])
    if until is None:
        return Mark(False, "until_epoch не число")
    marked_boot = data["boot_id"].strip() if isinstance(data["boot_id"], str) else ""
    if not marked_boot:
        return Mark(False, "boot_id не строка или пуст")
    if now_epoch >= until:
        return Mark(False, f"срок вышел в {_utc(until)}", until_epoch=until)
    if until - now_epoch > MAX_AHEAD_S:
        return Mark(False, f"срок дальше суток: {_utc(until)}", until_epoch=until)
    if not boot_id:
        return Mark(False, "загрузка платы неизвестна", until_epoch=until)
    if marked_boot != boot_id:
        return Mark(False, "записана в другой загрузке платы", until_epoch=until)
    return Mark(True, until_epoch=until, set_by=_field(data.get("set_by")), reason=_field(data.get("reason")))


def _boot_id(path: str) -> str:
    try:
        return Path(path).read_text(encoding="ascii").strip()
    except (OSError, ValueError):
        return ""


def read(path: Optional[str] = None, *, boot_id_path: Optional[str] = None,
         clock: Callable[[], float] = time.time) -> Mark:
    """Отметка сейчас. Читается при каждом вопросе: вопросы редки (старт узла, встреча лицом), а поставить отметку
    можно и при работающем узле."""
    try:
        raw = Path(path or MARK_FILE).read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        return NO_MARK
    except (OSError, ValueError) as exc:
        return Mark(False, f"файл не читается ({type(exc).__name__})")
    return judge(raw, clock(), _boot_id(boot_id_path or BOOT_ID_FILE))


def describe(mark: Mark) -> str:
    """Начало строки журнала об отметке: ``quiet_start=on до …`` или ``quiet_start=off (причина)``."""
    if not mark.quiet:
        return f"{LOG_KEY}=off ({mark.why or 'файла отметки нет'})"
    by = mark.set_by or "не указано кем"
    reason = f", причина: {mark.reason}" if mark.reason else ""
    return f"{LOG_KEY}=on до {_utc(mark.until_epoch)}, поставил: {by}{reason}"


__all__ = ["BOOT_ID_FILE", "LOG_KEY", "MARK_FILE", "MAX_AHEAD_S", "Mark", "NO_MARK", "describe", "judge", "read"]

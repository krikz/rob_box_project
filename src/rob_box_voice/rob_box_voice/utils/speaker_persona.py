"""Описание персонажа голосового профиля и счёт его встреч (#3781, ADR-0164 §4.1, этап 8).

Колонки ``speakers`` добавляет миграция БД (``speaker_embeddings._EPITHET_COLUMNS``): ``persona`` — описание последнего
пересмотра клички (``rob_box_core.persona.PersonaDescription.to_meta``), ``visits`` — сколько раз человек приходил,
``last_heard_at`` — когда его голос слышали последний раз. Функции, а не методы ``SpeakerDatabase`` (ADR-0145: класс БД
не растёт). «Забудь меня» и склейка профилей удаляют строку целиком — описание уходит вместе с ней.
:func:`epithet_rows` — профили для обмена кличками с лицом (``core.epithet_exchange``, этап 9).
"""

from __future__ import annotations

import json
from typing import Any, Dict, List, Mapping, NamedTuple, Optional

#: Внутри встречи отметка «слышали» пишется не чаще: фраза раз в несколько секунд — не повод писать на карту памяти.
HEARD_WRITE_GAP_S = 60.0


class Visit(NamedTuple):
    """Встреча с голосом: какая по счёту (с единицы) и началась ли она этой фразой."""

    number: int
    started: bool


class EpithetRow(NamedTuple):
    """Профиль глазами клички: чей голос, как прозван и что этот человек говорит (раздел описания)."""

    speaker_id: str
    epithet: Optional[str]
    speech: str


def note_heard(db: Any, speaker_id: str, now: float, gap_s: float) -> Optional[Visit]:
    """Профиль слышен в ``now``: встреча новая, если до этого он молчал дольше ``gap_s``. ``None`` — профиля нет.

    У профиля, заведённого до счёта встреч, прошлых встреч не меньше одной: кличка давнего знакомого не «впервые».
    Скачок часов назад — тоже новая встреча, иначе отметка из будущего держала бы одну встречу до тех часов."""
    row = db._conn.execute(
        "SELECT visits, last_heard_at, created_at FROM speakers WHERE speaker_id=?", (speaker_id,)
    ).fetchone()
    if row is None:
        return None
    visits, heard_at, created_at = row
    if visits is None:
        visits = 1 if abs(now - float(created_at)) > gap_s else 0
    started = visits == 0 or heard_at is None or abs(now - heard_at) > gap_s
    number = int(visits) + int(started)
    if started or abs(now - heard_at) >= HEARD_WRITE_GAP_S:
        db._conn.execute("UPDATE speakers SET visits=?, last_heard_at=? WHERE speaker_id=?", (number, now, speaker_id))
        db._conn.commit()
    return Visit(number, started)


def save_persona(db: Any, speaker_id: str, description: Mapping[str, Any]) -> bool:
    """Записать описание (``PersonaDescription.to_meta``) в профиль; ``False`` — профиля уже нет."""
    cursor = db._conn.execute(
        "UPDATE speakers SET persona=? WHERE speaker_id=?",
        (json.dumps(dict(description), ensure_ascii=False), speaker_id),
    )
    db._conn.commit()
    return cursor.rowcount > 0


def _description(raw: Optional[str]) -> Optional[Dict[str, Any]]:
    """Колонка ``persona``; пусто или JSON битый — ``None``."""
    try:
        description = json.loads(raw) if raw else None
    except ValueError:
        return None
    return description if isinstance(description, dict) else None


def load_persona(db: Any, speaker_id: str) -> Optional[Dict[str, Any]]:
    """Описание профиля как записано; нет профиля, описания или JSON битый — ``None``."""
    row = db._conn.execute("SELECT persona FROM speakers WHERE speaker_id=?", (speaker_id,)).fetchone()
    return _description(row[0]) if row else None


def epithet_rows(db: Any) -> List[EpithetRow]:
    """Клички и речь всех профилей, старые первыми."""
    rows = db._conn.execute(
        "SELECT speaker_id, epithet, persona FROM speakers ORDER BY created_at, speaker_id"
    ).fetchall()
    return [
        EpithetRow(speaker_id, epithet or None, str((_description(raw) or {}).get("speech") or ""))
        for speaker_id, epithet, raw in rows
    ]


__all__ = [
    "HEARD_WRITE_GAP_S",
    "EpithetRow",
    "Visit",
    "epithet_rows",
    "load_persona",
    "note_heard",
    "save_persona",
]

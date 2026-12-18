#!/usr/bin/env python3
"""face_deeds.py — дела человека для его описания и клички (ADR-0164 §4.1, «Отжиг клички»).

Слово владельца 18.12.2026: кличка «запекается по смыслу взаимодействия — что говорит, что делает». Робот узнаёт о
делах человека в диалоге: итог «понаблюдай» («курит»), то, что ему сказали. Ядро диалога публикует такой факт
темой :data:`DEED_TOPIC` (``std_msgs/String``, JSON ``{"person_id", "text", "ts"}``) с id лица из галереи.
Здесь факт ложится в папку записи лица отдельным файлом :data:`DEEDS_FILE`, а ``face_epithet`` подаёт дела в
материал описания (``persona.collect_material(facts=…)``): на следующей Встрече ``persona.decide(anneal=True)``
помечает смену ``persona_deeds``, и кличка по делам проходит даже на поздней встрече.

Почему не в ``meta.json``: ``FaceStore`` на бюджете размера класса (ADR-0145), а дела — не примета лица и в
опознании не участвуют (ADR-0130). Файл живёт в папке записи: «Забудь меня» стирает папку целиком — дела уходят
вместе с ней.

Модуль чистый: разбор, разрешение id, чтение и запись файла. Кто и когда пишет — решает ``face_epithet``.
"""

from __future__ import annotations

import json
import os
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Optional, Tuple

from rob_box_core import persona

#: Тема фактов о делах человека (издатель — ядро диалога на Sound Pi, подписчик — ``vision-face``).
DEED_TOPIC = "/perception/face/deed"
#: Файл дел в папке записи лица.
DEEDS_FILE = "deeds.json"
#: Сколько дел держим и какой длины: те же пределы, что у материала описания (``persona.collect_material``).
DEEDS_MAX = persona.MAX_FACTS
DEED_MAX_LEN = persona.ITEM_MAX_LEN
#: Короче префикс id лица не принимаем: восемь знаков — как id в строках лога и в записях памяти.
PERSON_REF_MIN_LEN = 8

REJECT_JSON = "json"
REJECT_PERSON = "person"
REJECT_TEXT = "text"
REJECT_UNKNOWN = "unknown_person"
REJECT_AMBIGUOUS = "ambiguous_person"
#: Режим хранилища не позволяет копить материал описания (только ``workshop``, ADR-0164 §4.1 «Приватность»).
REJECT_MODE = "mode"
#: Записи нет на диске (не сохранена) — некуда класть файл.
REJECT_NOT_PERSISTED = "not_persisted"
REJECT_WRITE = "write"


@dataclass(frozen=True)
class Deed:
    """Факт о делах человека: на кого (id или префикс id лица), что, когда (unix-время отправителя)."""

    person_ref: str
    text: str
    ts: float


def _clean_text(value: Any) -> str:
    return " ".join(str(value or "").split())[:DEED_MAX_LEN]


def parse_deed(payload: Any) -> Tuple[Optional[Deed], Optional[str]]:
    """JSON темы → :class:`Deed` или причина отказа (``REJECT_*``)."""
    try:
        data = json.loads(payload) if isinstance(payload, (str, bytes)) else None
    except (TypeError, ValueError):
        data = None
    if not isinstance(data, dict):
        return None, REJECT_JSON
    person_ref = str(data.get("person_id") or "").strip().lower()
    if len(person_ref) < PERSON_REF_MIN_LEN:
        return None, REJECT_PERSON
    text = _clean_text(data.get("text"))
    if not text:
        return None, REJECT_TEXT
    try:
        ts = float(data.get("ts") or 0.0)
    except (TypeError, ValueError):
        ts = 0.0
    return Deed(person_ref=person_ref, text=text, ts=ts), None


def resolve_person(person_ref: str, person_ids: Iterable[str]) -> Tuple[Optional[str], Optional[str]]:
    """Полный id записи по id или префиксу; префикс годится, только если запись одна."""
    matches = [pid for pid in person_ids if str(pid).lower().startswith(person_ref)]
    if len(matches) == 1:
        return matches[0], None
    return None, (REJECT_AMBIGUOUS if matches else REJECT_UNKNOWN)


#: id лица в тексте записи («…, id 8de909a7, …» — так модель пишет книжку маршрута, правило ``stop``).
_FACE_ID_RE = re.compile(r",?\s*\(?\bid\s*[0-9a-f]{8}(?:-[0-9a-f-]+)?\)?", re.IGNORECASE)


def neutral_deeds(deeds: Iterable[str], *, epithet: Optional[str] = None) -> Tuple[str, ...]:
    """Дела для запроса клички без якоря на прежнюю: id лица убран, прежняя кличка — «этот человек».

    Стенд 18.12.2026: в тексте дела стояло «…без имени (Красный усач), id 8de909a7…», и модель вернула ту же кличку
    (наблюдение ``vector3``). Описанию нужен смысл дела, а не прежняя метка.
    """
    out = []
    for text in deeds:
        cleaned = _FACE_ID_RE.sub("", str(text))
        if epithet:
            cleaned = re.sub(r"\(\s*" + re.escape(epithet) + r"\s*\)", "", cleaned, flags=re.IGNORECASE)
            cleaned = re.sub(re.escape(epithet), "этот человек", cleaned, flags=re.IGNORECASE)
        cleaned = " ".join(cleaned.split()).replace(" ,", ",")
        if cleaned:
            out.append(cleaned)
    return tuple(out)


def load_deeds(record_dir: Path) -> Tuple[str, ...]:
    """Дела записи — от старых к новым; нет файла или он испорчен — пусто."""
    try:
        data = json.loads((Path(record_dir) / DEEDS_FILE).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return ()
    items = data.get("deeds") if isinstance(data, dict) else None
    texts = [_clean_text(item.get("text")) for item in items or () if isinstance(item, dict)]
    return tuple(text for text in texts if text)[-DEEDS_MAX:]


def append_deed(record_dir: Path, deed: Deed) -> bool:
    """Дописать дело в файл записи (атомарно). Повтор последнего дела не пишется. ``False`` — папки записи нет."""
    folder = Path(record_dir)
    if not folder.is_dir():
        return False
    try:
        data = json.loads((folder / DEEDS_FILE).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        data = {}
    items = [item for item in (data.get("deeds") if isinstance(data, dict) else None) or () if isinstance(item, dict)]
    if items and _clean_text(items[-1].get("text")) == deed.text:
        return True
    items.append({"text": deed.text, "ts": deed.ts})
    payload = json.dumps({"deeds": items[-DEEDS_MAX:]}, ensure_ascii=False, indent=1)
    handle, tmp_path = tempfile.mkstemp(dir=str(folder), prefix=".deeds-", suffix=".tmp")
    with os.fdopen(handle, "w", encoding="utf-8") as stream:
        stream.write(payload)
    os.replace(tmp_path, folder / DEEDS_FILE)
    return True


def save_deed(
    payload: Any,
    person_ids: Iterable[str],
    folder_of: Callable[[str], Path],
    *,
    allowed: bool,
) -> Tuple[Optional[str], str]:
    """Разобрать сообщение темы, найти запись, дописать дело. → ``(полный id записи, текст дела)`` или
    ``(None, причина отказа)``. ``allowed`` — режим хранилища разрешает копить материал описания."""
    deed, reason = parse_deed(payload)
    if deed is None:
        return None, str(reason)
    person_id, reason = resolve_person(deed.person_ref, person_ids)
    if person_id is None:
        return None, str(reason)
    if not allowed:
        return None, REJECT_MODE
    try:
        saved = append_deed(folder_of(person_id), deed)
    except OSError as exc:
        return None, f"{REJECT_WRITE}: {exc}"
    return (person_id, deed.text) if saved else (None, REJECT_NOT_PERSISTED)


def attach(node: Any, on_deed: Callable[[str], Any]) -> Any:
    """Подписка узла-владельца галереи на :data:`DEED_TOPIC`: текст каждого сообщения — в ``on_deed``."""
    from std_msgs.msg import String  # noqa: PLC0415 - вне ROS модуль чистый

    return node.create_subscription(String, DEED_TOPIC, lambda message: on_deed(message.data), 10)


__all__ = [
    "DEEDS_FILE",
    "DEEDS_MAX",
    "DEED_MAX_LEN",
    "DEED_TOPIC",
    "Deed",
    "PERSON_REF_MIN_LEN",
    "REJECT_AMBIGUOUS",
    "REJECT_JSON",
    "REJECT_MODE",
    "REJECT_NOT_PERSISTED",
    "REJECT_PERSON",
    "REJECT_TEXT",
    "REJECT_UNKNOWN",
    "REJECT_WRITE",
    "append_deed",
    "attach",
    "load_deeds",
    "neutral_deeds",
    "parse_deed",
    "resolve_person",
    "save_deed",
]

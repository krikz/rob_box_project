#!/usr/bin/env python3
"""Записная книжка маршрута из командной строки: посмотреть, посеять записи для пробы, убрать посеянное (#5756).

Слово владельца 14.12.2026 21:29Z: «Можно для теста уже положить память. Об успешных продажах и кто что говорил и
кто хамил, но ты как коммивояжёр должен идти и обрабатывать клиентов».

Записная книжка - факты базы инструментов робота под владельцем ``knowledge.ROUTE_NOTES_PERSON``: в ходах на
остановке маршрута тулы памяти пишут и читают её (ядро диалога 0.7.68), записи о месте код читает сам по имени
точки. Скрипт кладёт записи тем же ``VoiceMemory.save_fact``, что тул ``memory_save``, и отличает посеянное от
записанного самим роботом категорией :data:`SEED_CATEGORY`: ``clear`` убирает только посев.

Запуск - там, где лежит база и стоят пакеты ядра (контейнер ``voice-assistant``)::

    python3 route_notes.py list
    python3 route_notes.py seed route_notes_stand_floor.yaml
    python3 route_notes.py clear          # убрать посев
    python3 route_notes.py clear --all    # убрать всю книжку: и посев, и записанное роботом (после пробы на стенде)

База по умолчанию - ``rob_box_core.tools_db.tools_db_path()`` (``/data/voice_memory.db``); ``--db`` - другой файл.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any, Dict, List, Sequence

import yaml

from rob_box_core.tools_db import tools_db_path
from rob_box_dialog import knowledge as kn
from rob_box_dialog_host.voice_memory import VoiceMemory

#: Категория посеянных записей: по ней ``clear`` отличает посев от записей самого робота (``memory_save`` пишет
#: ``general`` и другие категории тула).
SEED_CATEGORY = "route_seed"
#: Сколько записей книжки читать разом: больше, чем их бывает.
READ_LIMIT = 1000


def open_memory(db_path: str) -> VoiceMemory:
    """База инструментов так же, как её открывает ``mcp_server``: встроенная схема, без векторного поиска."""
    return VoiceMemory(db_path=db_path, ollama_base_url="http://127.0.0.1:9", migrations=())


def notes_of(memory: VoiceMemory, seeded_only: bool = False) -> List[Dict[str, Any]]:
    """Записи записной книжки, свежие первыми; общие факты без владельца (старые строки) не в счёт."""
    rows = memory.get_facts(
        category=SEED_CATEGORY if seeded_only else None,
        limit=READ_LIMIT,
        speaker_id=kn.ROUTE_NOTES_PERSON,
    )
    return [row for row in rows if row["speaker_id"] == kn.ROUTE_NOTES_PERSON]


def load_notes(path: Path) -> List[str]:
    """Записи из файла посева: ключ ``notes`` - список строк; пустые и повторы в файле отброшены."""
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    notes = data.get("notes")
    if not isinstance(notes, list) or not all(isinstance(note, str) for note in notes):
        raise ValueError(f"{path}: нужен ключ notes - список строк")
    return list(dict.fromkeys(note.strip() for note in notes if note.strip()))


def seed(memory: VoiceMemory, notes: Sequence[str]) -> List[str]:
    """Положить записи, которых в книжке ещё нет (текст в текст); вернуть положенные."""
    known = {row["fact"] for row in notes_of(memory)}
    added = [note for note in notes if note not in known]
    for note in added:
        memory.save_fact(note, category=SEED_CATEGORY, speaker_id=kn.ROUTE_NOTES_PERSON)
    return added


def clear(memory: VoiceMemory, everything: bool = False) -> int:
    """Убрать посеянные записи; записанное самим роботом остаётся, если не ``everything`` (после пробы на стенде
    записи робота - тоже о выдуманных местах). Факты людей не трогаются никогда. Вернуть, сколько убрано."""
    rows = notes_of(memory, seeded_only=not everything)
    for row in rows:
        memory.delete_fact(row["id"])
    return len(rows)


def main(argv: Sequence[str] = ()) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--db",
        default=tools_db_path(),
        help="файл базы инструментов (по умолчанию - боевой)",
    )
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("list", help="показать записи книжки")
    actions.add_parser("seed", help="положить записи из файла").add_argument("notes", type=Path)
    clearing = actions.add_parser("clear", help="убрать посеянные записи")
    clearing.add_argument("--all", action="store_true", help="убрать всю книжку, и записанное самим роботом")
    args = parser.parse_args(list(argv) or None)
    memory = open_memory(args.db)
    try:
        if args.action == "seed":
            added = seed(memory, load_notes(args.notes))
            print(f"положено записей: {len(added)}")
        elif args.action == "clear":
            print(f"убрано {'записей' if args.all else 'посеянных записей'}: {clear(memory, everything=args.all)}")
        rows = notes_of(memory)
        print(f"в записной книжке {kn.ROUTE_NOTES_PERSON}: {len(rows)} ({args.db})")
        for row in rows:
            print(f"  #{row['id']} [{row['category']}] {row['fact']}")
    finally:
        memory.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

#!/usr/bin/env python3
"""robbox-docker-log-repair — журналы контейнеров читаются после обрыва питания (issue #5384).

Обрыв питания (штатное выключение робота — кнопкой) оставляет в конце json-журнала контейнера повреждённое
место: блок нулей или оборванную запись. dockerd после включения дописывает новые строки следом, и ``docker logs``
на повреждённом месте молча останавливается. Опыт 10.12.2026, docker 29.8.2, журнал из 300 строк::

    журнал                           целиком   --since (после повреждения)   --tail 100
    целый                              300              150                     100
    4096 нулей после 150-й строки      150                0                     100
    150-я строка оборвана              149                0                     100

То есть всё, что читает журнал с начала или по времени (``docker logs <имя> | grep``, ``--since``), после
включения видит только старое или ничего — до пересоздания контейнера. Метки времени назад (часы платы на
старте, #5349) чтение не ломают: такой журнал читается целиком.

Что делает скрипт. Запускается до старта docker (``robbox-docker-log-repair.service``, ``Before=docker.service``),
когда в журналы никто не пишет. В хвосте каждого ``<id>-json.log`` оставляет только целые записи: нули и обрывки
вырезает, целую запись, прилипшую к обрывку, сохраняет. Чаще всего это одно усечение файла. Целый журнал не
открывается на запись и не меняется.

Чего не делает: не трогает журналы при работающем docker (dockerd дописывает файл), не читает файл целиком
(только хвост, пока не упрётся в целую запись), не чинит повреждения из прошлого в глубине файла — они уходят с
пересозданием контейнера. Сбой на одном файле не мешает остальным; код возврата 0, чтобы docker стартовал всегда.

Использование::

    robbox-docker-log-repair                      все журналы под каталогом данных docker
    robbox-docker-log-repair --dry-run            показать, ничего не менять
    robbox-docker-log-repair --allow-running <файл> ...   только названные файлы (стенд: контейнер остановлен)
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

DEFAULT_DOCKER_ROOT = "/var/lib/docker"
DAEMON_CONFIG = "/etc/docker/daemon.json"
DOCKER_PID_FILE = "/run/docker.pid"
#: Хвост, который читается сразу. Повреждение лежит в самом конце файла; если первая запись окна не цела,
#: окно растёт вчетверо, пока не упрётся в целую запись или в начало файла.
WINDOW_BYTES = 1 << 20
#: Журнал контейнера ограничен 50 МБ на файл (docker-compose, x-logging): дальше окно не растёт.
MAX_WINDOW_BYTES = 256 << 20
RECORD_START = b'{"log":'


def say(text: str) -> None:
    print(f"robbox-docker-log-repair: {text}", flush=True)


def record_is_whole(line: bytes) -> bool:
    """Строка — целая запись json-журнала docker: объект с полями ``log`` и ``time``."""
    if not (line.startswith(b"{") and line.endswith(b"}")):
        return False
    try:
        record = json.loads(line)
    except ValueError:
        return False
    return isinstance(record, dict) and "log" in record and isinstance(record.get("time"), str)


def salvage(line: bytes) -> Optional[bytes]:
    """Целая запись внутри повреждённой строки: нули или обрывок прошлой записи, за ними — следующая, целая."""
    stripped = line.strip(b"\x00")
    if record_is_whole(stripped):
        return stripped
    start = stripped.rfind(RECORD_START)
    while start > 0:
        candidate = stripped[start:]
        if record_is_whole(candidate):
            return candidate
        start = stripped.rfind(RECORD_START, 0, start)
    return None


def clean_tail(body: bytes) -> Tuple[bytes, int]:
    """Хвост журнала без повреждений и число вырезанных кусков. ``body`` начинается с начала строки."""
    pieces = body.split(b"\n")
    last = pieces.pop()  # после последнего перевода строки: пусто у целого журнала
    kept: List[bytes] = []
    dropped = 0
    for piece in pieces + ([last] if last else []):
        if record_is_whole(piece):
            kept.append(piece)
            continue
        saved = salvage(piece)
        if saved is not None:
            kept.append(saved)
        if piece:
            dropped += 1
    return b"".join(piece + b"\n" for piece in kept), dropped


def repair_tail(path: str, window: int = WINDOW_BYTES, dry_run: bool = False) -> Tuple[int, int]:
    """Вырезать повреждения из хвоста журнала. Возвращает (убрано байт, вырезано кусков); (0, 0) — журнал цел.

    Убрано -1 байт — последней записи дописан перевод строки, которого не хватало. Целый журнал открывается
    только на чтение.
    """
    size = os.path.getsize(path)
    if size == 0:
        return 0, 0
    span = max(1, window)
    with open(path, "rb") as handle:
        while True:
            start = max(0, size - span)
            handle.seek(start)
            data = handle.read(size - start)
            if start == 0:
                aligned = 0
            else:
                # Окно началось посреди строки: её начало осталось за окном, сама она не проверяется.
                newline = data.find(b"\n")
                aligned = newline + 1 if newline >= 0 else len(data)
            body = data[aligned:]
            first = body.split(b"\n", 1)[0]
            # Первая запись окна цела — значит, повреждение целиком внутри окна. Иначе оно может начинаться
            # раньше: окно растёт.
            if start == 0 or span >= MAX_WINDOW_BYTES or (first and record_is_whole(first)):
                break
            span *= 4
    cleaned, dropped = clean_tail(body)
    if cleaned == body:
        return 0, 0
    removed = len(body) - len(cleaned)
    if dry_run:
        return removed, dropped
    with open(path, "r+b") as handle:
        if not body.startswith(cleaned):
            # Целые записи есть и после повреждения: хвост переписывается на месте.
            handle.seek(start + aligned)
            handle.write(cleaned)
        handle.truncate(start + aligned + len(cleaned))
        handle.flush()
        os.fsync(handle.fileno())
    return removed, dropped


def docker_root(daemon_config: str = DAEMON_CONFIG) -> str:
    """Каталог данных docker: ``data-root`` из daemon.json или каталог по умолчанию."""
    try:
        settings = json.loads(Path(daemon_config).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return DEFAULT_DOCKER_ROOT
    configured = settings.get("data-root") if isinstance(settings, dict) else None
    return configured if isinstance(configured, str) and configured else DEFAULT_DOCKER_ROOT


def docker_is_running(pid_file: str = DOCKER_PID_FILE, proc: str = "/proc") -> bool:
    """dockerd жив: файл с его PID есть и процесс существует. После обрыва питания /run пуст."""
    try:
        pid = int(Path(pid_file).read_text(encoding="ascii").strip())
    except (OSError, ValueError):
        return False
    return (Path(proc) / str(pid)).exists()


def container_logs(root: str) -> List[str]:
    """Текущие json-журналы контейнеров. Архивные (``-json.log.1``) не берём: обрыв бьёт по текущему."""
    return sorted(str(path) for path in Path(root, "containers").glob("*/*-json.log"))


def container_name(log_path: str) -> str:
    """Имя контейнера из config.v2.json рядом с журналом; нет — начало его идентификатора."""
    directory = Path(log_path).parent
    try:
        name = json.loads((directory / "config.v2.json").read_text(encoding="utf-8")).get("Name", "")
    except (OSError, ValueError, AttributeError):
        name = ""
    return name.lstrip("/") if isinstance(name, str) and name.strip("/") else directory.name[:12]


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Журналы контейнеров docker после обрыва питания (#5384)")
    parser.add_argument("files", nargs="*", help="журналы; без них — все под каталогом данных docker")
    parser.add_argument("--docker-root", default="", help="каталог данных docker (по умолчанию — из daemon.json)")
    parser.add_argument("--dry-run", action="store_true", help="показать, ничего не менять")
    parser.add_argument("--allow-running", action="store_true", help="не проверять, что docker остановлен")
    parser.add_argument("--pid-file", default=DOCKER_PID_FILE, help=argparse.SUPPRESS)
    arguments = parser.parse_args(argv)

    if not arguments.allow_running and docker_is_running(arguments.pid_file):
        say("docker работает и дописывает журналы — не трогаю их (починка идёт до старта docker)")
        return 0
    files = list(arguments.files) or container_logs(arguments.docker_root or docker_root())
    repaired = failed = 0
    for path in files:
        try:
            removed, dropped = repair_tail(path, dry_run=arguments.dry_run)
        except OSError as error:
            failed += 1
            say(f"{container_name(path)}: журнал не проверен: {error}")
            continue
        if removed > 0:
            repaired += 1
            verb = "вырезал бы" if arguments.dry_run else "вырезано"
            say(f"{container_name(path)}: {verb} {removed} байт повреждённого хвоста, кусков: {dropped} ({path})")
        elif removed < 0:
            repaired += 1
            verb = "дописал бы" if arguments.dry_run else "дописан"
            say(f"{container_name(path)}: {verb} перевод строки после последней записи ({path})")
    say(f"журналов проверено: {len(files) - failed}, с повреждённым хвостом: {repaired}, не проверено: {failed}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

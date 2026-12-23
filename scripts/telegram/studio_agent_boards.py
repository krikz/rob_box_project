"""Раскадровка поста агента (#6765): у студии — с путями хоста, в задаче агента — с путями песочницы.

Раньше из задачи забирали ролик с обложкой, а раскадровка оставалась там: «Анимация» такой ролик не перекрашивала,
журнал показанного его клипов не знал, а просьба «поменяй заголовок» начиналась с поисков, из чего ролик собран.
"""

from __future__ import annotations

import json
import re
import shlex
from pathlib import Path
from typing import Callable

import studio_feed_reel as feed_reel

CONFIG = feed_reel.REPO_ROOT / "docker" / "studio" / "agent" / "config.yaml.in"
VOLUME = re.compile(r"^\s*- \$\{HOME\}/([^:\s]+):(/[^:\s]+)(?::ro)?\s*$", re.M)
JOBS = "/jobs"  # каталог задач внутри песочницы
MUSIC = "/inbox"
JOB = "{JOB}"  # в сохранённой команде — место каталога той задачи, которая её повторит
MAX_BYTES = 1024 * 1024


def volumes(root: Path) -> list:
    """Каталоги песочницы задачи ``root``: (на хосте, внутри). Список один — настройка профиля агента."""
    found = VOLUME.findall(CONFIG.read_text(encoding="utf-8"))
    return [(root.parent, JOBS), *((Path.home() / host, inside) for host, inside in found if inside != JOBS)]


def made(root: Path, media: Path) -> dict:
    """Раскадровка ролика ``media`` из out/ задачи: ``<ролик>.board.json`` рядом с ним; пути — хоста.

    Написана она в песочнице, а собирать ролик заново (кнопка «Анимация») будет студия на хосте. Поэтому файлы — только
    из каталогов, подключённых к песочнице; чужой путь, ссылка наружу, не раскадровка — пусто, и пост уходит без неё."""
    source = media.with_name(media.stem + feed_reel.BOARD_SUFFIX)
    try:
        source.resolve(strict=True).relative_to((root / "out").resolve())
        board = json.loads(source.read_text(encoding="utf-8")) if source.stat().st_size <= MAX_BYTES else {}
        if not isinstance(board, dict) or not board.get("scenes"):
            return {}
        command = board.pop("command", "")
        channel = Path(str(feed_reel.load_config().get("profile") or "")).parent.name
        # раскадровку, которую агент написал сам, без имени и канала студия не признала бы роликом движка
        board = {"id": media.stem, "kind": "post", "channel": channel} | _walk(board, _on_host(volumes(root)))
    except (OSError, ValueError, RecursionError):
        return {}
    if command and isinstance(command, str):
        board["command"] = command.replace(f"{JOBS}/{root.name}/out/{media.stem}.", f"{JOB}/out/{media.stem}.")
    return board


def shown(media: Path, root: Path) -> dict:
    """Раскадровка черновика для задачи ``root``: пути песочницы; ``command`` — команда, которой ролик собран, с выходом
    в эту задачу и с нынешними темой и треком: их меняют и кнопки."""
    board = feed_reel.read_board(feed_reel.board_of(media))
    words = []
    try:
        words = shlex.split(str(board.pop("command", "")).replace(JOB, f"{JOBS}/{root.name}"))
        board = _walk(board, _in_sandbox(volumes(root)))
    except (OSError, ValueError):  # команда не разбирается, настройки песочницы нет
        return board
    if words:
        track = str(board.get(feed_reel.TRACK_KEY) or "")
        for name, value in (("--theme", str(board.get("theme") or "")), ("--music", track and f"{MUSIC}/{track}")):
            words = _put(words, name, value) if value else words
        board["command"] = shlex.join(words)
    return board


def _walk(value, change: Callable[[str], str]):
    if isinstance(value, dict):
        return {key: _walk(item, change) for key, item in value.items()}
    if isinstance(value, list):
        return [_walk(item, change) for item in value]
    return change(value) if isinstance(value, str) else value


def _on_host(pairs: list) -> Callable[[str], str]:
    def change(text: str) -> str:
        if ".." in text.split("/"):
            raise ValueError("путь ведёт выше своего каталога")
        if not text.startswith("/"):
            return text  # слова и файлы из папки анимаций (--assets)
        for folder, inside in pairs:
            if text.startswith(inside + "/"):
                path = folder / text[len(inside) + 1:]
                path.resolve(strict=True).relative_to(folder.resolve())
                return str(path)
        raise ValueError("файл не из каталогов песочницы")

    return change


def _in_sandbox(pairs: list) -> Callable[[str], str]:
    def change(text: str) -> str:
        for folder, inside in pairs:
            if text.startswith(f"{folder}/"):
                return inside + text[len(str(folder)):]
        return text

    return change


def _put(words: list, name: str, value: str) -> list:
    """Ключ команды с новым значением; прежнее убирается."""
    if name in words:
        at = words.index(name)
        words = words[:at] + words[at + 2:]
    return [*words, name, value]

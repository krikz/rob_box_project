"""Имя сборки клиента, которую отдаёт консоль (issue #5721).

Страница мостика в шлеме живёт сутками, а консоль за это время меняют: какая сборка страницы открыта в шлеме,
по журналу узла было не видно, и оператор не знал, что его страница старая.

У каждой сборки клиента есть имя — отпечаток её файлов. Его считает vite и кладёт в ``index.html``
(``<meta name="rob-box-build" content="…">``, ``webxr_client/scripts/build_fingerprint.ts``). Страница называет
своё имя в ``HELLO.build``. Узел читает имя из того ``index.html``, который отдаёт Caddy, и называет его в
``WELCOME.client_build``: имена разные — страница открыта давно и устарела.

Оба поля необязательные: старая страница имени не шлёт, старый узел его не называет.
"""

from __future__ import annotations

import os
import re
from pathlib import Path
from typing import Any, Optional

#: Каталог статики в образе консоли: туда Dockerfile кладёт сборку vite, оттуда её отдаёт Caddy.
STATIC_DIR_DEFAULT = "/srv/quest_static"
#: Переменная окружения с другим каталогом статики (запуск вне образа, тесты).
STATIC_DIR_ENV = "QUEST_STATIC_DIR"
#: Имя мета-тега в ``index.html`` — то же, что в ``webxr_client/src/diag/page_build.ts``.
BUILD_META_NAME = "rob-box-build"
#: Имя «сборки» режима разработки (vite dev): её ни с чем не сравнивают.
DEV_BUILD = "dev"
#: Наибольшая длина имени сборки.
BUILD_MAX_LENGTH = 32

# Мета-тег стоит в <head>; дальше первых килобайт index.html читать незачем.
_INDEX_READ_LIMIT = 256 * 1024
_BUILD_RE = re.compile(r"[0-9A-Za-z._-]{1,%d}" % BUILD_MAX_LENGTH)
_META_RE = re.compile(r'<meta\s+name="%s"\s+content="([^"]*)"' % re.escape(BUILD_META_NAME), re.IGNORECASE)


def normalize_build(value: Any) -> Optional[str]:
    """Имя сборки, если значение на него похоже; иначе ``None``.

    Имя приходит от клиента (``HELLO.build``) и попадает в журнал узла, поэтому принимается только короткая
    строка из букв, цифр, точки, дефиса и подчёркивания.
    """
    if not isinstance(value, str):
        return None
    stripped = value.strip()
    return stripped if _BUILD_RE.fullmatch(stripped) else None


def read_static_build(static_dir: Optional[str] = None) -> Optional[str]:
    """Имя сборки клиента из ``index.html`` каталога статики.

    ``None`` — файла нет, мета-тега нет или в нём не имя: консоль не знает, что отдаёт, и страницам сверять
    свою сборку не с чем.
    """
    directory = Path(static_dir or os.environ.get(STATIC_DIR_ENV) or STATIC_DIR_DEFAULT)
    try:
        with (directory / "index.html").open("rb") as index_file:
            head = index_file.read(_INDEX_READ_LIMIT)
    except OSError:
        return None
    match = _META_RE.search(head.decode("utf-8", errors="replace"))
    return normalize_build(match.group(1)) if match else None


def is_page_stale(page_build: Optional[str], console_build: Optional[str]) -> bool:
    """Страница устарела: обе сборки известны, ни одна не ``dev``, и они разные (как ``isPageStale`` клиента)."""
    if page_build is None or console_build is None:
        return False
    if DEV_BUILD in (page_build, console_build):
        return False
    return page_build != console_build


def with_client_build(welcome: dict[str, Any], console_build: Optional[str]) -> dict[str, Any]:
    """Дописать в ``WELCOME`` имя сборки, которую отдаёт консоль; не знает его — поля нет."""
    if console_build is not None:
        welcome["client_build"] = console_build
    return welcome


def welcome_build_note(page_build: Optional[str], console_build: Optional[str]) -> str:
    """Хвост строки ``WELCOME`` в журнале узла: какую сборку назвала страница и не устарела ли она."""
    if page_build is None:
        return "build=?"
    if is_page_stale(page_build, console_build):
        return f"build={page_build} (страница устарела: консоль отдаёт {console_build})"
    return f"build={page_build}"

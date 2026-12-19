"""Хост не импортирует из ядра имя, которого нет в пине образа (ADR-0167 §3, #4245).

``voice-assistant`` ставит ``rob-box-dialog-core`` по тегу из Dockerfile и импортирует его из
``site-packages``, а не из ``src/`` чекаута. Код ядра в монорепо уходит вперёд тега: импорт имени,
которого в теге нет, роняет ноду при первом вызове (так ``hil_waypoint_registry`` уронил
``mcp_server``, #4819). Гард читает тег из Dockerfile и сверяет с деревом этого тега.

Ловится только ``from <модуль-файл> import <имя>``: имя должно быть связано на верхнем уровне файла
тега (определение, импорт, цель присваивания, в том числе распаковка кортежа). ``from <пакет>
import <подмодуль>`` не ловится — пустой ``__init__.py`` подмодуль не реэкспортирует, а импорт
подмодуля работает.

Сеть нужна один раз на прогон (tarball тега, ~3 МБ, публичный репо, без токена);
``ROB_BOX_DIALOG_CORE_PIN_DIR`` подставляет уже распакованный ``src/`` тега. Без сети и без
подмены тест падает, а не зеленеет и не пропускается.

Скачивание повторяется до трёх раз, если сбой проходит сам: ответ 5xx или 429, обрыв, таймаут.
10.12.2026 один ``HTTP Error 504: Gateway Time-out`` от GitHub дважды за вечер красил прогон CI
(PR #5428 и #5429), хотя пин был цел. Ответ 404 (тега нет) не повторяется: это настоящий отказ.
"""

from __future__ import annotations

import ast
import io
import os
import re
import tarfile
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

_REPO = Path(__file__).resolve().parents[5]
_DOCKERFILE = _REPO / "docker" / "sound" / "voice_assistant" / "Dockerfile"
_CORE_TOPS = (
    "rob_box_core",
    "rob_box_dialog",
    "rob_box_dialog_host",
    "rob_box_harness",
    "rob_box_llm",
    "rob_box_music",
)
_HOSTS = (
    "src/rob_box_voice/rob_box_voice",
    "src/rob_box_mcp_tools/rob_box_mcp_tools",
    "src/rob_box_supervisor/rob_box_supervisor",
    "src/rob_box_quest/rob_box_quest",
    "src/rob_box_telegram/rob_box_telegram",
)
_PIN_RE = re.compile(r"rob-box-dialog-core @ git\+https://github.com/krikz/rob_box_dialog_core@([\w.]+)")


def _pin() -> str:
    match = _PIN_RE.search(_DOCKERFILE.read_text(encoding="utf-8"))
    assert match, f"пин rob-box-dialog-core не найден в {_DOCKERFILE}"
    return match.group(1)


def _targets(expr: ast.expr, out: set[str]) -> None:
    if isinstance(expr, ast.Name):
        out.add(expr.id)
    elif isinstance(expr, (ast.Tuple, ast.List)):
        for elt in expr.elts:
            _targets(elt, out)


def _bound(source: str) -> set[str]:
    """Имена, связанные на верхнем уровне модуля: их можно импортировать."""
    out: set[str] = set()
    for node in ast.parse(source).body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            out.add(node.name)
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            out.update((alias.asname or alias.name).split(".")[0] for alias in node.names)
        elif isinstance(node, ast.Assign):
            for target in node.targets:
                _targets(target, out)
        elif isinstance(node, ast.AnnAssign):
            _targets(node.target, out)
    return out


def _pin_sources(src_root: Path) -> dict[str, str]:
    """``модуль`` → текст файла тега для модулей-файлов (не пакетов)."""
    sources: dict[str, str] = {}
    for pkg in _CORE_TOPS:
        base = src_root / pkg / pkg
        for path in base.rglob("*.py"):
            if "test" in path.relative_to(base).parts:
                continue
            rel = path.relative_to(src_root / pkg)
            module = ".".join(rel.with_suffix("").parts)
            if path.name != "__init__.py":
                sources[module] = path.read_text(encoding="utf-8-sig")
    return sources


def _host_name_imports() -> list[tuple[str, int, str, str]]:
    """``(файл, строка, модуль, имя)`` для ``from <модуль-файл> import <имя>``."""
    found: list[tuple[str, int, str, str]] = []
    for host in _HOSTS:
        for path in (_REPO / host).rglob("*.py"):
            tree = ast.parse(path.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if not isinstance(node, ast.ImportFrom) or node.level or not node.module:
                    continue
                if not node.module.startswith(_CORE_TOPS):
                    continue
                for alias in node.names:
                    if alias.name != "*":
                        found.append((str(path.relative_to(_REPO)), node.lineno, node.module, alias.name))
    return found


def _missing(sources: dict[str, str]) -> list[str]:
    bound = {module: _bound(text) for module, text in sources.items()}
    return [
        f"{path}:{line} from {module} import {name}"
        for path, line, module, name in _host_name_imports()
        if module in bound and name not in bound[module]
    ]


_FETCH_ATTEMPTS = 3
_FETCH_PAUSES_S = (2.0, 6.0)


def _is_transient(error: BaseException) -> bool:
    """Сбой, который проходит сам: 5xx, 429, обрыв, таймаут. 404 (тега нет) — настоящий отказ."""
    if isinstance(error, urllib.error.HTTPError):  # подкласс URLError — проверяется первым
        return error.code >= 500 or error.code == 429
    return isinstance(error, (urllib.error.URLError, TimeoutError, ConnectionError))


def _download(url: str, *, opener=urllib.request.urlopen, sleep=time.sleep) -> bytes:
    """Скачать ``url``; сбой, который проходит сам, повторить (всего до ``_FETCH_ATTEMPTS`` попыток)."""
    request = urllib.request.Request(url, headers={"User-Agent": "rob-box-pin-guard"})
    for attempt in range(1, _FETCH_ATTEMPTS + 1):
        try:
            with opener(request, timeout=60) as response:  # noqa: S310 — тег из своего Dockerfile
                return response.read()
        except Exception as error:  # noqa: BLE001 — что повторять, решает _is_transient
            if attempt == _FETCH_ATTEMPTS or not _is_transient(error):
                raise
            sleep(_FETCH_PAUSES_S[min(attempt, len(_FETCH_PAUSES_S)) - 1])
    raise AssertionError("недостижимо: цикл либо возвращает, либо поднимает")


def _fetch_pin_src(tag: str) -> Path:
    """Распаковать ``src/`` тега ядра во временный каталог (tarball публичного репо)."""
    payload = _download(f"https://github.com/krikz/rob_box_dialog_core/archive/refs/tags/{tag}.tar.gz")
    root = Path(os.environ.get("PYTEST_DEBUG_TEMPROOT", "/tmp")) / f"dialog-core-pin-{tag}"
    root.mkdir(parents=True, exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(payload), mode="r:gz") as archive:
        archive.extractall(root, filter="data")
    src = next(root.glob("*/src"))
    return src


def test_hosts_import_only_names_present_in_dialog_core_pin():
    """Имя, импортированное хостом из модуля ядра, есть в файле этого модуля на теге образа."""
    override = os.environ.get("ROB_BOX_DIALOG_CORE_PIN_DIR")
    src_root = Path(override) if override else None
    if src_root is None:
        src_root = _fetch_pin_src(_pin())
    missing = _missing(_pin_sources(src_root))
    assert not missing, "хост импортирует имя, которого нет в пине образа:\n" + "\n".join(missing)


# --- скачивание пина: повтор сбоя, который проходит сам (сети тестам не нужно) ---


class _Reply:
    def __init__(self, payload: bytes) -> None:
        self.payload = payload

    def __enter__(self):
        return self

    def __exit__(self, *exc_info) -> bool:
        return False

    def read(self) -> bytes:
        return self.payload


def _http_error(code: int) -> urllib.error.HTTPError:
    return urllib.error.HTTPError("https://example.invalid/pin.tar.gz", code, "фейк", {}, None)


def _opener(outcomes: list):
    """Открыватель по сценарию: исключение поднимается, байты отдаются ответом."""
    calls = []

    def opener(request, timeout):
        calls.append(request.full_url)
        outcome = outcomes[len(calls) - 1]
        if isinstance(outcome, BaseException):
            raise outcome
        return _Reply(outcome)

    return opener, calls


def test_download_retries_a_gateway_timeout_and_returns_the_payload():
    """Два 504 подряд, затем ответ: скачивание удаётся, между попытками — паузы."""
    opener, calls = _opener([_http_error(504), _http_error(504), b"tarball"])
    pauses = []

    payload = _download("https://example.invalid/pin.tar.gz", opener=opener, sleep=pauses.append)

    assert payload == b"tarball"
    assert len(calls) == 3
    assert pauses == list(_FETCH_PAUSES_S)


def test_download_gives_up_after_the_last_attempt():
    """Сбой держится — тест падает тем же исключением, а не зеленеет и не пропускается."""
    opener, calls = _opener([_http_error(504)] * _FETCH_ATTEMPTS)
    pauses = []

    with pytest.raises(urllib.error.HTTPError) as caught:
        _download("https://example.invalid/pin.tar.gz", opener=opener, sleep=pauses.append)

    assert caught.value.code == 504
    assert len(calls) == _FETCH_ATTEMPTS
    assert len(pauses) == _FETCH_ATTEMPTS - 1


def test_download_does_not_retry_a_missing_tag():
    """404 — тега нет: повтор его не создаст, отказ сразу."""
    opener, calls = _opener([_http_error(404), b"tarball"])
    pauses = []

    with pytest.raises(urllib.error.HTTPError) as caught:
        _download("https://example.invalid/pin.tar.gz", opener=opener, sleep=pauses.append)

    assert caught.value.code == 404
    assert len(calls) == 1 and pauses == []


@pytest.mark.parametrize(
    "error",
    [urllib.error.URLError("temporary failure in name resolution"), TimeoutError("timed out"), ConnectionResetError()],
)
def test_download_retries_a_broken_connection(error):
    opener, calls = _opener([error, b"tarball"])

    assert _download("https://example.invalid/pin.tar.gz", opener=opener, sleep=lambda seconds: None) == b"tarball"
    assert len(calls) == 2

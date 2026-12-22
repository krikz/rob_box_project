#!/usr/bin/env python3
"""Гард пина ядра: импорт из site-packages тега Dockerfile, а не из src/ (#4932, #4891).

pytest монорепо кладёт ``src/<пакет>`` в ``sys.path`` раньше site-packages. Зелёный прогон тогда
смотрит локальную копию, а образ — ``rob-box-dialog-core`` из pip. Этот скрипт запускает чистый
интерпретатор без ``src`` на пути и требует, чтобы импорт шёл из site-packages пина Dockerfile.

Подмена ловится так: если каталог ``src/<пакет>`` оказывается на ``sys.path`` раньше установленного
пакета, импорт резолвится в чекаут. Проба это детектит и падает, а не зеленеет. Без префикса с
тегом скрипт падает, а не пропускается: штатные unit-джобы этот каталог не собирают (он вне
``src/*/test`` и вне ``tests/unit``), а джоб ``G: Dialog Core Pin Guard`` ставит тег в
изолированный venv и передаёт ``ROB_BOX_DIALOG_CORE_PREFIX``.

Тот же прогон сверяет жёсткие чтения ``REASON_WORDS["ключ"]`` в ``src/`` с картой
установленного ``rob_box_music.source`` (#5210). Ключа в пине нет — падение с именем
ключа и тегом, а не skip: образ собрал бы ``KeyError`` на живом отказе.

И имена, которые хосты (``COPY src/<пакет>`` в Dockerfile образов с пином) импортируют из ядра,
с модулями установленного тега (#4245): имени в пине нет — падение с модулем, именем, тегом и
местом в хосте. На роботе это был бы ``ImportError`` на первом вызове пути.
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

_REPO = Path(__file__).resolve().parents[3]
_PIN_RE = re.compile(r"rob_box_dialog_core@([\w.]+)")
_CORE_TOPS = (
    "rob_box_core",
    "rob_box_dialog",
    "rob_box_dialog_host",
    "rob_box_harness",
    "rob_box_llm",
    "rob_box_music",
)


def pin_in(dockerfile: Path) -> str:
    """Тег ``rob_box_dialog_core@`` из одного Dockerfile. Нет строки — ошибка, не догадка."""
    match = _PIN_RE.search(dockerfile.read_text(encoding="utf-8"))
    if not match:
        raise SystemExit(f"пин rob_box_dialog_core@ не найден в {dockerfile}")
    return match.group(1)


def pin_from_dockerfile(repo: Path = _REPO) -> str:
    """Тег ядра. voice-assistant и telegram_bot обязаны нести один и тот же.

    Расхождение — дырка: образ телеграма молча останется на старом теге. Источник
    истины — voice Dockerfile; telegram сверяется с ним, второго хардкода нет.
    """
    voice = repo / "docker" / "sound" / "voice_assistant" / "Dockerfile"
    telegram = repo / "docker" / "sound" / "telegram_bot" / "Dockerfile"
    pin = pin_in(voice)
    other = pin_in(telegram)
    if other != pin:
        raise SystemExit(f"пины ядра разошлись: voice-assistant {pin}, telegram_bot {other}")
    return pin


def synthetic_src(root: Path) -> list[Path]:
    """``<root>/src/rob_box_dialog`` в форме копии ядра в чекауте - для отрицательного контроля подмены.

    Настоящей копии в монорепо нет с #4932 (шаг 4): контроль подсовывает синтетическую, как раньше подсовывал
    настоящую. Проба обязана узнать ``src/<пакет ядра>`` и упасть с «подмена».
    """
    package = root / "src" / "rob_box_dialog" / "rob_box_dialog"
    package.mkdir(parents=True, exist_ok=True)
    (package / "__init__.py").write_text('"""Синтетическая копия ядра: контроль подмены."""\n', encoding="utf-8")
    return [root / "src" / "rob_box_dialog"]


def probe(python: str, pin: str, planted: list[Path] | None = None) -> subprocess.CompletedProcess[str]:
    """Чистый интерпретатор: ни cwd, ни PYTHONPATH. Подмену передаём аргументом.

    Флаг ``-P`` на 3.10 нет, ``-I`` выкидывает PYTHONPATH — поэтому путь явный.
    ``-c`` несёт только вызов функции этого файла: логика пробы одна, её же гоняет тест.
    """
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    call = "import runpy, sys; runpy.run_path(sys.argv[1], run_name='probe')['run_probe']()"
    return subprocess.run(
        [
            python,
            "-I",
            "-c",
            call,
            str(Path(__file__).resolve()),
            pin,
            *(str(path) for path in (planted or [])),
        ],
        capture_output=True,
        text=True,
        env=env,
        timeout=60,
        check=False,
    )


def run_probe() -> None:
    """Точка входа чистого интерпретатора. Печатает IMPORT/DIRECT и падает на подмене."""
    pin = sys.argv[2]
    planted = [entry for entry in sys.argv[3:] if entry]
    for entry in reversed(planted):
        sys.path.insert(0, entry)
    import rob_box_dialog

    origin = Path(rob_box_dialog.__file__).resolve()
    print(f"IMPORT {origin}")
    print("PATH")
    for entry in sys.path:
        print(entry)
    parts = origin.parts
    pkg = parts[parts.index("src") + 1] if "src" in parts else ""
    if pkg in _CORE_TOPS:
        raise SystemExit(f"подмена: импорт из чекаута {origin}")
    if "site-packages" not in origin.parts:
        raise SystemExit(f"импорт не из site-packages: {origin}")
    planted_resolved = {Path(entry).resolve() for entry in planted}
    ahead = [entry for entry in sys.path if entry and Path(entry).resolve() in planted_resolved]
    if ahead:
        raise SystemExit("подмена: src на sys.path раньше пакета: " + ", ".join(ahead))
    # Версия в metadata тега может не совпасть с именем тега. Сверяем direct_url: pip пишет туда тег.
    from importlib.metadata import distribution

    direct = distribution("rob-box-dialog-core").read_text("direct_url.json") or ""
    print(f"DIRECT {direct}")
    if pin not in direct:
        raise SystemExit(f"установлен не тег {pin}: {direct}")
    print(f"PIN {pin}")


def require_prefix() -> Path:
    prefix = os.environ.get("ROB_BOX_DIALOG_CORE_PREFIX")
    if not prefix:
        raise SystemExit(
            "нет ROB_BOX_DIALOG_CORE_PREFIX: нужен venv с pip install "
            "rob-box-dialog-core@<тег из Dockerfile>, без src на PYTHONPATH"
        )
    python = Path(prefix) / "bin" / "python"
    if not python.is_file():
        raise SystemExit(f"в префиксе нет {python}")
    return python


def _missing_key_control(python: str, pin: str) -> int:
    """Синтетический ключ, которого в пине нет, обязан покраснеть. Успех контроля — rc 0."""
    from reason_words import SYNTHETIC_KEY, reason_words_missing

    _reads, missing = reason_words_missing(python, pin, extra={SYNTHETIC_KEY})
    caught = [line for line in missing if SYNTHETIC_KEY in line and f"пине {pin}" in line]
    if not caught:
        print("отрицательный контроль не поймал отсутствующий ключ", file=sys.stderr)
        return 1
    for line in caught:
        print(line)
    print(f"MISSING_KEY detected {SYNTHETIC_KEY}")
    return 0


def _missing_import_control(python: str, pin: str) -> int:
    """Синтетические имя и модуль, которых в пине нет, обязаны покраснеть. Успех контроля — rc 0."""
    from host_imports import SYNTHETIC_REFS, host_imports_missing

    _refs, missing = host_imports_missing(python, pin, extra=SYNTHETIC_REFS)
    wanted = [f"{ref.module}.{ref.name}" if ref.name else f"модуль {ref.module}" for ref in SYNTHETIC_REFS]
    caught = [line for line in missing if any(what in line for what in wanted) and f"пине {pin}" in line]
    if len(caught) != len(wanted):
        print("отрицательный контроль не поймал отсутствующее в пине имя или модуль", file=sys.stderr)
        return 1
    for line in caught:
        print(line)
    print(f"MISSING_IMPORT detected {len(caught)}")
    return 0


def _host_imports_status(python: str, pin: str) -> int:
    """Импорты хостов из ядра против модулей установленного пина. 0 — пин отдаёт всё."""
    from host_imports import host_imports_missing

    refs, missing = host_imports_missing(python, pin)
    for line in missing:
        print(line, file=sys.stderr)
    if missing:
        return 1
    print(f"HOST_IMPORTS_OK {pin} refs={len(refs)}")
    return 0


def _reason_words_status(python: str, pin: str) -> int:
    """Жёсткие чтения монорепо против карты установленного пина. 0 — все ключи есть."""
    from reason_words import reason_words_missing

    reads, missing = reason_words_missing(python, pin)
    for line in missing:
        print(line, file=sys.stderr)
    if missing:
        return 1
    print(f"REASON_WORDS_OK {pin} keys={len(reads)}")
    return 0


def main(argv: list[str] | None = None) -> int:
    """``--substitution``, ``--missing-key``, ``--missing-import`` — отрицательные контроли; иначе проверка пина."""
    args = list(sys.argv[1:] if argv is None else argv)
    pin = pin_from_dockerfile()
    if "--missing-key" in args:
        return _missing_key_control(str(require_prefix()), pin)
    if "--missing-import" in args:
        return _missing_import_control(str(require_prefix()), pin)
    if "--substitution" in args:
        with tempfile.TemporaryDirectory() as tmp:
            got = probe(sys.executable, "local-src", planted=synthetic_src(Path(tmp)))
        sys.stdout.write(got.stdout)
        sys.stderr.write(got.stderr)
        if got.returncode == 0 or "подмена" not in (got.stdout + got.stderr):
            print("отрицательный контроль не поймал подмену", file=sys.stderr)
            return 1
        print("SUBSTITUTION detected")
        return 0
    python = str(require_prefix())
    got = probe(python, pin)
    sys.stdout.write(got.stdout)
    sys.stderr.write(got.stderr)
    if got.returncode != 0:
        return got.returncode or 1
    if "site-packages" not in got.stdout or "подмена" in got.stdout:
        print("пин не доказан: нет site-packages или есть подмена", file=sys.stderr)
        return 1
    print(f"PIN_OK {pin}")
    return _reason_words_status(python, pin) or _host_imports_status(python, pin)


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Гард «тест написан, но не в CI» для каталога scripts/ci/tests (issue #5176, ADR-0057).

``scripts/ci/tests/`` ни один workflow не гоняет целиком: новые ``test_*.py`` подключаются
поштучно. Без гарда тест лежит в каталоге и не идёт нигде: семь ``test_*.py`` до 10.12.2026
не называл ни один workflow. Среди них ``test_verify_prod_local_tags.py`` - тесты предпроверки
деплоя #5110, пролежавшие так с 23.11 (подключён в #5429). Четыре
``test_deployment_issue_dedup_*`` стояли только в ``paths:`` шаблоном со звёздочкой: правка
их запускала workflow, а сами они не шли.

``tests/unit/scripts/`` и ``tests/unit/e2e_scripts/`` гард судил до 13.12.2026 (#5176, #5179),
пока их файлы подключались поштучно. Теперь каталог ``tests/unit`` идёт в CI целиком
(``pytest tests/unit --shard K/N``, задание ``unit-tree-tests``): новый файл подключается сам,
а что прогон каталога не заменён списком, сверяет ``tests/unit/test_ci_covers_unit_dirs.py``.
Список из 144 имён в workflow запускал те же тесты второй раз (#5628).

Правило для ``test_*.py`` каталога:

* имя файла встречается в каком-нибудь ``.github/workflows/*.yml`` - ок;
* либо в ``scripts/lint/script_test_wiring_allow.json`` есть запись с непустой
  причиной - ок (файл гоняется вручную или на роботе, и это сказано явно);
* либо файл уже лежал на ``origin/develop`` и там ни один workflow его
  не называл - ок. Файл, который на develop уже подключён, при удалении строки из
  workflow краснеет;
* иначе exit 1.

Сравнение с develop идёт через ``git ls-tree``: гард читает только имена,
дерево не копирует. Пустая причина в allowlist - ошибка загрузки
(ADR-0018), а не пропуск.

    python scripts/lint/script_test_wiring.py [--ref origin/develop]
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Optional, Sequence

try:  # python -m unittest scripts.lint.… из корня репозитория
    from scripts.lint import baseline_ref
except ImportError:  # python scripts/lint/script_test_wiring.py
    import baseline_ref  # type: ignore[no-redef]

REPO = Path(__file__).resolve().parents[2]
ALLOW = Path(__file__).resolve().with_name("script_test_wiring_allow.json")
#: Каталоги, которые CI целиком не гоняет. Каталог, который идёт целиком, сюда не вписывать: его файлы
#: подключаются сами (tests/unit - см. docstring).
DIRS = ("scripts/ci/tests",)
WF_DIR = REPO / ".github" / "workflows"


def _git(args: Sequence[str], cwd: Path = REPO) -> str:
    out = subprocess.run(
        ["git", "-C", str(cwd), *args],
        check=True,
        capture_output=True,
        text=True,
    )
    return out.stdout


def ensure_ref(ref: str, cwd: Path = REPO) -> str:
    """Подтянуть ``ref``, если его ещё нет локально; вернуть ref, с которым сверяться.

    CI чекаутит SHA, а не ветку: без fetch ``origin/develop`` может
    отсутствовать, и гард упал бы ошибкой git, а не вердиктом. Fetch
    узкий (одна ветка), сеть нужна только когда ref не резолвится.
    ``develop`` на origin нет (GitHub удаляет его после релиза) — опора
    ``origin/main`` с предупреждением (``baseline_ref``, #6672).
    """
    probe = subprocess.run(
        ["git", "-C", str(cwd), "rev-parse", "--verify", "--quiet", ref],
        capture_output=True,
        text=True,
    )
    if probe.returncode == 0:
        return ref
    if ref == "origin/develop":
        try:
            return baseline_ref.resolve(cwd=cwd)
        except baseline_ref.BaselineError as exc:
            raise ValueError(str(exc)) from exc
    raise subprocess.CalledProcessError(probe.returncode, ["git", "rev-parse", ref])


def _ref_exists(ref: str) -> bool:
    probe = subprocess.run(
        ["git", "-C", str(REPO), "rev-parse", "--verify", "--quiet", ref],
        capture_output=True,
    )
    return probe.returncode == 0


def names_at(ref: str) -> set[str]:
    """Имена ``test_*.py`` каталогов гарда на ``ref`` (коммит, не дерево)."""
    found: set[str] = set()
    for directory in DIRS:
        listing = _git(["ls-tree", "-r", "--name-only", ref, "--", directory])
        for line in listing.splitlines():
            name = Path(line).name
            if name.startswith("test_") and name.endswith(".py"):
                found.add(name)
    return found


def workflow_text_at(ref: str) -> str:
    """Текст workflow на ``ref``: по нему видно, был ли файл подключён."""
    listing = _git(["ls-tree", "-r", "--name-only", ref, "--", ".github/workflows"])
    chunks = []
    for path in listing.splitlines():
        if path.endswith((".yml", ".yaml")):
            chunks.append(_git(["show", f"{ref}:{path}"]))
    return "\n".join(chunks)


def names_in_tree(root: Path = REPO) -> set[str]:
    found: set[str] = set()
    for directory in DIRS:
        base = root / directory
        if not base.is_dir():
            continue
        for path in base.glob("test_*.py"):
            found.add(path.name)
    return found


def workflow_text(root: Path = REPO) -> str:
    chunks = []
    for path in sorted(WF_DIR.glob("*.yml")) + sorted(WF_DIR.glob("*.yaml")):
        chunks.append(path.read_text(encoding="utf-8"))
    return "\n".join(chunks)


def load_allow(path: Path = ALLOW) -> dict[str, str]:
    """``{имя файла: причина}``. Пустая причина — ошибка загрузки, не пропуск."""
    if not path.is_file():
        return {}
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"{path}: ожидался объект имя→причина, пришло {type(raw).__name__}")
    allow: dict[str, str] = {}
    for name, reason in raw.items():
        if not isinstance(name, str) or not name.startswith("test_") or not name.endswith(".py"):
            raise ValueError(f"{path}: ключ {name!r} — не имя test_*.py")
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError(f"{path}: у {name} пустая причина (ADR-0018: молча не пропускаем)")
        allow[name] = reason.strip()
    return allow


def grandfathered(develop_ref: str) -> set[str]:
    """Файлы, которые на develop ни один workflow не называл.

    Из хвоста вычитается всё, что HEAD уже подключил: откат строки краснеет.
    """
    ref_text = workflow_text_at(develop_ref)
    exempt = {name for name in names_at(develop_ref) if name not in ref_text}
    if _ref_exists("HEAD"):
        # Текст workflow на HEAD читается один раз: это по вызову git на каждый файл
        # workflow, а раньше он перечитывался для каждого имени теста.
        head_text = workflow_text_at("HEAD")
        if "script_test_wiring.py" in head_text:
            wired_now = {name for name in names_at("HEAD") if name in head_text}
            exempt -= wired_now
    return exempt


def unwired(develop_ref: str, root: Path = REPO, allow_path: Path = ALLOW) -> list[str]:
    """``test_*.py`` без упоминания в workflow и без причины в allowlist."""
    present = names_in_tree(root)
    exempt = grandfathered(develop_ref)
    text = workflow_text(root)
    allow = load_allow(allow_path)
    return [name for name in sorted(present) if name not in text and name not in allow and name not in exempt]


def check(ref: str, root: Path = REPO, allow_path: Path = ALLOW) -> tuple[int, str]:
    missing = unwired(ref, root, allow_path)
    if missing:
        listed = "\n".join(f"  - {name}" for name in missing)
        return 1, (
            f"FAIL: новый test_*.py в {', '.join(DIRS)} "
            "не подключён ни к одному .github/workflows/*.yml и не назван в "
            f"scripts/lint/script_test_wiring_allow.json с причиной (issue #5176):\n{listed}\n"
            "Каталог целиком в CI не идёт. "
            "Подключи файл явным шагом pytest (флаг --no-cov не ставь: в CI нет "
            "pytest-cov, шаг падает на разборе аргументов) или запиши причину, "
            "почему он гоняется вручную."
        )
    return 0, f"OK: новые test_*.py в {', '.join(DIRS)} либо в workflow, либо в allowlist ({ref})."


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ref", default="origin/develop")
    ap.add_argument("--allow", type=Path, default=ALLOW)
    args = ap.parse_args(argv)
    try:
        ref = ensure_ref(args.ref)
        code, message = check(ref, allow_path=args.allow)
    except (subprocess.CalledProcessError, ValueError, json.JSONDecodeError) as exc:
        print(f"FAIL: гард не смог провериться: {exc}", file=sys.stderr)
        return 1
    print(message, file=sys.stderr if code else sys.stdout)
    return code


if __name__ == "__main__":
    sys.exit(main())

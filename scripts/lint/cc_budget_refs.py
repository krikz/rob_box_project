#!/usr/bin/env python3
"""Сторож записей в ``cc_budget_baseline.json`` (ADR-0145 §3.1, issue #2186, #2626).

``scripts/lint/cc_budget.py`` терпит методы сложнее предела, если они записаны в baseline. Без этого сторожа baseline
пополнялся бы молча: так ``WSSServer._on_json_cmd`` дожил до CC=107 (#2186).

Что проверяет — только файл, без сети, на каждом PR:

* запись в ``exemptions`` либо имеет карточку в ``_refactor_cards`` (``"<path>:<method>": "#NNNN (alias)"``), либо
  стоит в ``_legacy_acknowledged`` — списке долга, который был до сторожа; новых туда не добавляют;
* у записи из ``_legacy_acknowledged`` сложность та же, что в ``exemptions``: выросла — отказ (R-1a), упала — обновить
  обе (``cc_budget.py --update-baseline`` делает это сам);
* карточка и запись долга указывают на метод, который в ``exemptions`` есть.

Итог печатает разбивкой — сколько записей с карточкой, сколько старого долга, — а не словом «OK» (R-1f).

Чего здесь нет: метод вне baseline, упавшую сложность и записи о методах, которых в коде уже нет, ловит сам
``cc_budget.py`` (R-1b, R-1c).

Usage:
  python scripts/lint/cc_budget_refs.py                    # как в CI
  python scripts/lint/cc_budget_refs.py --baseline <path>  # другой файл
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
BASELINE_FILE = REPO_ROOT / "scripts" / "lint" / "cc_budget_baseline.json"

# Issue refs в `_refactor_cards` пишутся как ``#NNNN (alias)``. Допускаем
# формат ``#NNNN``, ``#NNNN (anything)``, но требуем ровно один ``#NNNN``.
_ISSUE_REF_RE = re.compile(r"^#(\d+)(?:\s*\(([^)]*)\))?\s*$")

# Метка карточки, которой закрывают запись: по ней карточки долга видно в списке issue.
REQUIRED_LABEL = "type:tech-debt"


def _load_baseline(path: Path) -> dict:
    if not path.exists():
        print(f"cc_budget_refs: missing baseline {path}", file=sys.stderr)
        sys.exit(2)
    return json.loads(path.read_text(encoding="utf-8"))


def _exempt_keys(baseline: dict) -> set[str]:
    """Множество ``"<path>:<method>"`` для каждого грандфазанного метода."""
    out: set[str] = set()
    for rel_path, methods in baseline.get("exemptions", {}).items():
        for method, cc in methods.items():
            if isinstance(cc, int):  # на случай мусора в JSON
                out.add(f"{rel_path}:{method}")
    return out


def _ref_cards(baseline: dict) -> dict[str, str]:
    """Словарь ``"<path>:<method>" -> "#NNNN (alias)"`` из baseline."""
    return dict(baseline.get("_refactor_cards", {}))


def _legacy_entries(baseline: dict) -> list[dict]:
    """Сырые entries из ``_legacy_acknowledged``."""
    return list(baseline.get("_legacy_acknowledged", []))


def _legacy_keys(baseline: dict) -> set[str]:
    """Методы, чья сложность была выше предела ещё до сторожа: карточка им не нужна, но и расти нельзя (R-1a)."""
    out: set[str] = set()
    for entry in _legacy_entries(baseline):
        path = entry.get("path", "")
        method = entry.get("method", "")
        if path and method:
            out.add(f"{path}:{method}")
    return out


def check_local(baseline: dict) -> list[str]:
    """Чисто структурная проверка. Возвращает список нарушений (текст)."""
    violations: list[str] = []
    exempt = _exempt_keys(baseline)
    refs = _ref_cards(baseline)
    legacy = _legacy_keys(baseline)

    # Sanity-check: каждый entry в _legacy_acknowledged обязан реально
    # присутствовать в exemptions (это «фотография» существующего
    # долга; если кто-то удалил запись из exemptions, не почистив
    # legacy — это либо баг, либо рефакторинг завершился, либо враньё).
    for entry in _legacy_entries(baseline):
        path = entry.get("path", "")
        method = entry.get("method", "")
        legacy_cc = entry.get("cc")
        if (
            path not in baseline.get("exemptions", {})
            or method not in baseline.get("exemptions", {}).get(path, {})
        ):
            violations.append(
                f"[FAIL] _legacy_acknowledged: {path}:{method} упоминается "
                f"как legacy, но отсутствует в exemptions (висячая запись)"
            )
            continue
        actual_cc = baseline["exemptions"][path][method]
        # R-1a (ADR-0145 §3.1): cc у legacy-записи ИММУТАБЕЛЕН.
        # Рост сверх legacy.cc → FAIL: «уберите из legacy и заведите
        # _refactor_cards». Снижение только в одном месте тоже FAIL:
        # запись долга стала бы неправдой.
        if legacy_cc is not None and legacy_cc != actual_cc:
            if actual_cc > legacy_cc:
                violations.append(
                    f"[FAIL] {path}:{method} — рост legacy-записи: "
                    f"exemptions cc={actual_cc} > legacy.cc={legacy_cc}; "
                    f"уберите запись из _legacy_acknowledged и добавьте "
                    f"_refactor_cards → #NNNN (см. ADR-0145 R-1a)"
                )
            else:
                violations.append(
                    f"[FAIL] {path}:{method} — снижение cc у legacy-записи: "
                    f"exemptions cc={actual_cc} < legacy.cc={legacy_cc}; "
                    f"обе опускает `python scripts/lint/cc_budget.py --update-baseline` "
                    f"(см. ADR-0145 R-1a)"
                )

    # Каждый non-legacy exempt обязан иметь ref.
    for key in sorted(exempt):
        if key in legacy:
            continue
        if key not in refs:
            violations.append(
                f"[FAIL] {key} — нет записи в _refactor_cards; "
                f"добавьте \"{key}\": \"#NNNN (alias)\" и убедитесь, "
                f"что у issue есть метка `{REQUIRED_LABEL}`"
            )

    # Каждый ref должен ссылаться на существующий non-legacy exempt
    # (не на фантом). Refs на legacy-exempt — допустимы (полезно для
    # карточек, заведенных под уже существующий долг), но не обязательны.
    for key in sorted(refs.keys()):
        if key not in exempt:
            violations.append(
                f"[FAIL] {key} — есть в _refactor_cards, но отсутствует "
                f"в exemptions (висячая ссылка)"
            )
        # Внутри значения тоже проверим формат.
        match = _ISSUE_REF_RE.match(refs[key].strip())
        if not match:
            violations.append(
                f"[FAIL] {key} — значение {refs[key]!r} не похоже на "
                f"'#NNNN' или '#NNNN (alias)'"
            )

    # R-1a follow-up: legacy-список можно «сократить» только в одну
    # сторону: перенести запись из _legacy_acknowledged в обычный
    # exempt+ref. Если у legacy-записи уже есть ref-card, это сигнал
    # «пора убрать из legacy». Не fail-loud (cleanup — отдельная
    # задача), но info-печать, чтобы было видно при прогоне.
    legacy_with_refs = legacy & set(refs.keys())
    for key in sorted(legacy_with_refs):
        print(
            f"  [info] {key} — есть в _legacy_acknowledged, но уже "
            f"имеет ref-card; на следующем refactor можно убрать "
            f"из legacy (cleanup task, см. ADR-0145 R-1a)"
        )

    return violations


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--baseline",
        type=Path,
        default=BASELINE_FILE,
        help=f"Путь к cc_budget_baseline.json (default: {BASELINE_FILE})",
    )
    args = parser.parse_args(argv)

    try:
        baseline_display = args.baseline.relative_to(REPO_ROOT).as_posix()
    except ValueError:
        baseline_display = str(args.baseline)
    baseline = _load_baseline(args.baseline)
    exempt = _exempt_keys(baseline)
    refs = _ref_cards(baseline)
    legacy = _legacy_keys(baseline)

    # R-1f (ADR-0145 §3.1): честная разбивка вместо лукавого «OK».
    # При нуле _refactor_cards старый скрипт печатал «OK — все
    # exemptions имеют ref-cards», что не отличимо от «всё
    # покрыто». Теперь явно видно, сколько legacy-долга без карточки.
    legacy_count = len(legacy)
    ref_count = len(refs)
    # Phantom — это ref-card, указывающая на ключ, которого нет в
    # exemptions. Локальный check это ловит (мы печатаем [FAIL]), но
    # полезно посчитать для финального summary.
    phantom_count = sum(1 for k in refs if k not in exempt)
    print(
        f"cc_budget_refs: проверяю {baseline_display} "
        f"({len(exempt)} exemptions: {ref_count} с ref-card, "
        f"{legacy_count} legacy (амнистия #2186), "
        f"{phantom_count} фантомных)"
    )

    violations = check_local(baseline)
    for v in violations:
        print(v)

    if violations:
        print(
            f"cc_budget_refs: FAIL — {len(violations)} violation(s); "
            f"каждый exemption обязан иметь ref на type:tech-debt issue, "
            f"legacy-cc заморожен (R-1a), phantom-ссылки запрещены.",
            file=sys.stderr,
        )
        return 1
    # R-1f: «OK» только если долг реально покрыт. Legacy-exempt'ы без
    # ref-card — это долг, не «ок». Печатаем честно: на сколько
    # процентов долг под контролем.
    if legacy_count == 0:
        print("cc_budget_refs: OK — все exemptions имеют ref-cards; долга нет.")
    else:
        # Намеренно НЕ печатаем «OK» при наличии legacy: «долг под
        # контролем» ≠ «долга нет».
        print(
            f"cc_budget_refs: долг под контролем, но НЕ покрыт — "
            f"{ref_count}/{len(exempt)} exempt имеют ref-card; "
            f"{legacy_count} legacy-exempt ожидают своих карточек "
            f"(ADR-0145 R-1a)."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

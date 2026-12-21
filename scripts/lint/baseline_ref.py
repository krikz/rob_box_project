#!/usr/bin/env python3
"""Опора гардов CI: ``origin/develop``, а если ``develop`` на origin нет, — ``origin/main`` с предупреждением (#6672).

GitHub удаляет ``develop`` после релизного PR develop → main (09.12 — #5322, 20.12 — после #6616). Гарды, которые
сверяют прогон с develop, падали тогда у всех ошибкой git «couldn't find remote ref develop» (прогон 50682469268),
хотя дело не в проверяемом коде. После релиза main содержит всё, что было в develop, поэтому сверка с ним честная;
предупреждение ``::warning::`` видно в сводке прогона. Сетевой сбой и отсутствие обеих веток — по-прежнему отказ:
пропустить проверку молча гард не вправе.

    python scripts/lint/baseline_ref.py     # печатает подтянутый ref опоры: origin/develop или origin/main
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path
from typing import Callable, Optional

REPO = Path(__file__).resolve().parents[2]
PREFERRED = "develop"
FALLBACK = "main"
MISSING = 2  # код git ls-remote --exit-code, когда подходящей ветки нет


class BaselineError(RuntimeError):
    """Опору не удалось найти или подтянуть."""


def _git(args: list, cwd: Path) -> subprocess.CompletedProcess:
    return subprocess.run(["git", "-C", str(cwd), *args], capture_output=True, text=True)


def remote_has(branch: str, remote: str = "origin", cwd: Path = REPO) -> bool:
    """Есть ли ветка на удалённом репозитории. Ошибка сети или доступа — ``BaselineError``, а не «нет»."""
    probe = _git(["ls-remote", "--exit-code", "--heads", remote, branch], cwd)
    if probe.returncode == 0:
        return True
    if probe.returncode == MISSING:
        return False
    raise BaselineError(f"git ls-remote {remote} {branch}: код {probe.returncode}: {probe.stderr.strip()[-300:]}")


def fetch(branch: str, remote: str = "origin", cwd: Path = REPO) -> str:
    """Подтянуть ветку в ``refs/remotes/<remote>/<branch>`` явным refspec.

    Гарды раньше делали ``git fetch --no-tags origin develop`` и рассчитывали, что ref обновится сам: так бывает,
    только если у remote настроен refspec ``refs/heads/*``. В клоне одной ветки (``--single-branch``) ref не
    появлялся вовсе. Явный refspec не зависит от настройки клона.
    """
    ref = f"{remote}/{branch}"
    done = _git(["fetch", "--no-tags", remote, f"+refs/heads/{branch}:refs/remotes/{ref}"], cwd)
    if done.returncode != 0:
        raise BaselineError(f"git fetch {remote} {branch}: {done.stderr.strip()[-300:]}")
    if _git(["rev-parse", "--verify", "--quiet", ref], cwd).returncode != 0:
        raise BaselineError(f"после git fetch нет {ref}")
    return ref


def resolve(remote: str = "origin", cwd: Path = REPO, warn: Optional[Callable[[str], None]] = None) -> str:
    """Подтянутый ref опоры: ``<remote>/develop``, без develop — ``<remote>/main`` с предупреждением."""
    if remote_has(PREFERRED, remote, cwd):
        return fetch(PREFERRED, remote, cwd)
    if not remote_has(FALLBACK, remote, cwd):
        raise BaselineError(f"на {remote} нет ни {PREFERRED}, ни {FALLBACK}")
    (warn or _stderr)(
        f"::warning title=Опора гарда::ветки {PREFERRED} на {remote} нет (удалена после релиза?) — "
        f"сверяю с {remote}/{FALLBACK} (#6672)"
    )
    return fetch(FALLBACK, remote, cwd)


def _stderr(message: str) -> None:
    print(message, file=sys.stderr)


def main() -> int:
    try:
        print(resolve())
    except BaselineError as exc:
        print(f"FAIL: опора гарда не найдена: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

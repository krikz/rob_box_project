"""У каждой работы на раннере GitHub есть срок (``timeout-minutes``).

Без него зависшая проверка идёт шесть часов и держит выкатку: ворота (``scripts/robot_dev/deploy_gate.py``) ждут исхода
всех проверок коммита. 28.12.2026 «Shell Scripts» двадцать две минуты стояла на загрузке репозитория, хотя обычно вся
работа идёт две-шесть; перезапуск прошёл сразу. Работы на своей машине (``self-hosted``) сюда не входят: холодная сборка
образов длится часами, и обрывать её нельзя.
"""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
#: Файл и работа -> её описание; работа, которая зовёт другой workflow, своего срока не имеет.
JOBS = {
    (path.name, name): job
    for path in sorted((ROOT / ".github/workflows").glob("*.y*ml"))
    for name, job in yaml.safe_load(path.read_text(encoding="utf-8"))["jobs"].items()
    if "uses" not in job
}
#: Самая долгая проверка - около семи минут (28.12.2026); образ для CI собирается дольше.
LONGEST_MIN = 60


@pytest.mark.parametrize("place", [place for place, job in JOBS.items() if "self-hosted" not in str(job["runs-on"])])
def test_a_job_on_a_github_runner_has_a_limit(place):
    limit = JOBS[place].get("timeout-minutes")
    assert limit, f"{place[0]}: у работы {place[1]} нет timeout-minutes - зависнет, и выкатка будет ждать шесть часов"
    assert int(limit) <= LONGEST_MIN

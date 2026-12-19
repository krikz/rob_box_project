"""Резюме марафона с фильтром актов: «ACTS=8,9 START_FROM_ACT=8» (#4077 П4, #4478).

12.12.2026, повтор актов 8-9 (run 48978124010): шаг n908 «найди рецепт борща, только учти то, что ты про меня знаешь»
покраснел. Шаг опирается на факт акта 2 (``requires: [n203_sasha_memory_tea]``), а серия шла с акта 8 со стёртой
e2e-памятью - посылки не было, и робот честно ответил «про тебя у меня в памяти пусто». Раннер должен был передать
шаги актов 1-7 как ``RESUMED`` (шаг получил бы ``SKIP resume:n203_sasha_memory_tea``), но фильтр ``ACTS`` применялся
раньше отсечки ``START_FROM_ACT``: пропущенных актов выходило ноль, ``prior_steps`` - пуст::

    [night 13:00:38] START_FROM_ACT=8: пропущены акты [], prior_steps из их сценариев как RESUMED (0 меток)

Раннер идёт настоящий, ``gh`` - фейк, диспатчи пишутся в файл.

Run:
    python -m pytest tests/unit/e2e_scripts/test_issue_4077_resume_with_acts_filter.py -v -o addopts=""
"""

from __future__ import annotations

import json

from tests.unit.e2e_scripts.test_issue_2890_act_isolation import NIGHT, REPO_ROOT, bash_required
from tests.unit.e2e_scripts.test_issue_3972_marathon_holds_e2e_mode import _run_runner

MANIFEST = REPO_ROOT / ".github" / "e2e" / "scenarios" / "night" / "night_marathon_manifest.json"


def _prior_of(dispatch: str) -> dict:
    """``inputs[prior_steps]=метка=СТАТУС,…`` диспатча акта -> {метка: статус}; поля нет - пусто."""
    for token in dispatch.split():
        if token.startswith("inputs[prior_steps]="):
            pairs = token.split("=", 1)[1].split(",")
            return dict(pair.split("=", 1) for pair in pairs if "=" in pair)
    return {}


def _acts_before(act: str) -> list:
    acts = [str(a["act"]) for a in json.loads(MANIFEST.read_text(encoding="utf-8"))["acts"]]
    return acts[:acts.index(act)]


def test_the_borsch_step_depends_on_a_fact_of_act_two():
    """Посылка теста: зависимость n908 записана в сценарии акта 9, её источник - шаг акта 2."""
    act9 = json.loads((NIGHT / "night_marathon_act9_world_outside_v1.json").read_text(encoding="utf-8"))
    (borsch,) = [step for step in act9["steps"] if step["label"] == "n908_search_borsch_memory"]
    assert borsch["requires"] == ["n203_sasha_memory_tea"]
    act2 = json.loads((NIGHT / "night_marathon_act2_acquaintance_v1.json").read_text(encoding="utf-8"))
    assert "n203_sasha_memory_tea" in [step["label"] for step in act2["steps"]]


@bash_required
def test_series_cut_by_acts_filter_still_marks_every_earlier_act_resumed(tmp_path):
    proc, dispatches = _run_runner(tmp_path, acts="8,9", extra_env={"START_FROM_ACT": "8"})
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert len(dispatches) == 2, dispatches  # играются только акты 8 и 9
    skipped = ",".join(_acts_before("8"))
    assert "пропущены акты [%s]" % skipped in proc.stdout, proc.stdout
    for dispatch in dispatches:
        prior = _prior_of(dispatch)
        assert prior.get("n203_sasha_memory_tea") == "RESUMED", dispatch[:400]
    # итог акта 8 этой серии идёт в акт 9 настоящим, а не резюме
    assert _prior_of(dispatches[1]).get("n801_wake_open") != "RESUMED"


@bash_required
def test_resume_without_filter_is_unchanged(tmp_path):
    proc, dispatches = _run_runner(tmp_path, extra_env={"START_FROM_ACT": "8"})
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "пропущены акты [%s]" % ",".join(_acts_before("8")) in proc.stdout, proc.stdout
    assert len(dispatches) == 3  # акты 8, 9, 10
    assert _prior_of(dispatches[0]).get("n203_sasha_memory_tea") == "RESUMED"


@bash_required
def test_filter_without_resume_passes_no_assumed_steps(tmp_path):
    """Без START_FROM_ACT раннер ничего не объявляет пропущенным: одиночный запуск актов - зависимость не доказана,
    шаг играется (решение #4077 П4), как и раньше."""
    proc, dispatches = _run_runner(tmp_path, acts="8,9")
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "n203_sasha_memory_tea" not in _prior_of(dispatches[0])

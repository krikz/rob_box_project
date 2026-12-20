"""Шаг стража набора в "L: Build All Services" (#6302).

Страж (scripts/ci/check_rmw_zenoh_set.py) сверяет версию rmw_zenoh во всех образах робота. Здесь — как он включён:

* идёт, только когда собраны все три платы: по части набора сравнивать нечего;
* проверяет образы этой сборки: тег канала отдаёт сборка плат, тег сборки — тег канала и коммит запуска;
* его отказ красит прогон — шаг не помечен continue-on-error.
"""

from __future__ import annotations

from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
BUILD_ALL_WF = REPO_ROOT / ".github" / "workflows" / "L-Build-All-Services.yml"
PI_WF = REPO_ROOT / ".github" / "workflows" / "L-Build Pi Services.yml"
PI_JOBS = ("build-main-services", "build-sound-services", "build-vision-services")
GUARD = "Set guard: one rmw_zenoh in every image (#6302)"
CHECKOUT = "Set guard: checkout (#6302)"


def _summary_steps() -> list[dict]:
    return yaml.safe_load(BUILD_ALL_WF.read_text(encoding="utf-8"))["jobs"]["summary"]["steps"]


def _step(name: str) -> dict:
    found = [step for step in _summary_steps() if step.get("name") == name]
    assert len(found) == 1, f"шагов «{name}»: {len(found)}"
    return found[0]


def test_guard_runs_only_when_all_three_boards_are_built():
    for name in (CHECKOUT, GUARD):
        condition = _step(name)["if"]
        assert "!cancelled()" in condition
        for job in PI_JOBS:
            assert f"needs.{job}.result == 'success'" in condition, f"{name}: {job}"


def test_guard_failure_fails_the_run():
    """Набор с разным rmw_zenoh на робота не идёт: шаг не прячет отказ."""
    assert "continue-on-error" not in _step(GUARD)
    assert "continue-on-error" not in _step(CHECKOUT)


def test_guard_checks_the_images_of_this_build():
    step = _step(GUARD)
    assert step["env"] == {"DOCKER_TAG": "${{ needs.build-main-services.outputs.docker_tag }}"}
    run = step["run"]
    assert "python3 scripts/ci/check_rmw_zenoh_set.py" in run
    assert '--docker-tag "$DOCKER_TAG"' in run
    assert '--image-tag "${DOCKER_TAG}-${GITHUB_SHA::7}"' in run, "тег сборки — как его пишет update-image-versions"
    assert '--prefix "$LOCAL_PREFIX"' in run
    assert "--no-ldd" not in run, "в сборке эмулятор есть: связывание проверяется"


def test_guard_has_the_checkout_of_the_run_commit_before_it():
    names = [step.get("name") for step in _summary_steps()]
    assert names.index(CHECKOUT) + 1 == names.index(GUARD)
    checkout = _step(CHECKOUT)
    assert checkout["uses"].startswith("actions/checkout@")
    assert checkout["with"]["ref"] == "${{ github.sha }}"


def test_board_build_hands_over_its_channel_tag():
    """Тег канала вычисляет сборка плат; страж берёт его оттуда, а не повторяет правило веток."""
    workflow = yaml.safe_load(PI_WF.read_text(encoding="utf-8"))
    outputs = workflow[True]["workflow_call"]["outputs"]
    assert outputs["docker_tag"]["value"] == "${{ jobs.prepare.outputs.docker_tag }}"
    assert "docker_tag" in workflow["jobs"]["prepare"]["outputs"]

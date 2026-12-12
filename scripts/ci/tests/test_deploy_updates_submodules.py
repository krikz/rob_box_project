"""Guard #4579: после каждого `git reset --hard` в деплое сабмодули обновляются.

`reset --hard` не двигает сабмодули, и на роботе они оставались там, куда их
поставили руками (vesc_nexus на feature-ветке, ros2leds откатан).

С #5459 чекаут платы меняет один скрипт, `scripts/deploy/pin_checkout.sh`; workflow зовёт его для каждой платы.
Что сабмодули на плате действительно встают на записанный коммит, проверяет
`scripts/deploy/tests/test_pin_checkout.py` на настоящих репозиториях git.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
PIN_CHECKOUT = ROOT / "scripts" / "deploy" / "pin_checkout.sh"
UPDATE_SH = ROOT / "docker" / "main" / "update_and_restart.sh"

RESET = re.compile(r"^\s*git reset --hard", re.M)
UPDATE = "git submodule update --init --recursive"
SYNC = "git submodule sync"


def _check(text: str, window: int) -> int:
    resets = list(RESET.finditer(text))
    for m in resets:
        tail = text[m.end() : m.end() + window]
        assert SYNC in tail, f"нет submodule sync после reset --hard @{m.start()}"
        assert UPDATE in tail, f"нет submodule update после reset --hard @{m.start()}"
    return len(resets)


def test_workflow_changes_board_checkouts_only_through_the_pin_script():
    text = WORKFLOW.read_text(encoding="utf-8")
    assert _check(text, 300) == 0, "reset --hard на плате делает только scripts/deploy/pin_checkout.sh"
    assert len(re.findall(r"pin_checkout\.sh checkout ", text)) == 3  # Vision, Sound, Main


def test_pin_script_updates_submodules_after_its_reset():
    text = PIN_CHECKOUT.read_text(encoding="utf-8")
    commands = [line for line in text.splitlines() if not line.lstrip().startswith("#")]
    resets = [index for index, line in enumerate(commands) if "git reset --hard" in line]
    assert len(resets) == 1
    first_reset = resets[0]
    tail = "\n".join(commands[first_reset:])
    assert SYNC in tail and UPDATE in tail, "после reset --hard нет обновления сабмодулей"
    assert tail.index(SYNC) < tail.index(UPDATE)


def test_update_and_restart_updates_submodules():
    text = UPDATE_SH.read_text(encoding="utf-8")
    assert _check(text, 300) == 1


def test_workflow_has_submodule_verify_step_warning_only():
    text = WORKFLOW.read_text(encoding="utf-8")
    assert "Verify submodules at recorded commits (#4579)" in text
    assert "::warning::" in text

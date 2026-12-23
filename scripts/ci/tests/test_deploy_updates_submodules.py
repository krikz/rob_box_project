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

RESET = "git reset --hard"
UPDATE = "git submodule update --init --recursive"
SYNC = "git submodule sync"


def _commands(text: str) -> list[str]:
    return [line for line in text.splitlines() if not line.lstrip().startswith("#")]


def test_workflow_changes_board_checkouts_only_through_the_pin_script():
    text = WORKFLOW.read_text(encoding="utf-8")
    resets = [line for line in _commands(text) if RESET in line]
    assert not resets, "reset --hard на плате делает только scripts/deploy/pin_checkout.sh"
    assert len(re.findall(r"pin_checkout\.sh checkout ", text)) == 3  # Vision, Sound, Main


def test_pin_script_updates_submodules_after_its_reset():
    commands = _commands(PIN_CHECKOUT.read_text(encoding="utf-8"))
    resets = [index for index, line in enumerate(commands) if RESET in line]
    assert len(resets) == 1
    first_reset = resets[0]
    tail = "\n".join(commands[first_reset:])
    assert SYNC in tail and UPDATE in tail, "после reset --hard нет обновления сабмодулей"
    assert tail.index(SYNC) < tail.index(UPDATE)


def test_workflow_has_submodule_verify_step_warning_only():
    text = WORKFLOW.read_text(encoding="utf-8")
    assert "Verify submodules at recorded commits (#4579)" in text
    assert "::warning::" in text

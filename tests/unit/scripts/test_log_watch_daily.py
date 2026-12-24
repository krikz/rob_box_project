"""Смотритель логов раз в сутки на хосте студии (#4033): обёртка и таймер.

С 22.12 копии ядра диалога в монорепо нет (#4932): без пакета ядра log_watch.py падал на импорте
(`No module named 'rob_box_dialog'`). Обёртка ставит ядро пакетом пина в свой venv и запускает сводку.
"""

import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "observability" / "log_watch_daily.sh"


def test_the_daily_wrapper_is_valid_bash_and_takes_the_core_of_the_pin():
    assert subprocess.run(["bash", "-n", str(SCRIPT)], capture_output=True).returncode == 0
    text = SCRIPT.read_text(encoding="utf-8")
    assert "install_dialog_core.sh" in text and "docker/sound/voice_assistant/Dockerfile" in text
    assert "--send-tg" not in text, "в Telegram смотритель без слова владельца не пишет"
    assert "--cases" in text and "--json" in text


def test_the_card_is_kept_from_the_journal_the_wrapper_writes_and_has_a_switch():
    text = SCRIPT.read_text(encoding="utf-8")
    assert text.count('--journal-dir "$OUT/journal"') == 2
    step = text.split('if [ "${LOG_WATCH_CARD:-on}" != "off" ]; then', 1)[1].split("\nfi", 1)[0]
    assert "log_card.py" in step and "--apply" in step


def test_the_timer_runs_the_wrapper_once_a_day():
    service = (REPO / "docker" / "studio" / "log-watch.service").read_text(encoding="utf-8")
    timer = (REPO / "docker" / "studio" / "log-watch.timer").read_text(encoding="utf-8")
    assert "@REPO_ROOT@/scripts/observability/log_watch_daily.sh" in service and "Type=oneshot" in service
    assert "OnCalendar=*-*-* 06:00:00 UTC" in timer and "Persistent=true" in timer


def test_the_dockerfile_still_pins_the_core():
    dockerfile = (REPO / "docker" / "sound" / "voice_assistant" / "Dockerfile").read_text(encoding="utf-8")
    assert "rob_box_dialog_core@" in dockerfile, "обёртка берёт пин ядра отсюда"

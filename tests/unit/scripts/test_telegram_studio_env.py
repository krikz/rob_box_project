"""Скрипты студии, которые запускает крон Hermes, работают на системном Python хоста (#6310).

Hermes запускает .sh со своим окружением: первым в PATH стоит его Python 3.14 без numpy и Pillow, в PYTHONPATH —
его пакеты. Движок feed-studio под ним не стартует: крон медиатеки падал так каждый час («No module named 'numpy'»).
"""

import os
import re
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
TELEGRAM = REPO / "scripts" / "telegram"
ENGINE_SCRIPTS = ("studio_digest.sh", "studio_library.sh", "studio_reel.sh")
# Остальные скрипты кронов Hermes: сессия анализа, публикатор, ручной опрос и сбор фактов. Под Python 3.14 Hermes
# они шли, но без numpy (ролик прогона в черновике — без подложки карты) и не на том интерпретаторе, на котором
# работают сервис кнопок studio-watch и тесты.
CRON_SCRIPTS = ENGINE_SCRIPTS + ("studio_session.sh", "studio_publish.sh", "studio_poll.sh", "studio_facts.sh")


@pytest.mark.parametrize("name", CRON_SCRIPTS)
def test_engine_scripts_use_the_studio_interpreter_not_whatever_python3_is_first(name):
    script = (TELEGRAM / name).read_text(encoding="utf-8")
    code = "\n".join(line for line in script.splitlines() if not line.lstrip().startswith("#"))
    assert "studio_env.sh" in code, "окружение студии подключено"
    assert not re.search(r"\bpython3\b", code), "голый python3 в кроне Hermes — его Python без numpy"
    assert code.index("studio_env.sh") < code.index("$STUDIO_PYTHON")


@pytest.mark.skipif(not Path("/usr/bin/python3").is_file() or os.name == "nt", reason="нужен системный /usr/bin/python3 и bash")
def test_studio_env_picks_the_system_python_and_drops_foreign_packages(tmp_path):
    impostor = tmp_path / "bin" / "python3"
    impostor.parent.mkdir()
    impostor.write_text("#!/bin/sh\necho impostor\nexit 3\n", encoding="utf-8")
    impostor.chmod(0o755)
    env = {
        "PATH": f"{impostor.parent}:/usr/bin:/bin",
        "PYTHONPATH": str(tmp_path / "foreign-site-packages"),
        "VIRTUAL_ENV": str(tmp_path / "venv"),
        "HOME": str(tmp_path),
    }
    probe = (
        f". {TELEGRAM / 'studio_env.sh'}; "
        '"$STUDIO_PYTHON" -c "import os, sys; print(sys.executable); print(os.environ.get(\'PYTHONPATH\', \'-\'))"; '
        'echo "venv=${VIRTUAL_ENV:-нет}"'
    )
    done = subprocess.run(["bash", "-c", probe], env=env, capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    executable, pythonpath, venv = done.stdout.split("\n")[:3]
    assert executable == "/usr/bin/python3" and pythonpath == "-" and venv == "venv=нет"
    done = subprocess.run(["bash", "-c", probe], env=dict(env, STUDIO_PYTHON=str(impostor)), capture_output=True, text=True, timeout=30)
    assert "impostor" in done.stdout, "STUDIO_PYTHON задаёт интерпретатор явно"

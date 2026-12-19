"""#5301: пульс bond Nav2 — раз в 0.5 с.

Семь серверов Nav2 и менеджер жизненного цикла слали в /bond 140 сообщений в
секунду (замер 09.12.2026, Main Pi, Humble: литерал 0.1 с). Тема у bond одна на
всех, отбор по id идёт уже в обработчике, поэтому каждое сообщение получает
каждый процесс Nav2: 3.5–7 % ядра на процесс, около трети ядра на всё.

В Humble период был литералом, и образ пересобирал nav2_util и
nav2_lifecycle_manager с патчем. В Nav2 1.5 (Lyrical, #6302) это параметр
``bond_heartbeat_period`` у каждого узла жизненного цикла и у менеджера (по
умолчанию 0.25 с): патча нет, период задан в nav2_params.yaml и у узлов маски
скорости в start_nav2_direct.sh.

Чем платим: менеджер рвёт связь, когда пульса нет bond_timeout (4.0 с). Пульс
приходит раз в период, значит сервер может молчать без сброса Nav2 не 3.9 с,
а 3.5 с. Таймаут и реакция менеджера на разрыв не меняются.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2_DIR = REPO / "docker" / "main" / "nav2"
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
START = REPO / "docker" / "main" / "scripts" / "nav2" / "start_nav2_direct.sh"
PERIOD_S = 0.5

sys.path.insert(0, str(REPO / "docker" / "main" / "scripts" / "nav2"))
from healthcheck_budget import BOND_TIMEOUT_S, PROBE_DEADLINE_S  # noqa: E402


def _params() -> dict:
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def test_manager_and_every_managed_server_beat_every_half_second():
    params = _params()
    manager = params["lifecycle_manager_navigation"]["ros__parameters"]
    assert manager["bond_heartbeat_period"] == PERIOD_S
    for server in manager["node_names"]:
        assert params[server]["ros__parameters"]["bond_heartbeat_period"] == PERIOD_S, server


def test_speed_mask_nodes_beat_with_the_same_period():
    script = START.read_text(encoding="utf-8")
    assert re.search(r"^\s*NAV2_BOND_HEARTBEAT_S=([0-9.]+)$", script, re.MULTILINE).group(1) == str(PERIOD_S)
    for node in ("speed_mask_server", "costmap_filter_info_server", "lifecycle_manager_speed_mask"):
        start = script.index(f"-r __node:={node}")
        command = script[script.rindex("ros2 run", 0, start):script.index("&", start)]
        assert '-p bond_heartbeat_period:="$NAV2_BOND_HEARTBEAT_S"' in command, node


def test_period_fits_the_bond_timeout_and_the_healthcheck_budget():
    assert PERIOD_S > 0.10
    # Сколько сервер может молчать без сброса Nav2: таймаут минус один период (пульс мог уйти
    # прямо перед паузой). Дедлайн пробы healthcheck выбран «короче bond» — он обязан остаться
    # короче и этого окна, иначе число в healthcheck_budget.py теряет смысл.
    silence_tolerated_s = BOND_TIMEOUT_S - PERIOD_S
    assert PROBE_DEADLINE_S < silence_tolerated_s
    # Связь образуется по первому пульсу сервера, а менеджер ждёт её bond_timeout / 2
    # (lifecycle_manager.cpp, waitUntilFormed). В окно ожидания должны влезть три пульса,
    # чтобы потеря одного на обнаружении темы и одного под нагрузкой не срывала запуск Nav2.
    assert 3 * PERIOD_S < BOND_TIMEOUT_S / 2


def test_lyrical_image_does_not_rebuild_nav2_util_for_the_period():
    """Период — параметр Nav2 1.5: пересборка nav2_util с патчем не нужна и не делается."""
    assert not (NAV2_DIR / "bond_heartbeat_period.patch").exists()
    assert "bond_heartbeat_period.patch" not in (NAV2_DIR / "Dockerfile").read_text(encoding="utf-8")

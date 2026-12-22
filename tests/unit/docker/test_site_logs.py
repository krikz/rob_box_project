"""Журналы стека площадки в Loki (#6302): docker/site/compose.site-logs.yaml и docker/site/promtail/promtail-site.yaml.

Ошибиться здесь можно в три стороны: promtail не возьмёт контейнер стека (журнала нет, когда он нужен), возьмёт строку
с PIN консоли (PIN уйдёт в Loki и Grafana всей сети) или разъедется с образом promtail плат робота (на Docker 29 старый
клиент API не стартует, #3659).
"""

from __future__ import annotations

import re
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
SITE = REPO / "docker" / "site"
CONFIG = SITE / "promtail" / "promtail-site.yaml"
COMPOSE = SITE / "compose.site-logs.yaml"


def _config() -> dict:
    return yaml.safe_load(CONFIG.read_text(encoding="utf-8"))


def _name_filters() -> list[str]:
    (scrape,) = _config()["scrape_configs"]
    (sd,) = scrape["docker_sd_configs"]
    (name_filter,) = [item for item in sd["filters"] if item["name"] == "name"]
    return name_filter["values"]


def test_every_container_of_the_site_stack_is_shipped() -> None:
    stack = yaml.safe_load((SITE / "compose.site.yaml").read_text(encoding="utf-8"))
    names = [service["container_name"] for service in stack["services"].values()]
    assert "rob-box-quest-site" in names and "zenoh-site-router" in names
    missing = [name for name in names if not any(re.search(value, name) for value in _name_filters())]
    assert not missing, f"контейнеры стека площадки без журнала в Loki: {missing}"


def test_the_trial_stacks_are_not_shipped() -> None:
    """Пробные стеки (§8.2, §8.3) живут минуты и под своими именами — в Loki им не место."""
    for compose in ("compose.trial.yaml", "compose.link-trial.yaml"):
        stack = yaml.safe_load((SITE / compose).read_text(encoding="utf-8"))
        for service in stack["services"].values():
            name = service.get("container_name", "")
            assert not any(re.search(value, name) for value in _name_filters()), f"{compose}: {name}"


def test_the_console_pin_line_never_reaches_loki() -> None:
    source = (REPO / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py").read_text(encoding="utf-8")
    (pin_line,) = re.findall(r'f"(🔑 Quest PIN: \{ACTIVE_PIN\}[^"]*)"', source)
    sample = pin_line.replace("{ACTIVE_PIN}", "123456")
    (scrape,) = _config()["scrape_configs"]
    drops = [stage["drop"]["expression"] for stage in scrape["pipeline_stages"] if "drop" in stage]
    assert any(re.search(expression, f"[WARN] [1797922246.68] [quest_node]: {sample}") for expression in drops), (
        "строка с PIN консоли ушла бы в Loki"
    )
    # Стадия drop — после разбора docker: иначе выражение смотрело бы на обёртку JSON, а не на строку журнала.
    stages = [next(iter(stage)) for stage in scrape["pipeline_stages"]]
    assert stages.index("docker") < stages.index("drop")


def test_the_lines_shipped_go_to_the_local_loki_under_the_site_host_label() -> None:
    (client,) = _config()["clients"]
    assert client["url"] == "http://127.0.0.1:3100/loki/api/v1/push"
    assert client["external_labels"] == {"host": "katana-site"}


def test_the_promtail_image_is_the_one_of_the_robot_boards() -> None:
    service = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["promtail-site"]
    main = yaml.safe_load((REPO / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8"))
    assert service["image"] == main["services"]["promtail"]["image"]
    assert "./promtail/promtail-site.yaml:/etc/promtail/config.yml:ro" in service["volumes"]
    assert any(volume.endswith(":/var/lib/promtail") for volume in service["volumes"]), "позиции чтения — на томе (#5409)"
    assert service["network_mode"] == "host"

"""Доска Grafana «Площадка: консоль Quest, руль и линк» (#6302): rob_box_site_console.json.

Доска считает строки журналов консоли и сторожа площадки (Loki, promtail-site). Сломать её молча может правка текста
строки журнала: запрос по старой фразе просто покажет ноль, и «руль не снимался» будет враньём. Поэтому каждая фраза
фильтра здесь сверяется с исходником, который её пишет.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
DASHBOARDS = REPO / "docker" / "monitoring" / "config" / "grafana" / "provisioning" / "dashboards"
DASHBOARD = DASHBOARDS / "rob_box_site_console.json"
SOURCES = {
    "rob-box-quest-site": [REPO / "src" / "rob_box_quest" / "rob_box_quest"],
    "zenoh-site-watchdog": [REPO / "docker" / "site" / "scripts" / "site_gate_watchdog.py"],
}


def _dashboard() -> dict:
    return json.loads(DASHBOARD.read_text(encoding="utf-8"))


def _source_text(container: str) -> str:
    texts = []
    for root in SOURCES[container]:
        files = [root] if root.is_file() else sorted(root.rglob("*.py"))
        texts += [path.read_text(encoding="utf-8") for path in files]
    return "\n".join(texts)


def _targets() -> list[str]:
    return [target["expr"] for panel in _dashboard()["panels"] for target in panel["targets"]]


def test_the_dashboard_is_loki_only_and_has_its_own_uid_and_panel_ids() -> None:
    dashboard = _dashboard()
    others = [json.loads(path.read_text(encoding="utf-8")).get("uid") for path in DASHBOARDS.glob("*.json") if path != DASHBOARD]
    assert dashboard["uid"] not in others
    ids = [panel["id"] for panel in dashboard["panels"]]
    assert len(ids) == len(set(ids))
    for panel in dashboard["panels"]:
        assert panel["datasource"] == {"type": "loki", "uid": "Loki"}, panel["title"]


def test_every_query_reads_a_container_that_promtail_site_ships() -> None:
    config = yaml.safe_load((REPO / "docker" / "site" / "promtail" / "promtail-site.yaml").read_text(encoding="utf-8"))
    (scrape,) = config["scrape_configs"]
    (name_filter,) = [item for item in scrape["docker_sd_configs"][0]["filters"] if item["name"] == "name"]
    for expr in _targets():
        containers = re.findall(r'container="([^"]+)"', expr)
        assert containers, f"запрос без контейнера: {expr}"
        for container in containers:
            assert container in SOURCES, f"{container}: строк этого контейнера доска не знает"
            assert any(re.search(value, container) for value in name_filter["values"]), f"{container} не идёт в Loki"


def test_every_phrase_the_dashboard_counts_is_still_written_by_its_source() -> None:
    missing = []
    for expr in _targets():
        (container,) = set(re.findall(r'container="([^"]+)"', expr))
        source = _source_text(container)
        for phrase in re.findall(r'\|= "([^"]+)"', expr):
            if phrase.replace("quest: ", "") not in source:
                missing.append((container, phrase))
        for key in re.findall(r'(\w+)=\(\?P<', expr):
            if f"{key}=" not in source:
                missing.append((container, f"{key}="))
    assert not missing, f"фразы доски, которых исходник больше не пишет (запрос покажет ноль): {missing}"

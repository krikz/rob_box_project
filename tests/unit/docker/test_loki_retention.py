"""Срок хранения журналов в Loki исполняется, а не только записан (#4375).

``limits_config.retention_period`` — это срок. Удаляет по нему compactor, и только при ``retention_enabled: true``.
У индексов tsdb и boltdb-shipper ``table_manager`` ничего не удаляет. Замер 10.12.2026 на сборочной машине (Loki
2.9.2): срок в конфиге 7 суток, ``/config`` показывал ``retention_enabled: false``, метрика последнего успешного
прохода удаления была 0; за 36 суток записано 4,46 ГБ чанков, удалено 0. Диск машины был занят на 99–100 %.

Опыт на том же образе со сжатыми сроками (хранение 24 ч, цикл 1 мин): без блока ``compactor`` чанк с отметкой
«48 часов назад» остаётся, с блоком — удаляется вместе с индексом своих суток. Протокол — в описании PR.
"""

from __future__ import annotations

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
CONFIG = REPO / "docker" / "monitoring" / "config" / "loki-config.yaml"
# Индексы, для которых срок хранения исполняет только compactor.
COMPACTOR_ONLY_STORES = {"tsdb", "boltdb-shipper"}


def _config() -> dict:
    return yaml.safe_load(CONFIG.read_text(encoding="utf-8"))


def test_retention_period_is_set() -> None:
    assert _config()["limits_config"].get("retention_period"), "в limits_config нет retention_period: журналы бессрочны"


def test_retention_is_enforced_by_the_compactor() -> None:
    config = _config()
    stores = {period["store"] for period in config["schema_config"]["configs"]}
    if not stores & COMPACTOR_ONLY_STORES:
        return
    compactor = config.get("compactor") or {}
    assert compactor.get("retention_enabled") is True, (
        f"индекс {sorted(stores)}: срок хранения исполняет только compactor, а compactor.retention_enabled не true — "
        "Loki не удалит ни одного чанка"
    )
    assert compactor.get("working_directory"), "compactor.working_directory не задан: метки удаления писать некуда"
    assert (
        compactor.get("shared_store") == "filesystem"
    ), "compactor.shared_store должен называть то же хранилище, что schema_config (filesystem)"


def test_compactor_works_inside_the_data_volume() -> None:
    """Каталог compactor лежит в томе loki-data: метки удаления переживают пересоздание контейнера."""
    config = _config()
    prefix = config["common"]["path_prefix"].rstrip("/")
    assert (config["compactor"]["working_directory"] + "/").startswith(prefix + "/")
    compose = yaml.safe_load((REPO / "docker" / "monitoring" / "docker-compose.yaml").read_text(encoding="utf-8"))
    volumes = [str(volume) for volume in compose["services"]["loki"]["volumes"]]
    assert any(
        volume.endswith(f":{prefix}") for volume in volumes
    ), f"том данных Loki не смонтирован в {prefix}: {volumes}"

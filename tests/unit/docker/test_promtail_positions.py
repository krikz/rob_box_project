"""Позиции чтения promtail переживают пересоздание контейнера (#5409).

promtail помнит, до какого места он прочёл каждый журнал, в файле позиций. Файл лежал в ``/tmp`` контейнера.
Деплой пересоздаёт контейнер, файл пропадал, и promtail читал ``/var/log/*.log`` с начала.

Замер 10.12.2026, деплой 48601642933: за 10 минут после деплоя в Loki легло 487 284 строки ``/var/log`` с временем
деплоя (Main Pi 96 417, Sound Pi 52 970, Vision Pi 337 897). Первая же пачка упиралась в предел приёма Loki
(``status=429``, #4484). Обычный час работы робота даёт 18 799 строк.

Теперь файл позиций лежит на именованном томе. Том переживает ``docker compose down`` и ``up --force-recreate``.

Тест читает compose-файлы и настройки promtail трёх плат как YAML. Без docker, без сети.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
ROLES = ("main", "vision", "sound")


def _compose(role: str) -> dict:
    return yaml.safe_load((REPO / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))


def _promtail_config_text(role: str) -> str:
    return (REPO / "docker" / role / "config" / "monitoring" / "promtail-config.yaml").read_text(encoding="utf-8")


def _positions_file(role: str) -> str:
    return yaml.safe_load(_promtail_config_text(role))["positions"]["filename"]


def _promtail_mounts(role: str) -> list[tuple[str, str, str]]:
    """Монтирования сервиса promtail: (источник, путь в контейнере, режим)."""
    mounts = []
    for entry in _compose(role)["services"]["promtail"]["volumes"]:
        source, target, *mode = str(entry).split(":")
        mounts.append((source, target, mode[0] if mode else "rw"))
    return mounts


@pytest.mark.parametrize("role", ROLES)
def test_positions_file_lies_on_a_named_volume(role: str) -> None:
    positions = _positions_file(role)
    declared = _compose(role).get("volumes") or {}

    holders = [
        (source, target, mode)
        for source, target, mode in _promtail_mounts(role)
        if positions.startswith(target.rstrip("/") + "/")
    ]

    assert holders, (
        f"docker/{role}: файл позиций {positions} не лежит ни на одном монтировании сервиса promtail — "
        "он пропадёт при пересоздании контейнера, и promtail перечитает /var/log с начала"
    )
    source, target, mode = max(holders, key=lambda holder: len(holder[1]))
    assert source in declared, (
        f"docker/{role}: {target} смонтирован из {source!r}, а это не именованный том из раздела volumes: {sorted(declared)}"
    )
    assert mode != "ro", f"docker/{role}: том {source} смонтирован только на чтение — promtail не запишет позиции"


@pytest.mark.parametrize("role", ROLES)
def test_positions_file_is_not_in_a_directory_that_dies_with_the_container(role: str) -> None:
    positions = _positions_file(role)

    assert not positions.startswith(("/tmp/", "/run/")), f"docker/{role}: {positions} живёт до пересоздания контейнера"


def test_three_boards_keep_positions_in_the_same_place() -> None:
    """Настройки promtail трёх плат различаются только именем платы."""
    texts = {role: re.sub(r"host: \S+-pi", "host: <плата>", _promtail_config_text(role)) for role in ROLES}

    assert texts["main"] == texts["vision"] == texts["sound"]
    assert len({_positions_file(role) for role in ROLES}) == 1


def test_deploy_stops_the_stack_without_removing_volumes() -> None:
    """``compose down -v`` стёр бы том позиций, а с ним сертификат Quest и состояние сторожа на Sound Pi."""
    workflow = (REPO / ".github" / "workflows" / "L-Deploy and Verify.yml").read_text(encoding="utf-8")
    down_lines = [
        line.strip()
        for line in workflow.splitlines()
        if "docker compose down" in line and not line.lstrip().startswith("#")
    ]

    assert down_lines, "в деплое не нашлось ни одной строки docker compose down — тест смотрит не туда"
    removing = [line for line in down_lines if re.search(r"compose down\b.*(\s-v\b|--volumes\b)", line)]
    assert not removing, f"деплой удаляет тома: {removing}"

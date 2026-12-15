"""Порядок фаз в L: Deploy and Verify (#3660): подготовка и Pull на всех трёх Pi — до первой остановки.

08.12.2026 выкатка упала на «[Main Pi] Pull Docker Images» (таймаут реестра), когда Vision и Sound уже были
пересозданы: 20 минут робот был обновлён наполовину. Теперь чекаут, хостовые файлы, ресурсный пак и Pull идут на
всех платах раньше любой остановки контейнеров; остановка и запуск — в прежнем порядке Vision → Sound → Main
(ADR-0159 §3.4). Тест читает workflow как текст, как и соседние тесты деплоя.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
BOARDS = ("Vision Pi", "Sound Pi", "Main Pi")
#: Шаги, которые трогают работающие контейнеры платы. До них на всех платах должна пройти подготовка.
TOUCHING = ("Stop Containers", "Start Containers")
#: Подготовка платы: ничего не останавливает, может упасть (сеть, реестр, ресурсный пак).
PREPARING = ("Update Code", "Pull Docker Images")


def _names() -> list[str]:
    parts = re.split(r"(?m)^      - name: ", WORKFLOW.read_text(encoding="utf-8"))[1:]
    return [part.splitlines()[0].strip().strip('"') for part in parts]


def _index(name: str) -> int:
    found = [index for index, step in enumerate(_names()) if step == name]
    assert len(found) == 1, f"шагов «{name}»: {len(found)}, ожидался один"
    return found[0]


def _first_touch() -> int:
    return min(_index(f"[{board}] {step}") for board in BOARDS for step in TOUCHING)


@pytest.mark.parametrize("board", BOARDS)
@pytest.mark.parametrize("step", PREPARING)
def test_every_board_is_prepared_before_any_container_stops(
    board: str, step: str
) -> None:
    assert _index(f"[{board}] {step}") < _first_touch(), (
        f"«[{board}] {step}» идёт после первой остановки контейнеров: отказ на этом шаге оставит робота "
        "обновлённым наполовину (#3660, разбор 08.12.2026)"
    )


def test_all_submodules_are_checked_before_any_container_stops() -> None:
    assert (
        _index("[All Pi] Verify submodules at recorded commits (#4579)")
        < _first_touch()
    )


def test_stop_and_start_keep_the_board_order() -> None:
    """ADR-0159 §3.4: Vision → Sound → Main; каждая плата запускается до остановки следующей."""
    order = [_index(f"[{board}] {step}") for board in BOARDS for step in TOUCHING]
    assert order == sorted(order), [
        f"{board}: {step}" for board in BOARDS for step in TOUCHING
    ]


@pytest.mark.parametrize("board", BOARDS)
def test_time_sync_stays_right_before_its_board_stops(board: str) -> None:
    """Синхронизация часов платы — непосредственно в её фазе остановки, а не в подготовке."""
    sync = _index(f"[{board}] Sync System Time")
    assert _first_touch() > _index("[Main Pi] Pull Docker Images")
    assert sync < _index(f"[{board}] Stop Containers")
    assert sync > _index("[Main Pi] Pull Docker Images")

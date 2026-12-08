#!/usr/bin/env python3
"""Сводка стенда разворотов в HIL (#4377, #4475): каталоги прогонов → таблица.

    python scripts/hil/turns/turn_summary.py <TURNS_OUT> [--json]

Каталог прогона — ``<сцена>_<повтор>`` из ``scripts/hil/turns/run_turn.sh``: ``result.json`` пишет
``turnbench.py`` в контейнере gazebo, ``guard.log`` и ``nav2_skips.txt`` снимает оркестр с Main Pi.

Сводка только считает то, что лежит в файлах, и ничего не оценивает:

* исход — поле ``status`` из ``result.json``; каталог без исхода идёт отдельной строкой «нет исхода»
  и в счёт прогонов сцены не входит;
* стопы защиты — переходы ``→ stop`` в журнале ``proximity-guard`` (как в первой таблице,
  docs/research/2026-11-05-nav2-hil-tuning.md §10.1), а не число пакетов ``/cmd_vel_emergency``;
* дрейф — размах ``T_world_odom`` за прогон: насколько мир «уезжает» в системе local costmap;
* «летальная ближе стены» — кадры costmap, где ближайшая летальная клетка ближе настоящей стены
  больше чем на клетку (0.05 м). Признак призрака #4377, но не доказательство: на развороте TF на штамп
  кадра часто нет, и счёт плавает на ±1 клетку (§10.2).
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable, Optional, Sequence

#: Порядок сцен в таблице — как в run_turn.sh и в §10.1.
SCENE_ORDER = ("spin", "turn_out", "back_in", "turn90", "door_turn", "back_up", "open_spin")
SUCCEEDED = "SUCCEEDED"
_LABEL = re.compile(r"^(?P<scene>.+)_(?P<rep>\d+)$")
_GUARD_STOP = "→ stop"


@dataclass(frozen=True)
class Run:
    """Один прогон: то, что записали turnbench.py и оркестр."""

    scene: str
    rep: int
    status: str
    sim_s: Optional[float]
    guard_stops: Optional[int]
    recoveries: Optional[int]
    path_m: Optional[float]
    rot_rad: Optional[float]
    min_clearance_m: Optional[float]
    err_xy_m: Optional[float]
    drift_m: Optional[float]
    drift_deg: Optional[float]
    frames: Optional[int]
    lethal_closer_frames: Optional[int]
    nav2_skips: Optional[int]


@dataclass(frozen=True)
class SceneRow:
    """Строка таблицы: все прогоны одной сцены."""

    scene: str
    runs: int
    succeeded: int
    statuses: tuple[str, ...]
    sim_s: tuple[Optional[float], ...]
    guard_stops: tuple[Optional[int], ...]
    recoveries: tuple[Optional[int], ...]
    min_clearance_m: tuple[Optional[float], ...]
    drift_m: tuple[Optional[float], ...]
    drift_deg: tuple[Optional[float], ...]
    lethal_closer_frames: tuple[Optional[int], ...]
    frames: tuple[Optional[int], ...]


def split_label(name: str) -> Optional[tuple[str, int]]:
    """``turn_out_2`` → ``("turn_out", 2)``. Имя без номера повтора — не прогон."""
    found = _LABEL.match(name)
    if found is None:
        return None
    return found.group("scene"), int(found.group("rep"))


def count_guard_stops(guard_log: str) -> int:
    """Число входов защиты в ``stop`` (``warn → stop``, ``clear → stop``)."""
    return sum(1 for line in guard_log.splitlines() if _GUARD_STOP in line)


def _number(value: object) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if isinstance(value, float) and (math.isnan(value) or math.isinf(value)):
        return None
    return float(value)


def _whole(value: object) -> Optional[int]:
    number = _number(value)
    return None if number is None else int(number)


def run_from_files(
    scene: str,
    rep: int,
    result_text: str,
    guard_log: Optional[str] = None,
    nav2_skips_text: Optional[str] = None,
) -> Optional[Run]:
    """Содержимое файлов каталога → прогон. Нет исхода в ``result.json`` — ``None``."""
    try:
        tasks = json.loads(result_text)
    except json.JSONDecodeError:
        return None
    if not isinstance(tasks, list) or not tasks or not isinstance(tasks[0], dict):
        return None
    task = tasks[0]
    status = task.get("status")
    if not isinstance(status, str) or not status:
        return None
    drift = task.get("T_wo_drift") or {}
    dx, dy = _number(drift.get("dx_m")), _number(drift.get("dy_m"))
    costmap = task.get("costmap_run") or {}
    skips: Optional[int] = None
    if nav2_skips_text is not None and nav2_skips_text.strip().isdigit():
        skips = int(nav2_skips_text.strip())
    return Run(
        scene=scene,
        rep=rep,
        status=status,
        sim_s=_number(task.get("sim_s")),
        guard_stops=None if guard_log is None else count_guard_stops(guard_log),
        recoveries=_whole(task.get("recoveries")),
        path_m=_number(task.get("path_m")),
        rot_rad=_number(task.get("rot_truth_rad")),
        min_clearance_m=_number(task.get("min_clearance_m")),
        err_xy_m=_number(task.get("err_xy_m")),
        drift_m=None if dx is None or dy is None else round(math.hypot(dx, dy), 3),
        drift_deg=_number(drift.get("dyaw_deg")),
        frames=_whole(costmap.get("frames")),
        lethal_closer_frames=_whole(costmap.get("lethal_closer_than_wall_frames")),
        nav2_skips=skips,
    )


def _read(path: Path) -> Optional[str]:
    if not path.is_file():
        return None
    return path.read_text(encoding="utf-8", errors="replace")


def load_runs(directory: Path) -> tuple[list[Run], list[str]]:
    """Каталог TURNS_OUT → прогоны и имена каталогов без исхода."""
    runs: list[Run] = []
    missing: list[str] = []
    for child in sorted(directory.iterdir()):
        if not child.is_dir():
            continue
        label = split_label(child.name)
        if label is None:
            continue
        result_text = _read(child / "result.json")
        run = None
        if result_text is not None:
            run = run_from_files(
                label[0],
                label[1],
                result_text,
                guard_log=_read(child / "guard.log"),
                nav2_skips_text=_read(child / "nav2_skips.txt"),
            )
        if run is None:
            missing.append(child.name)
        else:
            runs.append(run)
    return runs, missing


def _scene_rank(scene: str) -> tuple[int, str]:
    return (SCENE_ORDER.index(scene) if scene in SCENE_ORDER else len(SCENE_ORDER), scene)


def summarize(runs: Iterable[Run]) -> list[SceneRow]:
    """Прогоны → строки таблицы, сцены в порядке :data:`SCENE_ORDER`, повторы по номеру."""
    by_scene: dict[str, list[Run]] = {}
    for run in runs:
        by_scene.setdefault(run.scene, []).append(run)
    rows = []
    for scene in sorted(by_scene, key=_scene_rank):
        group = sorted(by_scene[scene], key=lambda item: item.rep)
        rows.append(
            SceneRow(
                scene=scene,
                runs=len(group),
                succeeded=sum(1 for item in group if item.status == SUCCEEDED),
                statuses=tuple(item.status for item in group),
                sim_s=tuple(item.sim_s for item in group),
                guard_stops=tuple(item.guard_stops for item in group),
                recoveries=tuple(item.recoveries for item in group),
                min_clearance_m=tuple(item.min_clearance_m for item in group),
                drift_m=tuple(item.drift_m for item in group),
                drift_deg=tuple(item.drift_deg for item in group),
                lethal_closer_frames=tuple(item.lethal_closer_frames for item in group),
                frames=tuple(item.frames for item in group),
            )
        )
    return rows


def _cell(values: Sequence[object], digits: Optional[int] = None) -> str:
    parts = []
    for value in values:
        if value is None:
            parts.append("—")
        elif digits is not None and isinstance(value, float):
            parts.append(f"{value:.{digits}f}")
        elif isinstance(value, float) and value.is_integer():
            parts.append(str(int(value)))
        else:
            parts.append(str(value))
    return ", ".join(parts)


def _span(values: Sequence[Optional[float]], digits: int) -> str:
    known = [value for value in values if value is not None]
    if not known:
        return "—"
    low, high = min(known), max(known)
    if round(low, digits) == round(high, digits):
        return f"{low:.{digits}f}"
    return f"{low:.{digits}f}–{high:.{digits}f}"


def markdown(rows: Sequence[SceneRow], missing: Sequence[str] = ()) -> str:
    """Таблица Markdown. Каталоги без исхода — отдельной строкой под таблицей."""
    lines = [
        "| сцена | доехал | исходы | время, с | стопы защиты | восст. | мин. зазор, м "
        "| дрейф odom, м / ° | летальная ближе стены, кадров из |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for row in rows:
        closer = ", ".join(
            "—" if count is None else f"{count}/{total if total is not None else '—'}"
            for count, total in zip(row.lethal_closer_frames, row.frames)
        )
        lines.append(
            f"| `{row.scene}` | **{row.succeeded}/{row.runs}** | {_cell(row.statuses)} | {_cell(row.sim_s, 1)} "
            f"| {_cell(row.guard_stops)} | {_cell(row.recoveries)} | {_cell(row.min_clearance_m, 3)} "
            f"| {_span(row.drift_m, 2)} / {_span(row.drift_deg, 1)} | {closer} |"
        )
    if missing:
        lines.append("")
        lines.append("Нет исхода (сбой стенда, в счёт не входит): " + ", ".join(f"`{name}`" for name in missing) + ".")
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("directory", type=Path, help="каталог TURNS_OUT")
    parser.add_argument("--json", action="store_true", help="вместо таблицы — прогоны в JSON")
    arguments = parser.parse_args(argv)
    if not arguments.directory.is_dir():
        print(f"нет каталога {arguments.directory}", file=sys.stderr)
        return 2
    runs, missing = load_runs(arguments.directory)
    if arguments.json:
        print(json.dumps({"runs": [asdict(run) for run in runs], "missing": missing}, ensure_ascii=False, indent=1))
    else:
        print(markdown(summarize(runs), missing))
    return 0 if runs else 1


if __name__ == "__main__":
    sys.exit(main())

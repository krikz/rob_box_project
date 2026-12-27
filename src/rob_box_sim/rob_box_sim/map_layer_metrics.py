"""Сценарии слоя карты против планок ADR-0169 §7.2 (#4369): записи проездов и поездок → таблица. Без ROS.

    python3 -m rob_box_sim.map_layer_metrics docker/sim/map_layer/laps
    python3 -m rob_box_sim.map_layer_metrics docker/sim/map_layer/trips

Проезды идут по порядку имён файлов. Сценарий — это проезды подряд с одним ``scenario``: в S3 их три, в остальных один.
S2, S3 и S4 сравнивают слой с тем, каким он был в конце предыдущего сценария. S5 — поездки к предметам, у них своя
запись (``map_item_trips``).
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from itertools import groupby
from pathlib import Path
from typing import AbstractSet, Any, Callable, Sequence

from rob_box_core.object_classes import stale_misses_for
from rob_box_nav_common.map_layer_status import CONFIRMED

from rob_box_sim.loc_metrics import percentile, pose_error
from rob_box_sim.map_item_trips import Trip
from rob_box_sim.map_layer_lap import Lap

#: S1: место предмета — до края настоящего, м; какую долю предметов, показанных столько раз, надо найти. Слою нужно
#: 5 попаданий, а детектор пропускает каждое пятое.
PLACE_P95_M = 0.3
FOUND_SHARE = 0.9
SHOWN_FRAMES = 7
#: S4: робот думает, что он не там, где стоит, — ошибка места от этого, м.
WRONG_POSE_M = 0.5
#: S5: от корпуса до края предмета, м (ближе 0,1 сторож близости не даёт развернуться на 0,6 рад/с, а уезжать роботу
#: разворотом); на столько градусов нос может смотреть мимо; слово сторожа локализации.
NEAR_M = (0.1, 0.6)
FACING_DEG = 30.0
SURE = "confident"


@dataclass(frozen=True)
class Row:
    """Что меряли, планка, что вышло и прошло ли."""

    what: str
    bar: str
    got: str
    ok: bool


def first_lap(before: Lap | None, drives: Sequence[Lap]) -> list[Row]:
    """S1: предметы на своих местах, лишних нет, показанные найдены."""
    lap = drives[-1]
    gaps = sorted(gap for name, gap in _owners(lap).values() if name is not None)
    worst = percentile(gaps, 0.95) if gaps else math.inf
    shown = {name for name, frames in lap.shown.items() if frames >= SHOWN_FRAMES}
    found = shown & _found(lap)
    return [
        Row("ошибка места, p95", f"≤ {PLACE_P95_M:g} м", f"{worst:.2f} м", worst <= PLACE_P95_M),
        *_no_extra(lap),
        Row(
            "найдено из показанных",
            f"≥ {FOUND_SHARE:.0%}",
            f"{len(found)} из {len(shown)}",
            bool(shown) and len(found) >= FOUND_SHARE * len(shown),
        ),
    ]


def after_restart(before: Lap | None, drives: Sequence[Lap]) -> list[Row]:
    """S2: после перезапуска стоят те же предметы."""
    was, now = _standing(before), _standing(drives[-1])
    kept = was.keys() & now.keys()
    return [
        Row("те же ``item_id``", "все", f"{len(kept)} из {len(was)}", bool(was) and len(kept) == len(was)),
        *_no_extra(drives[-1]),
    ]


def furniture_changed(before: Lap | None, drives: Sequence[Lap]) -> list[Row]:
    """S3: убранное и сдвинутое на старом месте больше не стоит, сдвинутое найдено на новом, остальное не тронуто."""
    classes, owners, last = before.scene().classes, _owners(before), drives[-1]
    changed = [*last.without, *last.moved]
    rows = []
    for name in changed:
        old = {item_id for item_id, (owner, _) in owners.items() if owner == name}
        limit = stale_misses_for(classes[name])
        gone = _since(drives, lambda lap: not old & _standing(lap).keys()) if old else None
        rows.append(_by_lap(f"``{name}``: на старом месте не стоит", limit, gone))
        if name in last.moved:
            found = _since(drives, lambda lap: name in _found(lap))
            rows.append(_by_lap(f"``{name}``: стоит на новом месте", limit, found))
    untouched = {item_id for item_id, (owner, _) in owners.items() if owner not in (None, *changed)}
    return [*rows, _none("состарено из нетронутых", len(_aged(drives, untouched))), *_no_extra(last)]


def kidnapped(before: Lap | None, drives: Sequence[Lap]) -> list[Row]:
    """S4: робота перенесли. Пока он думает, что стоит на прежнем месте, слой не меняется."""
    lap = drives[-1]
    wrong = {
        sample.t
        for sample in lap.samples
        if sample.estimate is not None and pose_error(sample.truth, sample.estimate)[0] >= WRONG_POSE_M
    }
    told = [item for message in lap.layer for item in message["items"]]
    marks = {(item["item_id"], at) for item in told for at in (item["last_seen"], item["last_missed"]) if at in wrong}
    born = {item["item_id"] for item in told if item["first_seen"] in wrong}
    return [
        Row("кадров с неверной позой", "> 0", str(len(wrong)), bool(wrong)),
        _none("вкладов и промахов по ним", len(marks)),
        _none("новых предметов по ним", len(born)),
        _none("состарено из стоявших", len(_aged(drives, _standing(before).keys()))),
    ]


def arrived(trips: Sequence[Trip]) -> list[tuple[str, Row]]:
    """S5: у каждого предмета робот встал рядом и лицом к нему, знает, где он, и дорогой ничего не задел."""
    near, far = NEAR_M
    bar = f"{near:g}–{far:g} м, лицом (≤ {FACING_DEG:g}°), место знает, ничего не задел"
    rows = []
    for trip in trips:
        place = trip.data.get("localization", "?")
        stands_well = near <= trip.gap_m <= far and trip.off_deg <= FACING_DEG
        got = f"{trip.gap_m:.2f} м, мимо на {trip.off_deg:.0f}°, {place}, теснее всего {trip.clear_m:.2f} м"
        if not trip.success:
            got = f"не доехал («{trip.answer}»): {got}"
        rows.append(Row(trip.said, bar, got, trip.success and stands_well and place == SURE and trip.clear_m > 0.0))
    return [("S5", row) for row in rows]


SCENARIOS: dict[str, Callable[[Lap | None, Sequence[Lap]], list[Row]]] = {
    "S1": first_lap,
    "S2": after_restart,
    "S3": furniture_changed,
    "S4": kidnapped,
}


def evaluate(laps: Sequence[Lap]) -> list[tuple[str, Row]]:
    """Строки всех сценариев в порядке проездов."""
    before: Lap | None = None
    rows: list[tuple[str, Row]] = []
    for scenario, group in groupby(laps, key=lambda lap: lap.scenario):
        drives = list(group)
        rows += [(scenario, row) for row in SCENARIOS[scenario](before, drives)]
        before = drives[-1]
    return rows


def report(rows: Sequence[tuple[str, Row]]) -> str:
    """Таблица Markdown."""
    lines = ["| Сценарий | Что меряли | Планка | Вышло | |", "|---|---|---|---|---|"]
    for scenario, row in rows:
        lines.append(f"| {scenario} | {row.what} | {row.bar} | {row.got} | {'✓' if row.ok else '✗'} |")
    return "\n".join(lines)


def _standing(lap: Lap) -> dict[str, dict[str, Any]]:
    """Предметы, которые к концу проезда слой считает стоящими."""
    return {item_id: item for item_id, item in lap.items().items() if item["state"] == CONFIRMED}


def _owners(lap: Lap) -> dict[str, tuple[str | None, float]]:
    """Чей это предмет на самом деле и сколько до его края, м; ``None`` — ничей."""
    scene = lap.scene()
    return {item_id: scene.owner(item["class_name"], item["x"], item["y"]) for item_id, item in _standing(lap).items()}


def _found(lap: Lap) -> set[str | None]:
    """Настоящие предметы, которые слой нашёл."""
    return {name for name, _ in _owners(lap).values()}


def _no_extra(lap: Lap) -> list[Row]:
    """Ложный предмет — рядом такого нет; двойник — ещё один на том же настоящем."""
    names = [name for name, _ in _owners(lap).values()]
    real = [name for name in names if name is not None]
    return [_none("ложных предметов", len(names) - len(real)), _none("двойников", len(real) - len(set(real)))]


def _aged(drives: Sequence[Lap], item_ids: AbstractSet[str]) -> AbstractSet[str]:
    """Какие предметы слой хоть раз не застал на месте или к концу потерял."""
    told = [item for lap in drives for message in lap.layer for item in message["items"]]
    aged = {item["item_id"] for item in told if item["state"] != CONFIRMED}
    return item_ids & aged | item_ids - drives[-1].items().keys()


def _since(drives: Sequence[Lap], holds: Callable[[Lap], bool]) -> int | None:
    """С какого проезда, считая с 1, это верно и остаётся верным."""
    number = None
    for back, lap in enumerate(reversed(drives)):
        if not holds(lap):
            break
        number = len(drives) - back
    return number


def _none(what: str, count: int) -> Row:
    return Row(what, "0", str(count), count == 0)


def _by_lap(what: str, limit: int, number: int | None) -> Row:
    got = "так и не" if number is None else f"с {number}-го"
    return Row(what, f"не позже {limit}-го проезда", got, number is not None and number <= limit)


def main(argv: Sequence[str]) -> int:
    folder = Path(argv[0])
    trips = folder / "trips.json"
    if trips.exists():
        rows = arrived(Trip.load_all(trips))
    else:
        rows = evaluate([Lap.load(path) for path in sorted(folder.glob("*.json"))])
    print(report(rows))
    return 0 if rows and all(row.ok for _, row in rows) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

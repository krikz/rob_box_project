"""Прогон обхода → файл проезда для ролика канала (#6310): карта, пол, трек, касания, модель робота. Без ROS.

Ролик рисует движок студии (репо ``feed-studio``, команда ``ride``; формат файла описан в его ``feedstudio/ride.py``):
крупный план робота, взлёт над складом, весь обход за секунды. Процент движок считает сам по карте и треку и не рисует,
если тот расходится с записанным здесь — а это число ``COVERAGE_DONE``.

    python3 -m rob_box_sim.coverage_ride docker/sim/coverage/<время> ride.npz
"""

from __future__ import annotations

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from rob_box_sim.coverage_metric import coverage_result, covered_mask, motion_stats
from rob_box_sim.coverage_plan import coverage_space, load_grid_npz
from rob_box_sim.geometry2d import ROBOT_FOOTPRINT

URDF = Path(__file__).resolve().parents[2] / "rob_box_description/test/golden/rob_box_real.urdf"
#: Детали модели мельче в ролике не видны: вершины одного такого кубика сходятся в их среднее.
MESH_CELL_M = 0.006


# ── Модель робота ────────────────────────────────────────────────────────────


def read_stl(path: Path) -> np.ndarray:
    """Треугольники двоичного STL (N, 3, 3) в его единицах."""
    raw = path.read_bytes()
    count = int.from_bytes(raw[80:84], "little")
    if len(raw) != 84 + 50 * count:
        raise ValueError(f"{path}: не двоичный STL")
    return np.frombuffer(raw, np.dtype([("normal", "<f4", 3), ("tri", "<f4", (3, 3)), ("tail", "<u2")]), count, 84)[
        "tri"
    ]


def cylinder(radius: float, length: float, sides: int = 24) -> np.ndarray:
    """Цилиндр URDF (ось Z, центр в нуле): бок и две крышки."""
    turn = np.linspace(0.0, 2 * np.pi, sides + 1)
    low = np.stack([radius * np.cos(turn), radius * np.sin(turn), np.full(sides + 1, -length / 2)], axis=1)
    high, axis = low + (0, 0, length), np.zeros((sides, 3))
    a, b, c, d = low[:-1], low[1:], high[1:], high[:-1]
    faces = ((a, b, c), (a, c, d), (axis + (0, 0, length / 2), d, c), (axis - (0, 0, length / 2), b, a))
    return np.concatenate([np.stack(trio, axis=1) for trio in faces])


def coarse(tris: np.ndarray, cell: float) -> np.ndarray:
    """Вершины одного кубика ``cell`` сходятся в их среднее; схлопнувшиеся и повторные треугольники выброшены."""
    points = tris.reshape(-1, 3)
    knot = np.unique(np.round(points / cell).astype(np.int64), axis=0, return_inverse=True)[1].reshape(-1)
    middle = np.stack([np.bincount(knot, points[:, i]) for i in range(3)], axis=1) / np.bincount(knot)[:, None]
    trio = np.sort(knot.reshape(-1, 3), axis=1)
    alive = np.flatnonzero((trio[:, 0] != trio[:, 1]) & (trio[:, 1] != trio[:, 2]))
    keep = alive[np.sort(np.unique(trio[alive], axis=0, return_index=True)[1])]
    return middle[knot.reshape(-1, 3)[keep]]


def _placed(tris: np.ndarray, element: ET.Element) -> np.ndarray:
    """Треугольники из системы ``element`` (visual, joint) — в систему родителя, по его ``<origin>``."""
    origin = element.find("origin")
    if origin is None:
        return tris
    (cr, cp, cy), (sr, sp, sy) = (
        f(np.array(origin.get("rpy", "0 0 0").split(), dtype=float)) for f in (np.cos, np.sin)
    )
    turn = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    return tris @ turn.T + np.array(origin.get("xyz", "0 0 0").split(), dtype=float)


def robot_mesh(urdf: Path, cell: float = MESH_CELL_M) -> tuple[np.ndarray, np.ndarray]:
    """Модель робота в ``base_footprint``: треугольники (N, 3, 3), м, и цвета (N, 3), 0…255. Меши STL и цилиндры."""
    root = ET.parse(urdf).getroot()
    joints = {joint.find("child").get("link"): joint for joint in root.findall("joint")}
    parts, colors = [], []
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            mesh, tube = visual.find("geometry/mesh"), visual.find("geometry/cylinder")
            if mesh is not None:
                package, inside = mesh.get("filename").removeprefix("package://").split("/", 1)
                home = next(folder for folder in urdf.resolve().parents if folder.name == package)
                tris = read_stl(home / inside) * np.array(mesh.get("scale", "1 1 1").split(), dtype=float)
            elif tube is not None:
                tris = cylinder(float(tube.get("radius")), float(tube.get("length")))
            else:
                continue
            tris, name = _placed(tris, visual), link.get("name")
            while name in joints:
                tris, name = _placed(tris, joints[name]), joints[name].find("parent").get("link")
            parts.append(coarse(tris, cell))
            rgba = visual.find("material/color").get("rgba").split()
            colors.append(np.tile([round(255 * float(value)) for value in rgba[:3]], (len(parts[-1]), 1)))
    return np.concatenate(parts), np.concatenate(colors)


# ── Прогон ───────────────────────────────────────────────────────────────────


def ride_fields(run: Path, title: str) -> tuple[dict[str, np.ndarray], dict]:
    """Каталог прогона → (поля файла проезда, ``meta``). Числа — от ``coverage_metric``, как в ``COVERAGE_DONE``."""
    grid = load_grid_npz(run / "coverage" / "plan_map.npz")
    track = [tuple(point) for point in json.loads((run / "coverage" / "track.json").read_text(encoding="utf-8"))]
    if len(track) < 2:
        raise ValueError(f"в {run} нет проезда: точек трека {len(track)}")
    space = coverage_space(grid, track[0][1:3])
    result = coverage_result(space, covered_mask(space, track))
    clearance = run / "clearance.json"
    contacts = json.loads(clearance.read_text(encoding="utf-8"))["contacts"] if clearance.exists() else []
    known = np.asarray(grid.data).reshape(grid.height, grid.width) >= 0
    rows, cols = np.nonzero(space.free)
    width, height = (int(round((np.ptp(cells) + 1) * space.resolution)) for cells in (cols, rows))
    fp = ROBOT_FOOTPRINT
    fields = {
        "grid": np.where(known, np.where(space.free, 0, 1), -1).astype(np.int8),
        "floor": space.coverable,
        "cell_m": np.float64(space.resolution),
        "origin": np.array([space.origin_x, space.origin_y]),
        "track": np.array(track, dtype=float),
        "hull": np.array([fp.x_min, fp.x_max, fp.y_min, fp.y_max]),
        "marks": np.array([(c["sim"], *c["at"]) for c in contacts], dtype=float).reshape(-1, 3),
    }
    meta = {
        "title": title,
        "place": f"{max(width, height)} × {min(width, height)} м, едет сам",
        "simulated": True,
        "percent": result.pct,
        "meters": round(motion_stats(track).moved_m, 1),
        "marks": {
            "forms": ["касание", "касания", "касаний"],
            "note": "низкие ящики лидар не видит" if contacts and all(c["blind"] for c in contacts) else "",
        },
    }
    return fields, meta


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Каталог прогона обхода → ride.npz для ролика студии (feed-studio, ride)")
    ap.add_argument("run", type=Path, help="каталог прогона: coverage/{plan_map.npz,track.json}, clearance.json")
    ap.add_argument("out", type=Path, help="ride.npz")
    ap.add_argument("--title", default="Обход склада", help="заголовок в кадре")
    ap.add_argument("--urdf", type=Path, default=URDF, help="модель робота для крупного плана")
    args = ap.parse_args(argv)
    fields, meta = ride_fields(args.run, args.title)
    tris, rgb = robot_mesh(args.urdf)
    fields.update(mesh_tris=tris.astype(np.float32), mesh_rgb=rgb.astype(np.uint8))
    np.savez_compressed(args.out, meta=json.dumps(meta, ensure_ascii=False), **fields)
    touched = len(fields["marks"])
    print(f"{args.out} {meta['percent']} % {meta['meters']} м касаний {touched} граней {len(tris)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

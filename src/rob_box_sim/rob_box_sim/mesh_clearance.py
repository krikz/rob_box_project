"""Зазор корпуса до предметов мира по мешам его модели (#4560): насколько близко к ним прошёл робот. Без ROS.

У склада Depot в прогоне collision отключён (``scripts/hil/video/trim_depot.py``): касания физика не покажет, а
стоп защиты бывает только от того, что увидел лидар. Поэтому считаем по геометрии. Меши режутся слоем высот корпуса
(``ROBOT_BODY_BOTTOM_Z`` … ``ROBOT_BODY_TOP_Z``), слой ложится на план клетками ``CELL_M``, и для каждой истинной
позы (строки ``TRACK``) берётся расстояние от прямоугольника корпуса до ближайшей занятой клетки; клетка внутри
корпуса — минус глубина. Точность — клетка, 1 см.

Отдельно — чего лидар не видит (``blind``): клетки слоя, рядом с которыми (``NEAR_M``) в плоскости лидара
(``SIM_LIDAR_Z``) пусто. Обход 22.12: поддон высотой 0.20 м шире ящика на нём, и корпус дважды заехал на его углы
на 9–10 см без единого стопа защиты.

    python3 -m rob_box_sim.mesh_clearance <папка модели> coverage.log --pose 10.5 0 0 [--out clearance.json]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from itertools import groupby
from pathlib import Path
from typing import Sequence

import numpy as np
from PIL import Image, ImageDraw
from rob_box_sim.coverage_metric import TrackPoint, densify, parse_track_log
from rob_box_sim.coverage_plan import circumscribed_radius, clear_disc
from rob_box_sim.geometry2d import ROBOT_BODY_BOTTOM_Z, ROBOT_BODY_TOP_Z, ROBOT_FOOTPRINT, SIM_LIDAR_Z
from rob_box_sim.nav_metrics import CONTACT_M

CELL_M = 0.01
#: Дальше этого от корпуса предметы не ищем: зазор не меряем, а не считаем бесконечным.
REACH_M = 1.0
#: Столько поз трека подряд считаем по одной вырезке клеток вокруг них.
WINDOW_POSES = 200
#: Есть что-то в плоскости лидара не дальше этого — предмет для Nav2 существует: его накрывает раздутие costmap.
NEAR_M = 0.10

_DAE = "{http://www.collada.org/2005/11/COLLADASchema}"


# ── Меши модели ──────────────────────────────────────────────────────────────


def _expect(ok: bool, path: Path, what: str) -> None:
    """Чего читатель не умеет — ошибка: молча пропущенный поворот или меш дал бы красивый неверный зазор."""
    if not ok:
        raise ValueError(f"{path}: {what} — не поддержано")


def _only(element: ET.Element, known: set[str], path: Path) -> None:
    extra = sorted({child.tag.removeprefix(_DAE) for child in element} - known)
    _expect(not extra, path, f"<{'>, <'.join(extra)}> в <{element.tag.removeprefix(_DAE)}>")


def _triangles(mesh: ET.Element, path: Path) -> np.ndarray:
    """Треугольники меша (N, 3, 3) в его единицах."""
    _only(mesh, {"source", "vertices", "triangles"}, path)
    position = mesh.find(f"{_DAE}vertices/{_DAE}input[@semantic='POSITION']").get("source")
    source = mesh.find(f"{_DAE}source[@id='{position.removeprefix('#')}']")
    stride = source.find(f"{_DAE}technique_common/{_DAE}accessor").get("stride")
    _expect(stride == "3", path, f"stride={stride} у координат")
    points = np.array(source.find(f"{_DAE}float_array").text.split(), dtype=float).reshape(-1, 3)
    out = []
    for block in mesh.iter(f"{_DAE}triangles"):
        inputs = {i.get("semantic"): int(i.get("offset")) for i in block.iter(f"{_DAE}input")}
        index = np.array(block.find(f"{_DAE}p").text.split(), dtype=np.int64)
        out.append(points[index.reshape(-1, max(inputs.values()) + 1)[:, inputs["VERTEX"]]].reshape(-1, 3, 3))
    return np.concatenate(out)


def load_collada(path: Path) -> dict[str, np.ndarray]:
    """Узлы сцены Collada: имя → треугольники (N, 3, 3) в метрах, Z вверх."""
    root = ET.parse(path).getroot()
    up = root.findtext(f"{_DAE}asset/{_DAE}up_axis")
    _expect(up == "Z_UP", path, f"up_axis={up}")
    unit = float(root.find(f"{_DAE}asset/{_DAE}unit").get("meter"))
    meshes = {f"#{g.get('id')}": g.find(f"{_DAE}mesh") for g in root.iter(f"{_DAE}geometry")}
    out = {}
    for node in root.iter(f"{_DAE}node"):
        _only(node, {"matrix", "instance_geometry", "extra"}, path)
        _expect(node.get("name") not in out, path, f"второй узел {node.get('name')}")
        m = np.array(node.findtext(f"{_DAE}matrix").split(), dtype=float).reshape(4, 4)
        tris = _triangles(meshes[node.find(f"{_DAE}instance_geometry").get("url")], path)
        out[node.get("name")] = (tris @ m[:3, :3].T + m[:3, 3]) * unit
    return out


def load_model(folder: Path) -> dict[str, np.ndarray]:
    """Части модели SDF (visual): имя submesh, без него — visual, → треугольники в системе модели, м."""
    path = folder / "model.sdf"
    root = ET.parse(path).getroot()
    _expect(root.find(".//pose") is None, path, "<pose> внутри модели")
    files, out = {}, {}
    for visual in root.iter("visual"):
        mesh = visual.find("geometry/mesh")
        _expect(mesh is not None, path, f"visual {visual.get('name')} без <mesh>")
        _expect(mesh.findtext("submesh/center", "false") == "false", path, "<center>true</center>")
        uri = mesh.findtext("uri")
        nodes = files[uri] = files.get(uri) or load_collada(folder / uri)
        part = mesh.findtext("submesh/name")
        tris = nodes[part] if part else np.concatenate(list(nodes.values()))
        out[part or visual.get("name")] = tris * np.array(mesh.findtext("scale", "1 1 1").split(), dtype=float)
    return out


# ── План слоя высот корпуса ──────────────────────────────────────────────────


@dataclass(frozen=True)
class Layer:
    """Занятые клетки плана на высоте корпуса: ``x``, ``y`` в мире и ``group`` по возрастанию.

    Группа — часть и видимость: ``2 * номер в names + лидар рядом пуст``.
    """

    names: tuple[str, ...]
    x: np.ndarray
    y: np.ndarray
    group: np.ndarray


def _clip(polygon: list, z: float, side: int) -> list:
    """Часть многоугольника выше (``side`` = 1) или ниже (−1) плоскости ``z``, Сазерленд — Ходжман."""
    out = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        da, db = side * (a[2] - z), side * (b[2] - z)
        if da >= 0:
            out.append(a)
        if (da >= 0) != (db >= 0):
            out.append([p + da / (da - db) * (q - p) for p, q in zip(a, b)])
    return out


def _slab(size: tuple[int, int], tris: np.ndarray, z0: float, z1: float) -> np.ndarray:
    """Клетки плана под той частью треугольников, что лежит между высотами ``z0`` и ``z1``."""
    image = Image.new("L", size)
    pen, z = ImageDraw.Draw(image), tris[:, :, 2]
    for tri in tris[(z.max(axis=1) >= z0) & (z.min(axis=1) <= z1)].tolist():
        polygon = _clip(_clip(tri, z0, 1), z1, -1)
        if polygon:
            cells = [(math.floor(x / CELL_M), math.floor(y / CELL_M)) for x, y, _ in polygon]
            pen.polygon(cells, fill=1, outline=1)
    return np.asarray(image) > 0


def body_layer(parts: dict[str, np.ndarray], pose: Sequence[float], track: Sequence[TrackPoint]) -> Layer:
    """План предметов на высоте корпуса вокруг трека; ``pose`` — поза модели в мире (x, y, yaw рад)."""
    margin = REACH_M + circumscribed_radius(ROBOT_FOOTPRINT)
    xy = np.array(track, dtype=float)[:, 1:3]
    (x0, y0), (x1, y1) = xy.min(axis=0) - margin, xy.max(axis=0) + margin
    size = (math.ceil((x1 - x0) / CELL_M), math.ceil((y1 - y0) / CELL_M))
    c, s = math.cos(pose[2]), math.sin(pose[2])
    turn = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    world = [tris @ turn + (pose[0] - x0, pose[1] - y0, 0.0) for tris in parts.values()]
    part, i, j = np.nonzero([_slab(size, tris, ROBOT_BODY_BOTTOM_Z, ROBOT_BODY_TOP_Z) for tris in world])
    seen = _slab(size, np.concatenate(world), SIM_LIDAR_Z - CELL_M, SIM_LIDAR_Z + CELL_M)
    group = 2 * part + clear_disc(~seen, NEAR_M, CELL_M)[i, j]
    order = np.argsort(group, kind="stable")
    x, y = x0 + (j + 0.5) * CELL_M, y0 + (i + 0.5) * CELL_M
    return Layer(tuple(parts), x[order], y[order], group[order])


# ── Зазор вдоль трека ────────────────────────────────────────────────────────


def _to_body(layer: Layer, pose: TrackPoint) -> np.ndarray:
    """Расстояние от корпуса в позе ``pose`` до каждой клетки слоя, м; внутри корпуса — минус глубина."""
    _, x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy, fp = layer.x - x, layer.y - y, ROBOT_FOOTPRINT
    u, v = c * dx + s * dy, c * dy - s * dx
    ex, ey = np.maximum(fp.x_min - u, u - fp.x_max), np.maximum(fp.y_min - v, v - fp.y_max)
    return np.where((ex < 0) & (ey < 0), np.maximum(ex, ey), np.hypot(np.maximum(ex, 0), np.maximum(ey, 0)))


def _near(layer: Layer, poses: Sequence[TrackPoint]) -> Layer:
    """Клетки слоя не дальше ``REACH_M`` от корпуса хотя бы в одной из поз (с запасом: прямоугольник вокруг поз)."""
    margin = REACH_M + circumscribed_radius(ROBOT_FOOTPRINT)
    xy = np.array(poses, dtype=float)[:, 1:3]
    (x0, y0), (x1, y1) = xy.min(axis=0) - margin, xy.max(axis=0) + margin
    keep = (layer.x >= x0) & (layer.x <= x1) & (layer.y >= y0) & (layer.y <= y1)
    return Layer(layer.names, layer.x[keep], layer.y[keep], layer.group[keep])


def gaps(layer: Layer, track: Sequence[TrackPoint]) -> np.ndarray:
    """[поза, группа] → наименьший зазор, м; рядом такой группы нет — ``inf``."""
    out = np.full((len(track), 2 * len(layer.names)), math.inf)
    # Соседние позы трека стоят рядом: на окно поз хватает клеток вокруг него, а не всего склада.
    for start in range(0, len(track), WINDOW_POSES):
        window = track[start : start + WINDOW_POSES]
        near = _near(layer, window)
        present, first = np.unique(near.group, return_index=True)
        if present.size:
            rows = [np.minimum.reduceat(_to_body(near, pose), first) for pose in window]
            out[start : start + WINDOW_POSES, present] = rows
    out[out > REACH_M] = math.inf
    return out


def _spot(layer: Layer, pose: TrackPoint, blind_only: bool = False) -> dict:
    """Ближайшая к корпусу клетка в одной позе: зазор, часть, видит ли её лидар, где она и где робот."""
    gap = _to_body(layer, pose)
    k = int(np.argmin(np.where(layer.group % 2, gap, math.inf) if blind_only else gap))
    return {
        "sim": round(pose[0], 1),
        "gap_m": round(float(gap[k]), 3),
        "part": layer.names[layer.group[k] // 2],
        "blind": bool(layer.group[k] % 2),
        "at": [round(float(layer.x[k]), 2), round(float(layer.y[k]), 2)],
        "robot": [round(pose[1], 2), round(pose[2], 2), round(math.degrees(pose[3]))],
    }


def report(layer: Layer, track: Sequence[TrackPoint]) -> dict:
    """Самое тесное место вообще и среди невидимого лидару, минимум по частям, касания (зазор < ``CONTACT_M``)."""
    table = gaps(layer, track)
    nearest, blind = table.min(axis=1), table[:, 1::2].min(axis=1)
    by_part = np.minimum(table[:, ::2], table[:, 1::2]).min(axis=0)
    contacts = []
    for touching, steps in groupby(range(len(track)), key=lambda k: nearest[k] < CONTACT_M):
        if touching:
            run = list(steps)
            deepest = _spot(layer, track[min(run, key=nearest.__getitem__)])
            t0, t1 = track[run[0]][0], track[run[-1]][0]
            contacts.append({"from_sim": round(t0, 1), "dur_s": round(t1 - t0, 1), **deepest})
    return {
        "poses": len(track),
        "closest": _spot(layer, track[int(nearest.argmin())]) if np.isfinite(nearest).any() else None,
        "closest_blind": _spot(layer, track[int(blind.argmin())], True) if np.isfinite(blind).any() else None,
        "parts": {name: round(float(d), 3) for name, d in zip(layer.names, by_part) if math.isfinite(d)},
        "contacts": contacts,
    }


def summary(rep: dict) -> str:
    """Строка лога: самое тесное место, самое тесное из невидимых лидару и касания."""

    def near(prefix: str, spot: dict | None) -> str:
        if spot is None:
            return f"{prefix}min_m=>{REACH_M}"
        x, y = spot["at"]
        fields = (f"min_m={spot['gap_m']:.3f}", f"part={spot['part']}", f"at={x:.2f},{y:.2f}", f"sim={spot['sim']}")
        return " ".join(prefix + field for field in fields)

    contacts = rep["contacts"]
    return (
        f"CLEARANCE {near('', rep['closest'])} {near('blind_', rep['closest_blind'])} "
        f"contacts={len(contacts)} contact_s={sum(c['dur_s'] for c in contacts):.1f} poses={rep['poses']}"
    )


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Зазор корпуса до предметов мира: меши модели Gazebo + лог с TRACK")
    ap.add_argument("model", type=Path, help="папка модели: model.sdf и меши")
    ap.add_argument("log", type=Path, help="coverage.log или route.log")
    ap.add_argument(
        "--pose",
        type=float,
        nargs=3,
        default=(0.0, 0.0, 0.0),
        metavar=("X", "Y", "YAW"),
        help="поза модели в мире, м и рад (у Depot — DEPOT_POSE)",
    )
    ap.add_argument("--out", type=Path, default=None, help="подробности: места, части, касания (json)")
    args = ap.parse_args(argv)
    track = densify(parse_track_log(args.log.read_text(encoding="utf-8", errors="replace").splitlines()))
    if not track:
        print(f"нет строк TRACK в {args.log}", file=sys.stderr)
        return 2
    rep = report(body_layer(load_model(args.model), args.pose, track), track)
    if args.out:
        args.out.write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
    print(summary(rep))
    return 0


if __name__ == "__main__":
    sys.exit(main())

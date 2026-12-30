"""Раскладка деталей из cut/ на листах из buy.md: влезает ли всё, с какими зазорами. Рисует nest.png.

    python nest.py        # нужны matplotlib и shapely

Контуры берёт из самих чертежей. Деталь выросла, легла на соседнюю или вышла за край листа — остановится и скажет, какая.
"""
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import polygonize, unary_union

HERE = Path(__file__).resolve().parent
GAP = 4.5  # мм между деталями: под фрезу 3 или 4

# Чертёж, левый нижний угол на листе, поворот. «04» здесь половинками: проставка 12 мм — это две пластины по 6.
SHEETS = [
    ("Фанера 6 мм, 800×600", 800, 600, [("02", 10, 8, 0), ("06", 10, 156, 0), ("01", 10, 360, 0)]),
    ("Сталь 6 мм, 200×200", 200, 200, [
        ("03", 5, 5, 0), ("03", 62, 5, 0), ("05", 120, 5, 0), ("05", 150, 5, 0),
        ("04", 120, 62, 0), ("04", 158, 62, 0), ("04", 120, 92, 0), ("04", 158, 92, 0),
    ]),
    ("Алюминий 3 мм, 300×300", 300, 300, [("07", 8, 8, 0), ("08", 220, 8, 0), ("09", 8, 165, 0), ("09", 60, 165, 0)]),
    ("Алюминий 2 мм, 300×200", 300, 200, [
        ("крышка отсека", 5, 5, 0), ("15", 190, 5, 0), ("10", 5, 137, 0), ("10", 5, 165, 0),
        ("16", 245, 5, 0), ("16", 245, 41, 0), ("16", 245, 77, 0), ("16", 245, 113, 0),
    ]),
    ("Алюминий 4 мм, 150×100", 150, 100, [("11", 20, 25, 0)]),
]
PLAIN = {"крышка отсека": box(0, 0, 176, 124)}  # прямоугольник, чертежа нет


def entities(path):
    """Линии, дуги и окружности слоя CUT."""
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    pairs = [(int(lines[row]), lines[row + 1].strip()) for row in range(0, len(lines) - 1, 2)]
    start = next(row for row, pair in enumerate(pairs) if pair == (2, "ENTITIES"))
    current = None
    for code, value in pairs[start + 1:]:
        if code == 0:
            if current and current["layer"] == "CUT":
                yield current
            if value == "ENDSEC":
                return
            current = {"kind": value, "layer": ""}
        elif code == 8:
            current["layer"] = value
        elif code in (10, 20, 11, 21, 40, 50, 51):
            current.setdefault(code, float(value))


def part(name):
    """Наружный контур и вырезы, левый нижний угол в нуле."""
    if name in PLAIN:
        return PLAIN[name], []
    path = next((HERE / "cut").glob(f"{name}-*.dxf"))
    segments, holes = [], []
    for item in entities(path):
        if item["kind"] == "CIRCLE":
            holes.append(Point(item[10], item[20]).buffer(item[40], 48))
        elif item["kind"] == "LINE":
            segments.append([(item[10], item[20]), (item[11], item[21])])
        elif item["kind"] == "ARC":
            sweep = (item[51] - item[50]) % 360 or 360
            steps = max(6, int(sweep / 4))
            turns = [math.radians(item[50] + sweep * step / steps) for step in range(steps + 1)]
            segments.append([(item[10] + item[40] * math.cos(turn), item[20] + item[40] * math.sin(turn)) for turn in turns])
    chains = [LineString([(round(x, 3), round(y, 3)) for x, y in points]) for points in segments]
    loops = [Polygon(loop.exterior) for loop in polygonize(unary_union(chains))]
    outline = max(loops, key=lambda loop: loop.area)
    holes += [loop for loop in loops if loop is not outline and outline.contains(loop.representative_point())]
    left, low, _, _ = outline.bounds
    return affinity.translate(outline, -left, -low), [affinity.translate(hole, -left, -low) for hole in holes]


def place(name, x, y, turn):
    outline, holes = part(name)
    shapes = [affinity.rotate(shape, turn, origin=(0, 0)) for shape in (outline, *holes)]
    left, low, _, _ = shapes[0].bounds
    return name, [affinity.translate(shape, x - left, y - low) for shape in shapes]


def check(title, width, height, placed):
    sheet = box(0, 0, width, height)
    for number, (name, shapes) in enumerate(placed):
        if not sheet.contains(shapes[0]):
            raise SystemExit(f"{title}: {name} выходит за край листа")
        for other, others in placed[number + 1:]:
            gap = shapes[0].distance(others[0])
            if gap < GAP:
                raise SystemExit(f"{title}: между {name} и {other} всего {gap:.1f} мм")


def main():
    figure, axes = plt.subplots(1, len(SHEETS), figsize=(15, 5.4), gridspec_kw={"width_ratios": [sheet[1] for sheet in SHEETS]})
    for axis, (title, width, height, items) in zip(axes, SHEETS):
        placed = [place(*item) for item in items]
        check(title, width, height, placed)
        axis.add_patch(plt.Rectangle((0, 0), width, height, facecolor="#f3ead8", edgecolor="#8a7a5c", linewidth=1.2))
        for name, (outline, *holes) in placed:
            axis.fill(*outline.exterior.xy, facecolor="#9db8d2", edgecolor="#1f3a5f", linewidth=0.9)
            for hole in holes:
                axis.fill(*hole.exterior.xy, facecolor="#f3ead8", edgecolor="#1f3a5f", linewidth=0.5)
            spot = outline.representative_point()
            axis.text(spot.x, spot.y, name.replace(" ", "\n"), ha="center", va="center", fontsize=9, color="#0c1c30")
        axis.set_title(title.replace(", ", "\n"), fontsize=10)
        axis.set_xlim(-6, width + 6)
        axis.set_ylim(-6, height + 6)
        axis.set_aspect("equal")
        axis.set_anchor("S")
        axis.axis("off")
        print(f"{title}: {len(placed)} шт., влезло")
    figure.tight_layout()
    figure.savefig(HERE / "nest.png", dpi=100)


if __name__ == "__main__":
    main()

"""Раскладка деталей из cut/ на листах из buy.md: влезает ли всё, с какими зазорами. Рисует nest.png и пишет nest/*.dxf.

    python nest.py        # нужны matplotlib и shapely

Контуры берёт из самих чертежей. Деталь выросла, легла на соседнюю или вышла за край листа — остановится и скажет, какая.
В nest/ — те же листы целиком, 1:1, со всеми слоями: открыл в CAM и режь. Слой SAW — где распилить лист на заготовки
под станок, у него ход около 450×620.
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
SAW_GAP = 1.5  # мм от линии пилы до детали

# Лист: файл в nest/ или None, ширина, высота, детали, распилы. Деталь: чертёж, левый нижний угол на листе, поворот.
# «04» здесь половинками: проставка 12 мм — это две пластины по 6.
ROWS = [
    [
        ("Фанера 6 мм, 800×600", "plywood-1", 800, 600, [
            ("17", 5, 5, 0), ("18", 5, 202, 0), ("01", 5, 402, 0), ("19", 500, 5, 90),
        ], [((496.5, 0), (496.5, 600)), ((0, 398), (496.5, 398))]),
        ("Фанера 6 мм, 1100×600", "plywood-2", 1100, 600, [
            ("02", 5, 5, 0), ("23", 18, 150, 0), ("22", 253, 215, 0), ("21", 253, 350, 90), ("20", 6, 285, 0), ("06", 540, 150, 0),
        ], [((0, 146), (1100, 146)), ((535, 146), (535, 600))]),
        ("Лазер: алюминий 2 мм, 1000×600", None, 1000, 600, [("27", 11, 0, 90)], []),
    ],
    [
        ("Лазер: сталь 1,5 мм, 500×400", None, 500, 400, [("24", 16, 7, 90)], []),
        ("Алюминий 3 мм, 300×300", "aluminium-3mm", 300, 300, [("07", 8, 8, 0), ("08", 220, 8, 0), ("09", 8, 165, 0), ("09", 60, 165, 0)], []),
        ("Алюминий 2 мм, 300×200", "aluminium-2mm", 300, 200, [
            ("25", 5, 5, 90), ("15", 190, 5, 0), ("10", 5, 137, 0), ("10", 5, 165, 0),
            ("16", 245, 5, 0), ("16", 245, 41, 0), ("16", 245, 77, 0), ("16", 245, 113, 0),
        ], []),
        ("Алюминий 4 мм, 150×100", None, 150, 100, [("11", 20, 25, 0)], []),
        ("Лазер: сталь 6 мм, 200×200", None, 200, 200, [
            ("03", 5, 5, 0), ("03", 62, 5, 0), ("05", 120, 5, 0), ("05", 150, 5, 0),
            ("04", 120, 62, 0), ("04", 158, 62, 0), ("04", 120, 92, 0), ("04", 158, 92, 0),
        ], []),
        ("Текстолит 20 мм, 200×100", "textolite", 200, 100, [("31", 5, 5, 0), ("31", 5, 53, 0), ("31", 80, 5, 0)], []),
    ],
]


def entities(path):
    """Линии, дуги и окружности чертежа, со слоями."""
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    pairs = [(int(lines[row]), lines[row + 1].strip()) for row in range(0, len(lines) - 1, 2)]
    start = next(row for row, pair in enumerate(pairs) if pair == (2, "ENTITIES"))
    current = None
    for code, value in pairs[start + 1:]:
        if code == 0:
            if current:
                yield current
            if value == "ENDSEC":
                return
            current = {"kind": value, "layer": ""}
        elif code == 8:
            current["layer"] = value
        elif code in (10, 20, 11, 21, 40, 50, 51):
            current.setdefault(code, float(value))


def source(name):
    return next((HERE / "cut").glob(f"{name}-*.dxf"))


def part(name):
    """Наружный контур и вырезы, как в чертеже."""
    segments, holes = [], []
    for item in entities(source(name)):
        if item["layer"] != "CUT":
            continue
        if item["kind"] == "CIRCLE":
            holes.append(Point(item[10], item[20]).buffer(item[40], 48))
        elif item["kind"] == "LINE":
            segments.append([(item[10], item[20]), (item[11], item[21])])
        elif item["kind"] == "ARC":
            sweep = (item[51] - item[50]) % 360 or 360
            steps = max(6, int(sweep / 4))
            turns = [math.radians(item[50] + sweep * step / steps) for step in range(steps + 1)]
            segments.append([(item[10] + item[40] * math.cos(turn), item[20] + item[40] * math.sin(turn)) for turn in turns])
    knots = []

    def knot(point):
        """Концы соседних кромок расходятся на микрон, округление попадает между ними: сводим к одной точке."""
        near = next((other for other in knots if math.dist(other, point) < 0.01), None)
        if near is None:
            knots.append(point)
        return near or point

    chains = [LineString([knot(points[0]), *points[1:-1], knot(points[-1])]) for points in segments]
    loops = [Polygon(loop.exterior) for loop in polygonize(unary_union(chains))]
    outline = max(loops, key=lambda loop: loop.area)
    holes += [loop for loop in loops if loop is not outline and outline.contains(loop.representative_point())]
    return outline, holes


def place(name, x, y, turn):
    """Деталь на своём месте: имя, контур с вырезами и как её туда перенести."""
    outline, holes = part(name)
    shapes = [affinity.rotate(shape, turn, origin=(0, 0)) for shape in (outline, *holes)]
    left, low, _, _ = shapes[0].bounds
    shift = (x - left, y - low)
    return name, [affinity.translate(shape, *shift) for shape in shapes], (turn, shift)


def check(title, width, height, placed, saws):
    sheet = box(0, 0, width, height).buffer(0.01)
    for number, (name, shapes, _) in enumerate(placed):
        if not sheet.contains(shapes[0]):
            raise SystemExit(f"{title}: {name} выходит за край листа")
        for other, others, _ in placed[number + 1:]:
            gap = shapes[0].distance(others[0])
            if gap < GAP:
                raise SystemExit(f"{title}: между {name} и {other} всего {gap:.1f} мм")
        for saw in saws:
            if LineString(saw).distance(shapes[0]) < SAW_GAP:
                raise SystemExit(f"{title}: пила заденет {name}")


def write_sheet(path, width, height, placed, saws):
    """Весь лист одним чертежом: контур листа, распилы и детали со своими слоями."""
    lines = ["0", "SECTION", "2", "ENTITIES"]

    def add(kind, layer, pairs):
        lines.extend(["0", kind, "8", layer])
        for code, value in pairs:
            lines.extend([str(code), f"{value:.4f}"])

    corners = [(0, 0), (width, 0), (width, height), (0, height)]
    for layer, pieces in (("SHEET", list(zip(corners, corners[1:] + corners[:1]))), ("SAW", saws)):
        for (x0, y0), (x1, y1) in pieces:
            add("LINE", layer, [(10, x0), (20, y0), (11, x1), (21, y1)])
    for name, _, (turn, (dx, dy)) in placed:
        cos, sin = round(math.cos(math.radians(turn)), 9), round(math.sin(math.radians(turn)), 9)

        def moved(x, y):
            return x * cos - y * sin + dx, x * sin + y * cos + dy

        for item in entities(source(name)):
            pairs = list(zip((10, 20), moved(item[10], item[20])))
            if item["kind"] == "LINE":
                pairs += list(zip((11, 21), moved(item[11], item[21])))
            else:
                pairs.append((40, item[40]))
            if item["kind"] == "ARC":
                pairs += [(50, (item[50] + turn) % 360), (51, (item[51] + turn) % 360)]
            add(item["kind"], item["layer"], pairs)
    lines += ["0", "ENDSEC", "0", "EOF"]
    path.parent.mkdir(exist_ok=True)
    path.write_bytes(("\r\n".join(lines) + "\r\n").encode("ascii"))


def draw(axis, title, width, height, placed, saws):
    axis.add_patch(plt.Rectangle((0, 0), width, height, facecolor="#f3ead8", edgecolor="#8a7a5c", linewidth=1.2))
    for name, (outline, *holes), _ in placed:
        axis.fill(*outline.exterior.xy, facecolor="#9db8d2", edgecolor="#1f3a5f", linewidth=0.9)
        for hole in holes:
            axis.fill(*hole.exterior.xy, facecolor="#f3ead8", edgecolor="#1f3a5f", linewidth=0.5)
        solid = outline.difference(unary_union(holes)) if holes else outline
        spot = solid.representative_point()
        axis.text(spot.x, spot.y, name, ha="center", va="center", fontsize=10, color="#0c1c30")
    for (x0, y0), (x1, y1) in saws:
        axis.plot([x0, x1], [y0, y1], color="#c41e26", linewidth=1.1, linestyle=(0, (6, 4)))
    axis.set_title(title.replace(", ", "\n"), fontsize=10)
    axis.set_xlim(-6, width + 6)
    axis.set_ylim(-6, height + 6)
    axis.set_aspect("equal")
    axis.set_anchor("S")
    axis.axis("off")


def main():
    figure = plt.figure(figsize=(16, 9.4))
    grid = figure.add_gridspec(len(ROWS), 1, height_ratios=[600, 400], hspace=0.16)
    for row, sheets in zip(grid, ROWS):
        cells = row.subgridspec(1, len(sheets), width_ratios=[sheet[2] for sheet in sheets], wspace=0.04)
        for cell, (title, file, width, height, items, saws) in zip(cells, sheets):
            placed = [place(*item) for item in items]
            check(title, width, height, placed, saws)
            draw(figure.add_subplot(cell), title, width, height, placed, saws)
            if file:
                write_sheet(HERE / "nest" / f"{file}.dxf", width, height, placed, saws)
            print(f"{title}: {len(placed)} шт., влезло")
    figure.savefig(HERE / "nest.png", dpi=100, bbox_inches="tight")


if __name__ == "__main__":
    main()

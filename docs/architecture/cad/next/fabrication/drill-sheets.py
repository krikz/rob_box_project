"""Print where to drill the old parts of the robot: drill-sheets.pdf from drill/*.dxf.

Run it from anywhere after next-dxf.FCMacro: python drill-sheets.py. Needs matplotlib.
A hole without a purpose in PURPOSES stops the script: the model has moved on, say here what the hole is for.
"""

import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

HERE = Path(__file__).resolve().parent
PAGE = (297.0, 210.0)
INK, GREY, RED, BLUE = "#161A22", "#7A828E", "#C41E26", "#1654BE"
ROW = 0.036
NEAR = 12.0  # a hole that moved less than this is still the same hole
HINT = "Красным — сверлить, серое уже есть. Размеры до центра, от самых крайних точек детали. Право и лево — по ходу робота."

EDGES = {
    "переднего": "передний край",
    "заднего": "задний край",
    "правого": "правый край",
    "левого": "левый край",
    "нижнего": "нижний край",
    "верхнего": "верхний край",
    "дна": "дно коробки",
    "крышки": "край под крышкой",
}
# File, title, edges of the view (left, right, low, high) as "from the ... edge", a note.
SHEETS = [
    ("01-side-left", "Левый борт, вид снаружи", ("переднего", "заднего", "нижнего", "верхнего"), ""),
    ("02-side-right", "Правый борт, вид снаружи", ("заднего", "переднего", "нижнего", "верхнего"), ""),
    ("03-bottom", "Дно, вид сверху", ("заднего", "переднего", "правого", "левого"),
     "Под отсеком батареи (всё, что ближе 125 мм к переднему краю) сверлить вместе с дном коробки: отверстия общие."),
    ("04-front-wall", "Передняя стенка, вид спереди", ("правого", "левого", "нижнего", "верхнего"),
     "8,4 — насквозь, вместе с передней трубой рамы за стенкой."),
    ("05-driver-shelf", "Полка над регуляторами, вид сверху", ("заднего", "переднего", "правого", "левого"), ""),
    ("06-battery-box-rear", "Коробка батареи, задняя стенка, вид сзади", ("левого", "правого", "нижнего", "верхнего"), ""),
    ("07-driver-box-bottom", "Короб регуляторов, дно, вид снаружи", ("левого", "правого", "нижнего", "верхнего"),
     "Коробка BS27MF со всех сторон одинаковая: сперва подписать маркером, где верх, низ, право и лево."),
    ("08-driver-box-end-x2", "Короб регуляторов, торец, вид снаружи", ("дна", "крышки", "нижнего", "верхнего"),
     "Сверлить оба торца: размеры те же, левый — зеркально правому. Винты пластин разметить по самой пластине."),
    ("09-driver-box-top", "Короб регуляторов, верх, вид сверху", ("дна", "крышки", "правого", "левого"), ""),
    ("10-driver-box-lid", "Короб регуляторов, крышка, вид спереди", ("правого", "левого", "нижнего", "верхнего"),
     "Диаметр под порт USB-C сначала померить: 16 — прикидка по фото."),
]
FAN_HOOD = "козырёк кулера, винт М4 с барашком"
DRAIN = "слив воды"
RELAY = "реле моторов, М4 впотай: зенковать снизу до 8,8"
CLIP = "скоба заднего края поддона, М4"
BOARD = "плата питания на стойках М3×6: зенковать изнутри коробки до 5,7"
FRAME = "рамка щитка, болт М8×60"
POWER = "провод силы 4 мм², резиновая втулка 5/8; снаружи фаска сверлом 12"
DRIVER = "регулятор: резьба М3 насквозь, винт приходит изнутри"
MOTOR = "кабель мотора: пластина 16 с гермовводом PG9"
MOTOR_SCREW = "винт пластины М3×8, гайка изнутри"
PURPOSES = {  # file: [(x, y, diameter, what for)], millimetres from the lower left corner of the drawing
    "01-side-left": [
        (178.0, 50.0, 4.5, FAN_HOOD),
        (265.0, 50.0, 4.5, FAN_HOOD),
        (458.0, 107.0, 22.0, "жгут к задней стенке и заднему левому датчику, резиновая втулка"),
    ],
    "02-side-right": [
        (309.7, 50.0, 4.5, FAN_HOOD),
        (222.7, 50.0, 4.5, FAN_HOOD),
        (29.7, 110.0, 14.0, "жгут заднего правого датчика, резиновая втулка"),
        (59.5, 166.0, 22.0, "прорезь под жгуты головы и порта: два по 22 и выпилить между ними"),
        (77.9, 166.0, 22.0, "второй конец прорези"),
    ],
    "03-bottom": [
        *[(x, y, 6.0, DRAIN) for x in (411.7, 311.7, 275.7, 165.7, 15.7) for y in (16.0, 226.0)],
        (371.2, 27.3, 4.5, RELAY),
        (315.2, 27.3, 4.5, RELAY),
        *[(48.7, y, 4.5, CLIP) for y in (54.0, 64.0, 178.0, 188.0)],
    ],
    "04-front-wall": [
        (41.0, 18.5, 8.4, FRAME),
        (201.0, 18.5, 8.4, FRAME),
        (161.0, 44.0, 14.0, "жгут лица, выходит из левой трубы рамы"),
    ],
    "05-driver-shelf": [(22.0, 61.0, 16.0, "провод CAN к регуляторам")],
    "06-battery-box-rear": [
        *[(x, y, 3.2, BOARD) for y in (24.0, 104.0) for x in (62.3, 167.3)],
        (30.8, 89.0, 14.0, "провод датчика газа, втулка"),
        (206.8, 89.0, 14.0, "сила из отсека, втулка"),
        (217.8, 75.0, 12.0, "вторая пара порта, втулка"),
    ],
    "07-driver-box-bottom": [
        *[(x, 85.6, 8.0, POWER) for x in (60.4, 80.9, 120.9, 141.4)],
        *[(x, 55.4, 2.5, DRIVER) for x in (57.6, 97.8, 138.0, 178.2)],
        *[(x, 15.4, 2.5, DRIVER) for x in (23.6, 63.8, 104.0, 144.2)],
    ],
    "08-driver-box-end-x2": [
        *[(29.0, y, 26.0, MOTOR) for y in (65.6, 97.6)],
        *[(x, y, 3.4, MOTOR_SCREW) for y in (65.6, 97.6) for x in (11.5, 46.5)],
    ],
    "09-driver-box-top": [(13.0, 26.0, 10.0, "провод CAN, резиновая втулка 6/10")],
    "10-driver-box-lid": [
        (46.0, 80.6, 16.0, "порт USB-C"),
        (126.0, 80.6, 12.2, "клапан давления М12×1,5"),
    ],
}


def number(value):
    return f"{value:.1f}".rstrip("0").rstrip(".").replace(".", ",")


def read(path):
    """Entities of one drawing: (layer, kind, {code: number})."""
    lines = path.read_text(encoding="ascii").split("\n")
    entities = []
    for code, value in zip(lines[0::2], lines[1::2]):
        if code == "0":
            entities.append(["", value, {}])
        elif code == "8":
            entities[-1][0] = value
        elif entities[-1][1] in ("LINE", "CIRCLE", "ARC"):
            entities[-1][2][int(code)] = float(value)
    return [tuple(entity) for entity in entities if entity[1] in ("LINE", "CIRCLE", "ARC")]


def draw(axes, entities):
    for layer, kind, numbers in entities:
        colour, width = (GREY, 0.7) if layer == "OLD" else (RED, 1.3)
        if kind == "LINE":
            axes.plot([numbers[10], numbers[11]], [numbers[20], numbers[21]], color=colour, linewidth=width)
            continue
        begin, end = (numbers[50], numbers[51]) if kind == "ARC" else (0, 360)
        end += 360 if end < begin else 0
        turns = [math.radians(begin + (end - begin) * step / 48) for step in range(49)]
        axes.plot(
            [numbers[10] + numbers[40] * math.cos(turn) for turn in turns],
            [numbers[20] + numbers[40] * math.sin(turn) for turn in turns],
            color=colour,
            linewidth=width,
        )


def new_holes(entities):
    """Centres and diameters of everything new; the ends of a slot come as two holes."""
    holes = []
    for layer, kind, numbers in entities:
        if layer != "DRILL" or kind == "LINE":
            continue
        hole = (numbers[10], numbers[20], 2 * numbers[40])
        if not any(math.dist(hole, other) < 0.1 for other in holes):
            holes.append(hole)
    return holes


def distance(value, length, low, high):
    """From the nearer edge; which edge it is."""
    return (value, low) if value <= length / 2 else (length - value, high)


def rows_of(name, entities, edges, size):
    """Lines of the table, mirrored pairs in one line: (diameter, across, along, purpose, [places])."""
    left_over = new_holes(entities)
    rows = []
    for x, y, diameter, purpose in PURPOSES[name]:
        near = [hole for hole in left_over if abs(hole[2] - diameter) < 0.3 and math.dist(hole[:2], (x, y)) < NEAR]
        if not near:
            raise SystemExit(f"{name}: no hole {diameter} near {x}, {y} any more: {purpose}")
        hole = min(near, key=lambda item: math.dist(item[:2], (x, y)))
        left_over.remove(hole)
        across = distance(hole[0], size[0], *edges[:2])
        along = distance(hole[1], size[1], *edges[2:])
        for row in rows:
            same = row[0] == round(hole[2], 1) and row[3] == purpose
            if not same:
                continue
            twin_across, twin_along = row[1], row[2]
            if twin_across == [across] and abs(twin_along[0][0] - along[0]) < 0.2:
                twin_along.append(along)
            elif twin_along == [along] and abs(twin_across[0][0] - across[0]) < 0.2:
                twin_across.append(across)
            else:
                continue
            row[4].append(hole[:2])
            break
        else:
            rows.append((round(hole[2], 1), [across], [along], purpose, [hole[:2]]))
    if left_over:
        raise SystemExit(f"{name}: holes without a purpose, add them to PURPOSES: {left_over}")
    return rows


def words(distances):
    return f"{number(distances[0][0])} от " + " и от ".join(edge for _, edge in distances)


def sheet(book, name, title, edges, note):
    entities = read(HERE / "drill" / f"{name}.dxf")
    xs = [value for _, kind, numbers in entities if kind == "LINE" for value in (numbers[10], numbers[11])]
    ys = [value for _, kind, numbers in entities if kind == "LINE" for value in (numbers[20], numbers[21])]
    size = (max(xs), max(ys))
    rows = rows_of(name, entities, edges, size)
    figure = plt.figure(figsize=(PAGE[0] / 25.4, PAGE[1] / 25.4))
    figure.text(0.05, 0.93, title, fontsize=17, weight="bold", color=INK)
    figure.text(0.05, 0.895, HINT, fontsize=9, color=INK)
    figure.text(0.05, 0.865, note, fontsize=9, color=RED)
    table = ROW * (len(rows) + 1)
    axes = figure.add_axes((0.07, 0.09 + table, 0.86, 0.75 - table))
    draw(axes, entities)
    axes.set_aspect("equal")
    axes.set_xlim(-0.01 * size[0], 1.01 * size[0])
    axes.set_ylim(-0.02 * size[1], 1.02 * size[1])
    axes.axis("off")
    left, right, low, high = (EDGES[edge] for edge in edges)
    for place, offset, label, turn in (
        ((0, size[1] / 2), (-12, 0), left, 90),
        ((size[0], size[1] / 2), (12, 0), right, 270),
        ((size[0] / 2, 0), (0, -12), low, 0),
        ((size[0] / 2, size[1]), (0, 12), high, 0),
    ):
        axes.annotate(
            label, place, xytext=offset, textcoords="offset points", rotation=turn,
            ha="center", va="center", fontsize=9, color=BLUE, annotation_clip=False,
        )
    for index, (diameter, _, _, _, places) in enumerate(rows, 1):
        for x, y in places:
            side = 1 if x < size[0] * 0.9 else -1
            axes.annotate(
                str(index), (x + side * diameter * 0.36, y + diameter * 0.36), xytext=(side * 5, 5),
                textcoords="offset points", fontsize=10, weight="bold", color=RED, ha="center", va="center",
            )
    columns = (0.05, 0.08, 0.135, 0.335, 0.53)
    top = 0.05 + table
    for column, label in zip(columns, ("№", "⌀, мм", "вдоль", "поперёк", "зачем")):
        figure.text(column, top, label, fontsize=9, color=GREY)
    for index, (diameter, across, along, purpose, _) in enumerate(rows, 1):
        cells = (str(index), number(diameter), words(across), words(along), purpose)
        for column, label in zip(columns, cells):
            figure.text(column, top - ROW * index, label, fontsize=10, color=INK)
    book.savefig(figure)
    return figure


def main():
    with PdfPages(HERE / "drill-sheets.pdf", metadata={"CreationDate": None}) as book:
        for name, title, edges, note in SHEETS:
            figure = sheet(book, name, title, edges, note)
            if name == "02-side-right":
                figure.savefig(HERE / "drill-sheet.jpg", dpi=110)
            plt.close(figure)
    print(HERE / "drill-sheets.pdf")


if __name__ == "__main__":
    main()

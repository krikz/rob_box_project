"""Print the under-lid card and the harness tags of the next build: robbox-card.pdf and a preview.

Run it from anywhere: python robbox-card.py. Needs matplotlib.
The rows below repeat harness.md and power-board/README.md; change them together.
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
PAGE_WIDTH, PAGE_HEIGHT = 210.0, 297.0
TAG_WIDTH, TAG_HEIGHT = 62.0, 17.0
TAG_COLUMNS, TAG_LINES = 3, 15

RED, ORANGE, GREEN, OCHRE = "#C41E26", "#D67014", "#168044", "#A08018"
BLUE, TEAL, SKY, GREY, DARK = "#1654BE", "#008282", "#1482BE", "#5C6676", "#28282E"
INK = "#161A22"

POWER_OFF = [
    "Сказать «выключись» и подождать: робот погаснет сам. Кнопка сзади — если он не слышит.",
    "Нажать красный грибок: моторы без питания сразу. Компьютеры при этом работают.",
    "Поднять крышку отсека и расстегнуть жёлтый XT90: снято всё.",
]
FUSES = [
    ("в проводе у бока батареи, впаян", "всё", "30 А", "505, 6,3×32"),
    ("правый борт, под трубой, ближе к батарее", "плата питания", "10 А", "314, 6,3×32"),
    ("правый борт, под трубой, ближе к корме", "порт, контакты 3 и 4", "10 А", "314, 6,3×32"),
    ("плата питания, F1 и F2", "станция, зарядка", "T5A", "215, 5×20"),
    ("F3 и F4", "лезвия 1 и 2: малины, глаза, усилитель", "T2A", "477, 5×20"),
    ("F5", "лезвие 3: свитч", "T2A", "477, 5×20"),
    ("F6", "лицо", "T2A", "477, 5×20"),
    ("F7", "12 В: хаб, кулеры, роутер, реле", "T2A", "477, 5×20"),
    ("F8", "порт, контакты 1 и 2", "T2A", "477, 5×20"),
]
FUSE_WARNING = (
    "Стеклянные и автомобильные на 32 В нельзя: на 42 В дуга в них не гаснет.",
    "Больше номинала не ставить. F9, F10 и F11 восстанавливаются сами: выключить и включить.",
)
HARNESSES = [
    ("П0", RED, "батарея, предохранители 30 и 10 А, плата питания"),
    ("П1", ORANGE, "гнездо зарядки и кнопка питания"),
    ("П2", ORANGE, "плата питания — кассета"),
    ("П3", GREEN, "лицо: 36 В, лампы, дальномеры"),
    ("П4", OCHRE, "контакты станции"),
    ("П5", RED, "реле моторов и регуляторы"),
    ("П6", RED, "аварийная кнопка"),
    ("П7", RED, "порт на крышке: питание"),
    ("Д1", GREY, "CAN: кассета — регуляторы"),
    ("Д2", BLUE, "голова: пять USB и звук"),
    ("Д3", GREY, "зад: глаза, датчики, динамики"),
    ("Д4", TEAL, "кулеры, температура, газ, вода"),
    ("Д5", SKY, "порт на крышке: сеть"),
    ("Л1", GREEN, "внутри лица"),
    ("М1–М4", DARK, "кабели колёс, по рычагам"),
]
WHAT_IF = [
    "Горит красная лампочка на плате питания — сгорел предохранитель рядом с ней. Найти, почему, потом менять.",
    "Реле моторов не щёлкнуло — нажат грибок или замыкание на проводах моторов. Включённым не чинить.",
    "Дым или резкий запах из отсека батареи — не открывать, вывести людей, звонить 112.",
]
TAGS = [
    ("П0", RED, "батарея — XT90", "30 А впаян: Littelfuse 505"),
    ("П0", RED, "XT90 — плата питания, J1", "10 А: Littelfuse 314"),
    ("П1", ORANGE, "гнездо зарядки — плата, J3", "F2, T5A"),
    ("П1", ORANGE, "кнопка питания — плата, J5", ""),
    ("П2", ORANGE, "плата, J4 и J8 — кассета", "F3, F4, F5, F7"),
    ("П3", GREEN, "плата, J10, и кассета — лицо", "F6, T2A"),
    ("П4", OCHRE, "контакты станции — плата, J2", "F1, T5A"),
    ("П5", RED, "XT90 — реле, плюс", "30 А, общий"),
    ("П5", RED, "реле — регуляторы, плюс", "30 А, общий"),
    ("П5", RED, "XT90 — регуляторы, минус", ""),
    ("П5", RED, "плата, J7 — реле: предзаряд", "F11, восстановится сам"),
    ("П5", RED, "плата, J6 — реле: катушка", "F9, восстановится сам"),
    ("П6", RED, "аварийная кнопка — плата, J6", ""),
    ("П7", RED, "плата, J9 — порт, 1 и 2", "F8, T2A"),
    ("П7", RED, "реле — порт, 3 и 4", "10 А: Littelfuse 314"),
    ("Д1", GREY, "кассета — регуляторы: CAN", ""),
    ("Д2", BLUE, "лидар — Main, USB", ""),
    ("Д2", BLUE, "пульт ELRS — Main, USB", ""),
    ("Д2", BLUE, "ReSpeaker — Sound, USB", ""),
    ("Д2", BLUE, "OAK-D — Vision, USB", ""),
    ("Д2", BLUE, "потолочная камера — Vision", "USB"),
    ("Д2", BLUE, "ReSpeaker — усилитель, звук", ""),
    ("Д3", GREY, "кассета — задняя стенка", "глаза, датчики, динамики"),
    ("Д4", TEAL, "кассета — кулеры и отсек", "12 В, датчики"),
    ("Д5", SKY, "свитч — порт на крышке", "сеть"),
    ("Л1", GREEN, "разъём щитка — лицо", "36 В, лампы, датчики"),
    ("М1", DARK, "левое переднее, ID 49", "мотор и датчик"),
    ("М2", DARK, "правое переднее, ID 94", "мотор и датчик"),
    ("М3", DARK, "левое заднее, ID 81", "мотор и датчик"),
    ("М4", DARK, "правое заднее, ID 124", "мотор и датчик"),
]


def new_page():
    """An A4 page measured in millimetres from its top left corner."""
    figure = plt.figure(figsize=(PAGE_WIDTH / 25.4, PAGE_HEIGHT / 25.4))
    axes = figure.add_axes([0, 0, 1, 1])
    axes.set_xlim(0, PAGE_WIDTH)
    axes.set_ylim(PAGE_HEIGHT, 0)
    axes.axis("off")
    return figure, axes


def write(axes, x, y, words, size=10.0, bold=False, colour=INK, anchor="left"):
    """One line of text; y is its middle."""
    weight = "bold" if bold else "normal"
    axes.text(x, y, words, fontsize=size, fontweight=weight, color=colour, ha=anchor, va="center")


def plate(axes, x, y, width, height, **look):
    """A rectangle with rounded corners."""
    shape = "round,pad=0,rounding_size=1.8"
    axes.add_patch(FancyBboxPatch((x, y), width, height, boxstyle=shape, **look))


def card():
    """The card that goes under the lid."""
    figure, axes = new_page()
    axes.add_patch(Rectangle((0, 0), PAGE_WIDTH, 24, color=INK, lw=0))
    write(axes, 14, 12, "РОББОКС: что под крышкой", 21, True, "white")
    write(axes, PAGE_WIDTH - 14, 12, "следующая сборка, 30.12.2026", 10, False, "#C9D2E0", "right")

    write(axes, 14, 33, "Обесточить", 14, True)
    for index, words in enumerate(POWER_OFF):
        y = 42 + index * 7.5
        axes.add_patch(Circle((17, y), 2.7, color=RED, lw=0))
        write(axes, 17, y, str(index + 1), 9.5, True, "white", "center")
        write(axes, 23, y, words, 10.5)

    write(axes, 14, 71, "Предохранители", 14, True)
    columns = (16, 88, 150, 167)
    for x, title in zip(columns, ("где", "что защищает", "сколько", "серия Littelfuse")):
        write(axes, x, 79, title, 9, False, GREY)
    for index, (place, protects, rating, kind) in enumerate(FUSES):
        y = 87 + index * 8
        if index % 2 == 0:
            axes.add_patch(Rectangle((14, y - 4), PAGE_WIDTH - 28, 8, color="#EEF2F7", lw=0))
        write(axes, columns[0], y, place, 9.3)
        write(axes, columns[1], y, protects, 9.3)
        write(axes, columns[2], y, rating, 11.5, True, RED)
        write(axes, columns[3], y, kind, 9.3)
    plate(axes, 14, 161, PAGE_WIDTH - 28, 18, fc="#FBE9EA", ec=RED, lw=1.4)
    write(axes, 19, 166.5, FUSE_WARNING[0], 10.5, True, RED)
    write(axes, 19, 173.5, FUSE_WARNING[1], 10.5)

    write(axes, 14, 188, "Жгуты", 14, True)
    for index, (number, colour, words) in enumerate(HARNESSES):
        column, line = divmod(index, 8)
        x = 14 + column * 98
        y = 197 + line * 7.6
        width = 16 if len(number) > 2 else 9
        plate(axes, x, y - 2.8, width, 5.6, fc=colour, ec="none")
        write(axes, x + width / 2, y, number, 9, True, "white", "center")
        write(axes, x + width + 2.5, y, words, 9.2)

    write(axes, 14, 264, "Если", 14, True)
    for index, words in enumerate(WHAT_IF):
        write(axes, 14, 272 + index * 6.5, "•  " + words, 9.8)
    return figure


def tag_pages():
    """Two tags per harness, one for each end, with cutting lines."""
    doubled = [tag for tag in TAGS for _ in range(2)]
    per_page = TAG_COLUMNS * TAG_LINES
    pages = []
    for start in range(0, len(doubled), per_page):
        figure, axes = new_page()
        hint = "Бирки на жгуты РОББОКСа: по одной на каждый конец. Печатать 100 %, резать по линиям."
        write(axes, 12, 11, hint, 9.5, False, GREY)
        for index, (number, colour, route, note) in enumerate(doubled[start : start + per_page]):
            line, column = divmod(index, TAG_COLUMNS)
            x = 12 + column * TAG_WIDTH
            y = 18 + line * TAG_HEIGHT
            outline = Rectangle((x, y), TAG_WIDTH, TAG_HEIGHT, fill=False, ec="#AEB6C2", lw=0.5, ls=(0, (4, 3)))
            axes.add_patch(outline)
            axes.add_patch(Rectangle((x + 1.2, y + 1.2), 13.5, TAG_HEIGHT - 2.4, color=colour, lw=0))
            write(axes, x + 7.95, y + TAG_HEIGHT / 2, number, 16, True, "white", "center")
            write(axes, x + 16.5, y + (6.0 if note else TAG_HEIGHT / 2), route, 7.6, True)
            if note:
                write(axes, x + 16.5, y + 11.4, note, 7.4, False, GREY)
        pages.append(figure)
    return pages


def installed_font():
    """The first of the known fonts this machine has; DejaVu comes with matplotlib."""
    installed = {font.name for font in font_manager.fontManager.ttflist}
    return next(name for name in ("Arial", "Liberation Sans", "DejaVu Sans") if name in installed)


def main():
    """Write the PDF and the preview next to this file."""
    plt.rcParams["font.family"] = installed_font()
    plt.rcParams["pdf.fonttype"] = 42
    first = card()
    with PdfPages(HERE / "robbox-card.pdf") as pages:
        for figure in [first, *tag_pages()]:
            pages.savefig(figure)
    first.savefig(HERE / "robbox-card.jpg", dpi=110, pil_kwargs={"quality": 88, "optimize": True})
    plt.close("all")


if __name__ == "__main__":
    main()

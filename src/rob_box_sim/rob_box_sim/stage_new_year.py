"""Новогодние визуалы для building. На полу остаётся только штатное основание колонны."""

from __future__ import annotations

import math

from rob_box_sim import building_floor as bf


def _ball(s, x, y, z, r, paint):
    """Грани стеклянного шара, колпачок и блик."""

    def point(u, v):
        return x + r * math.cos(u) * math.cos(v), y + r * math.sin(u) * math.cos(v), z + r * math.sin(v)

    sides = 12 if r > 0.04 else 7
    for i in range(sides):
        a, b = math.tau * i / sides, math.tau * (i + 1) / sides
        for j in range(4):
            lo, hi = (j - 2) * 0.77, (j - 1) * 0.77
            s.quad(paint, point(a, lo), point(b, lo), point(b, hi), point(a, hi))
    s.box("brass", x, y, z + r, 0.39 * r, 0.39 * r, 0.31 * r)
    s.box("lamp", x - 0.78 * r, y - 0.25 * r, z + 0.56 * r, 0.17 * r, 0.17 * r, 0.17 * r)


def _star(s, x, y, z, r, yaw):
    """Объёмная пятиконечная звезда с рёбрами от центра до вершин."""
    nx, ny = math.cos(yaw), math.sin(yaw)

    def ray(i):
        a = math.tau * i / 10
        length = r * (0.44 if i % 2 else 1)
        return x - ny * length * math.sin(a), y + nx * length * math.sin(a), z + length * math.cos(a)

    for side in (-1, 1):
        peak = (x + side * nx * r * 0.29, y + side * ny * r * 0.29, z)
        for i in range(0, 10, 2):
            s.quad("gold" if i % 4 else "candle", peak, ray(i + side), ray(i), ray(i - side))


def _parcel(s, x, y, z, w, h, paint):
    s.box(paint, x, y, z + h / 2, w, w, h)
    ribbon = h + 0.0025
    s.box("gold", x, y, z + ribbon / 2, w * 0.16, w + 0.005, ribbon)
    s.box("gold", x, y, z + ribbon / 2, w + 0.005, w * 0.16, ribbon)
    for sign in (-1, 1):
        s.pot("gold", x + sign * w * 0.13, y, z + h, w * 0.07, w * 0.135, w * 0.145)


def _branch(s, x, y, z, r, a, angle):
    """Соседние лапы перекрываются по азимуту. Снизу их тоже видно с камеры робота."""

    def tip(offset, reach, rise):
        return x + reach * math.cos(a + offset), y + reach * math.sin(a + offset), z + rise

    h = min(0.34, r * 0.76)
    root = tip(0, r * 0.31, h)
    for side in (-1, 1):
        points = (
            root,
            tip(side * angle, r * 0.78, 0.055),
            tip(0, r, -0.044),
            tip(-side * angle * 0.18, r * 0.82, 0.053),
        )
        s.quad("fir", *points)
        s.quad("fir", *reversed(points))


def _fir(s, x, y):
    # Ряды лап, разноцветные шары и отдельные огоньки по спирали.
    for layer in range(10):
        count = 23 - layer
        z = 1.155 + layer * 0.164
        r = 0.842 - 0.079 * layer
        s.pot("fir", x, y, z - 0.015, r * 0.89, r * 0.31, 0.26)
        for i in range(count):
            angle = math.tau * i / count + layer * 2.4
            reach = r * (1 + 0.075 * math.sin(5.41 * i + layer))
            _branch(s, x, y, z, reach, angle, 4.6 / count)
            if i % 3 == layer % 3 and layer < 9:
                paint = ("gold", "berry", "chalkwhite", "berry")[(i + layer) % 4]
                _ball(
                    s,
                    x + reach * 0.95 * math.cos(angle),
                    y + reach * 0.95 * math.sin(angle),
                    z - 0.058,
                    0.052 - 0.002 * layer,
                    paint,
                )
    last = None
    for i in range(171):
        t = i / 170
        a = t * math.tau * 5.7
        r = 0.88 - 0.79 * t
        u, v, w = x + r * math.cos(a), y + r * math.sin(a), 1.145 + t * 1.52
        if last:
            p, q, h = last
            cord = ((p, q, h), (u, v, w), (u, v, w + 0.008), (p, q, h + 0.008))
            s.quad("brass", *cord)
            s.quad("brass", *reversed(cord))
        last = u, v, w
        for k in range(6):
            b, c = k * math.tau / 6, (k + 1) * math.tau / 6
            s.quad(
                "candle" if i % 5 else "ice",
                (u, v, w - 0.019),
                (u + 0.017 * math.cos(b), v + 0.017 * math.sin(b), w),
                (u, v, w + 0.019),
                (u + 0.017 * math.cos(c), v + 0.017 * math.sin(c), w),
            )
    _star(s, x, y, 2.912, 0.19, -2.36)


def tree(s, b):
    # Сохраняем цоколь и сечение опоры. Первая выступающая деталь начинается на 0,82 м.
    x, y = b.cx, b.cy
    s.tile("shade", x, y, 0.006, 2.42, 2.42)
    s.box("ink", x, y, 0.1, 0.44, 0.44, 0.20)
    s.box("wrap", x, y, 0.41, b.sx, b.sy, 0.82)
    s.box("gold", x, y, 0.845, 1.05, 1.05, 0.05)
    s.box("ruby", x, y, 0.878, 1.07, 1.07, 0.024)
    s.pot("oak", x, y, 0.89, 0.108, 0.088, 1.04)
    for i, (dx, dy) in enumerate(
        ((-0.35, -0.34), (-0.32, 0), (-0.34, 0.32), (0, -0.34), (0.32, -0.32), (0.34, 0), (0.33, 0.31), (0, 0.35))
    ):
        _parcel(
            s,
            x + dx,
            y + dy,
            0.89,
            0.225 + 0.026 * (i % 3),
            0.12 + 0.043 * (i % 4),
            ("wrap", "ink", "berry", "linen")[i % 4],
        )
    _fir(s, x, y)


def _bow(s, x, y, z, r, nx, ny):
    for side in (-1, 1):

        def edge(u, v):
            return x - side * ny * u * r, y + side * nx * u * r, z + v * r

        for points in (
            (edge(0, 0.15), edge(0.94, 0.52), edge(1, -0.38), edge(0, -0.14)),
            (edge(0, 0), edge(0.21, -0.06), edge(0.68, -1.15), edge(0.31, -0.99)),
        ):
            s.quad("berry", *points)
            s.quad("ruby", *reversed(points))
    s.box("gold", x, y, z, 0.32 * r, 0.32 * r, 0.32 * r)


def _wreath(s, x, y, z, r, nx, ny):
    """Венок параллелен стене, (nx, ny) указывает в комнату."""

    def point(a, length):
        return x - ny * r * length * math.cos(a), y + nx * r * length * math.cos(a), z + r * length * math.sin(a)

    for i in range(18):
        a, b = i * math.tau / 18, (i + 1) * math.tau / 18
        s.quad("garland", point(a, 0.57), point(a, 1), point(b, 1), point(b, 0.57))
        u, v, w = point(a, 0.78)
        s.box("candle" if i % 2 else "berry", u + nx * 0.008, v + ny * 0.008, w, 0.019, 0.019, 0.019)
    _bow(s, x + 0.03 * nx, y + 0.03 * ny, z + r * 0.74, r * 0.51, nx, ny)


def _swag(s, x, y, z, width, sag, nx=0, ny=-1):
    """Хвойная гирлянда с провисанием и тёплыми лампочками."""
    count = max(5, round(width / 0.18))

    def point(i, dz=0):
        t = i / count
        u = width * (t - 0.5)
        return x - ny * u, y + nx * u, z - 4 * sag * t * (1 - t) + dz

    for i in range(count):
        points = (point(i, -0.06), point(i + 1, -0.06), point(i + 1, 0.06), point(i, 0.06))
        s.quad("garland", *points)
        s.quad("garland", *reversed(points))
        u, v, w = point(i + 0.5)
        s.box("candle", u, v, w - 0.024, 0.029, 0.029, 0.029)
        if i % 4 == 1:
            s.box("brass", u, v, w - 0.082, 0.009, 0.009, 0.092)
            _ball(s, u, v, w - 0.15, 0.036, "berry" if i % 8 == 1 else "gold")


def _flake(s, x, y, z, r, yaw):
    """Ажурная снежинка на нити под потолком."""
    s.box("brass", x, y, (3.11 + z) / 2, 0.006, 0.006, 3.11 - z)
    nx, ny = math.cos(yaw), math.sin(yaw)
    for i in range(6):
        a = i * math.tau / 6

        def point(u, v):
            run = r * (u * math.cos(a) - v * math.sin(a))
            return x - ny * run, y + nx * run, z + r * (u * math.sin(a) + v * math.cos(a))

        for sign in (-1, 1):
            points = (point(0.45, 0), point(0.75, 0.31 * sign), point(0.86, 0.31 * sign), point(0.56, 0))
            s.quad("ice", *points)
            s.quad("ice", *reversed(points))
            s.quad(
                "ice", point(0, -0.039 * sign), point(1, -0.039 * sign), point(1, 0.039 * sign), point(0, 0.039 * sign)
            )


def common_areas(s):
    # Поздравление над входом не закрывает ни номера комнат, ни указатель выхода.
    s.panel("greeting", 3.78, 0, 2.822, 2.13, 0.45, -1, 0)
    _wreath(s, 3.84, 2.78, 2.35, 0.416, -1, 0)
    for side in (-1, 1):
        _swag(s, 3.80, side * 2.7, 2.97, 3.12, 0.13, -1, 0)
        _flake(s, 3.63, side * 1.43, 2.29, 0.21, math.pi)
        _swag(s, -0.98, side * 7.11, 2.92, 8.85, 0.17, 0, -side)
        for x in (-3.54, 1.54):
            _flake(s, x, side * 6.86, 2.32, 0.19, side * math.pi / 2)
    _wreath(s, 3.84, -2.78, 2.35, 0.416, -1, 0)
    _swag(s, -2, -5.17, 1.06, 2.94, 0.035, 0, 1)
    _wreath(s, -2, -7.31, 1.43, 0.25, 0, 1)
    _wreath(s, -7.89, 0, 1.67, 0.43, 1, 0)
    for x in (7.7, 13, 18.3, 23.5, 31, 35, 39, 43, 47, 51):
        _swag(s, x, 0, 2.97, 2.19, 0.25, -1, 0)
        _flake(s, x, 0, 2.42, 0.155, math.pi)
        _bow(s, x - 0.046, 0, 2.72, 0.119, -1, 0)
    _wreath(s, 51.83, 0, 2.56, 0.31, -1, 0)


def corridor(s, x, y, width):
    """Праздничная окантовка над поручнем. Края отступают от дверных косяков."""
    side = 1 if y > 0 else -1
    count = max(1, round(width / 0.52))
    span = (width - 0.06) / count
    for i in range(count):
        u = x + (i - (count - 1) / 2) * span
        s.panel("wrap", u, y - side * 0.063, 1.075, span, 0.10, 0, -side)
        s.box("candle", u, y - side * 0.072, 1.075, 0.023, 0.023, 0.023)


def room_decor(s, room, side):
    middle = (room.x0 + room.x1) / 2
    # В каждом помещении — венок у входа и гирлянда вдоль дальней стены.
    _wreath(s, room.x0 + 0.10, side * 2.01, 1.81, 0.272, 1, 0)
    _swag(s, middle, side * 7.12, 2.934, room.x1 - room.x0 - 0.42, 0.15, 0, -side)
    for d in bf.room_doors(room):
        _swag(s, d.center, d.at - side * 0.101, 2.94, d.width + 0.18, 0.105, 0, -side)
        _bow(s, d.center, d.at - side * 0.133, 2.83, 0.117, 0, -side)
    if room.id not in ("wc", "stairs"):
        _flake(s, room.x1 - 0.67, side * 6.58, 2.38, 0.164, math.pi / 2)
    if room.id == "canteen":
        _swag(s, middle, -6.8, 1.045, 5.92, 0.048, 0, 1)
    for item, b in zip(room.items, bf.room_items(room)):
        if item.name.startswith("desks"):
            _parcel(s, b.cx + b.sx * 0.425, b.cy, b.height, 0.178, 0.128, "wrap")
        if item.name.startswith(("cabinet", "shelf")):
            _parcel(s, b.cx, b.cy, 1.85, 0.208, 0.18, "wrap")

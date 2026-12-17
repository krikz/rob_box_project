"""Рабочая одежда, кепка и ключ статического манекена. Координаты в мм, взгляд вдоль +X."""

import math

# Центры образцов справа от портрета в plumber.png. Участок кожи задан относительно линии глаз.
RED, DENIM = (1064, 170), (1378, 170)
STEEL, LEATHER = (1064, 512), (1378, 512)
BRASS, CANVAS = (1064, 854), (1378, 854)
SKIN = (37, 19)


def _shell(mesh, fabric, profile):
    """Половинки эллиптических сечений. Пять чисел на сечение — центр и два радиуса."""
    u, v = fabric
    span = 4 if fabric == SKIN else 134
    for back in (False, True):
        rings = []
        for j, (x, y, z, depth, width) in enumerate(profile):
            ring = []
            for i in range(-6, 7):
                a = math.pi * (i / 12 + back)
                px, py = x + depth * math.cos(a), y + width * math.sin(a)
                tx = u + span * math.sin(a)
                ty = v + span * (1 - 2 * j / (len(profile) - 1))
                ring.append((px / 1000, py / 1000, z / 1000, tx, ty))
            rings.append(ring)
        mesh.strip(rings)


def _bar(mesh, material, start, end, radius):
    """Цилиндр с осью от start к end. В поперечнике два перпендикуляра к оси."""
    u, v = material
    dx, dy, dz = (b - a for a, b in zip(start, end))
    length = math.hypot(dx, dy, dz)
    side = math.hypot(dx, dy)
    c, s = (dx / side, dy / side) if side else (1, 0)
    for back in (False, True):
        rings = []
        for x, y, z in (start, end):
            ring = []
            for i in range(7):
                angle = math.pi * (i / 6 + back)
                r, h = radius * math.cos(angle), radius * math.sin(angle)
                px = x - r * s - h * c * dz / length
                py = y + r * c - h * s * dz / length
                pz = z + h * side / length
                ring.append((px / 1000, py / 1000, pz / 1000, u + r, v + h))
            rings.append(ring)
        mesh.strip(rings)


def _cap(mesh):
    # Отдельные околыш, купол с пуговкой и загнутый козырёк, не закрывающий брови.
    _shell(mesh, RED, [(0, 0, 1629, 111, 93), (0, 0, 1658, 113, 96)])
    _shell(
        mesh,
        RED,
        [
            (0, 0, 1642, 112, 95),
            (6, 0, 1665, 120, 104),
            (9, 0, 1700, 112, 101),
            (7, 0, 1727, 86, 81),
            (0, 0, 1739, 37, 42),
            (0, 0, 1741, 8, 8),
        ],
    )
    _shell(mesh, RED, [(0, 0, 1740, 10, 10), (0, 0, 1745, 7, 7)])
    _shell(mesh, RED, [(100, 0, 1622, 62, 86), (100, 0, 1627, 68, 91), (97, 0, 1633, 63, 90)])
    _bar(mesh, CANVAS, (106, 0, 1679), (128, 0, 1679), 32)
    # Нашивка из четырёх красных стежков.
    seam = [(129, -17, 1664), (129, -14, 1694), (129, 0, 1676), (129, 14, 1694), (129, 17, 1664)]
    for a, b in zip(seam, seam[1:]):
        _bar(mesh, RED, a, b, 5)


def _overalls(mesh):
    _shell(
        mesh, DENIM, [(-16, 0, 814, 88, 142), (-14, 0, 877, 117, 174), (-4, 0, 995, 125, 179), (0, 0, 1064, 123, 167)]
    )
    _shell(
        mesh,
        RED,
        [
            (0, 0, 1030, 115, 160),
            (0, 0, 1140, 120, 170),
            (4, 0, 1280, 124, 180),
            (0, 0, 1360, 119, 190),
            (-6, 0, 1400, 102, 203),
            (-8, 0, 1420, 85, 173),
            (-10, 0, 1450, 61, 58),
        ],
    )
    _shell(mesh, RED, [(-10, 0, 1433, 75, 74), (-11, 0, 1463, 64, 64)])
    # Нагрудник повторяет изгиб торса. Накладной карман, заклёпки и латунные застёжки.
    _shell(mesh, DENIM, [(84, 0, 990, 41, 126), (76, 0, 1110, 54, 133), (77, 0, 1250, 60, 127), (79, 0, 1305, 58, 122)])
    _shell(mesh, DENIM, [(122, 0, 1084, 9, 45), (120, 0, 1104, 16, 82), (124, 0, 1204, 19, 84)])
    _bar(mesh, BRASS, (143, -71, 1195), (143, 71, 1195), 1.6)
    for sign in (-1, 1):
        _shell(
            mesh,
            DENIM,
            [
                (102, sign * 88, 1250, 17, 30),
                (98, sign * 93, 1345, 23, 29),
                (57, sign * 107, 1417, 24, 28),
                (0, sign * 111, 1441, 41, 27),
            ],
        )
        _shell(
            mesh,
            DENIM,
            [
                (-88, sign * 54, 1022, 17, 29),
                (-101, sign * 81, 1355, 22, 30),
                (-62, sign * 106, 1418, 28, 27),
                (-17, sign * 111, 1441, 33, 27),
            ],
        )
        _bar(mesh, BRASS, (104, sign * 90, 1281), (129, sign * 90, 1281), 22)
        _bar(mesh, BRASS, (130, sign * 67, 1186), (145, sign * 67, 1186), 5)


def _boots_and_legs(mesh, sign, shin=None, thigh=None):
    y = 93 * sign
    _shell(mesh, LEATHER, [(30, y, 0, 122, 54), (30, y, 24, 124, 55), (19, y, 55, 112, 52), (-12, y, 106, 65, 50)])
    sections = [
        (-12, y, 87, 67, 59),
        (-13, y, 125, 64, 56),
        (-19, y, 305, 66, 61),
        (-11, y, 425, 60, 59),
        (-3, y, 500, 70, 65),
        (4, y, 645, 83, 73),
        (-8, y, 823, 97, 82),
        (-13, y, 932, 90, 75),
    ]
    if shin is None:
        _shell(mesh, DENIM, sections)
    else:
        _shell(shin, DENIM, sections[:5] + [(-4, y, 535, 48, 52)])
        _shell(thigh, DENIM, [(-5, y, 451, 55, 56)] + sections[4:])


def _sleeves(mesh, upper=None, forearm=None):
    sections = [
        (36, -214, 854, 42, 37),
        (33, -214, 888, 45, 37),
        (16, -208, 980, 54, 45),
        (-10, -207, 1114, 57, 48),
        (-14, -202, 1196, 62, 49),
        (-10, -190, 1330, 69, 56),
        (-8, -188, 1369, 67, 53),
        (-6, -183, 1393, 60, 46),
        (-6, -177, 1411, 44, 35),
        (-6, -170, 1420, 28, 21),
    ]
    if upper is None:
        _shell(mesh, RED, sections)
    else:
        _shell(forearm, RED, sections[:4] + [(-10, -207, 1145, 37, 39)])
        _shell(upper, RED, [(-10, -207, 1074, 39, 39)] + sections[3:])

    # Локоть отведён назад, предплечье идёт к поднятой кисти перед грудью.
    _shell(
        mesh,
        RED,
        [
            (-66, 208, 1031, 38, 35),
            (-70, 211, 1095, 65, 51),
            (-57, 208, 1170, 64, 49),
            (-18, 194, 1330, 70, 54),
            (-8, 188, 1369, 67, 53),
            (-6, 183, 1393, 60, 46),
            (-6, 177, 1411, 44, 35),
            (-6, 170, 1420, 28, 21),
        ],
    )
    _bar(mesh, RED, (-67, 208, 1072), (80, 184, 1189), 49)
    _bar(mesh, RED, (65, 186, 1178), (95, 182, 1201), 44)


def grip(mesh):
    """Ладонь за рукояткой, четыре согнутых пальца спереди и большой палец сбоку."""
    _shell(
        mesh,
        SKIN,
        [(88, 182, 1176, 19, 28), (98, 182, 1203, 26, 42), (99, 185, 1254, 27, 44), (107, 185, 1274, 18, 36)],
    )
    for i in range(4):
        z, y = 1198 + i * 19, 183 + i * 3
        _shell(
            mesh,
            SKIN,
            [
                (133, y, z - 10, 6, 23),
                (131, y, z - 7, 14, 33),
                (129, y, z, 21, 37),
                (131, y, z + 7, 15, 34),
                (132, y, z + 10, 8, 25),
            ],
        )
    _shell(
        mesh,
        SKIN,
        [
            (115, 154, 1217, 10, 9),
            (133, 154, 1236, 17, 16),
            (142, 162, 1252, 15, 17),
            (149, 180, 1268, 13, 19),
            (149, 184, 1276, 10, 14),
            (149, 186, 1280, 5, 7),
        ],
    )


def _bend(mesh, profile, thickness, closed=False):
    """Изогнутая головка ключа. Поперечные сечения перпендикулярны касательной в плоскости YZ."""
    u, v = STEEL
    for back in (False, True):
        rings = []
        for j, (y, z, width) in enumerate(profile):
            prev = profile[j - 1 if j or closed else 0]
            nxt = profile[(j + 1) % len(profile) if closed else min(j + 1, len(profile) - 1)]
            angle = math.atan2(nxt[1] - prev[1], nxt[0] - prev[0])
            ring = []
            for i in range(7):
                a = math.pi * (i / 6 + back)
                x, r = 126 + thickness * math.cos(a), width * math.sin(a)
                py, pz = y + r * math.sin(angle), z - r * math.cos(angle)
                ring.append((x / 1000, py / 1000, pz / 1000, u + py - 200, v + pz - profile[0][1]))
            rings.append(ring)
        if closed:
            rings.append(rings[0])
        mesh.strip(rings, caps=not closed)


def _wrench(mesh):
    """Комбинированный ключ с открытым зевом сверху и накидным кольцом внизу."""
    _shell(
        mesh,
        STEEL,
        [
            (126, 158, 1084, 8, 17),
            (126, 184, 1220, 8, 15),
            (126, 215, 1390, 8, 17),
            (126, 219, 1418, 10, 28),
            (126, 220, 1426, 11, 23),
        ],
    )
    for side in (-1, 1):
        _bar(mesh, STEEL, (133, 186 + 9 * side, 1256), (133, 214 + 9 * side, 1395), 3)
    _bend(
        mesh,
        [
            (195, 1491, 7),
            (192, 1484, 10),
            (186, 1460, 13),
            (184, 1441, 14),
            (191, 1429, 15),
            (204, 1421, 16),
            (219, 1418, 16),
            (235, 1421, 16),
            (249, 1428, 15),
            (256, 1441, 14),
            (259, 1461, 13),
            (260, 1484, 10),
            (259, 1491, 7),
        ],
        12,
    )
    rim = [(154 + 24 * math.cos(i * math.pi / 12), 1066 + 24 * math.sin(i * math.pi / 12), 8) for i in range(24)]
    _bend(mesh, rim, 10, closed=True)


def uniform(mesh):
    for sign in (-1, 1):
        _boots_and_legs(mesh, sign)
    _overalls(mesh)
    _sleeves(mesh)
    _cap(mesh)
    _wrench(mesh)

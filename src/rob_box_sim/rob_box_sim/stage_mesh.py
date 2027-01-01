"""Статические модели для stage_people, метры, Z вверх, взгляд по +X.

Исходные текстуры с вымышленными взрослыми созданы для этой сцены (ImageGen).
UV заданы в пикселях от левого верхнего угла исходного атласа. Строим OBJ без
Blender и ROS при создании мира. Один комплект одежды в одной позе используется
повторно, портрет закреплён за человеком независимо от позы.
"""

from __future__ import annotations

import math
import shutil
from pathlib import Path

from rob_box_sim import stage_plumber

PLUMBER = 42
#: Портреты гостей сценария «гид» (recess.GUESTS): лица из faces.png, которых нет у жителей этажа.
GUEST_PORTRAITS = (43, 44)


def _normal(rings, row, i):
    """Единичная нормаль по касательным поверхности. Ogre2 импортирует UV вместе с нормалями."""
    ring = rings[row]
    left, right = ring[max(i - 1, 0)], ring[min(i + 1, len(ring) - 1)]
    below, above = rings[max(row - 1, 0)][i], rings[min(row + 1, len(rings) - 1)][i]
    a, b, c = (right[q] - left[q] for q in range(3))
    x, y, z = (above[q] - below[q] for q in range(3))
    vector = (b * z - c * y, c * x - a * z, a * y - b * x)
    length = math.hypot(*vector)
    return " ".join(f"{component/length:.5f}" for component in vector)


class _Mesh:
    """Сетка из поперечных сечений. Две половины делят контур, но могут иметь разные UV."""

    def __init__(self, texture: str, width: int, height: int):
        self.lines = [f"mtllib {texture}.mtl", f"usemtl {texture}"]
        self.width = width
        self.height = height
        self.count = 0

    def uv(self, u, v):
        return f"vt {u / self.width:.7f} {1 - v / self.height:.7f}"

    def triangle(self, i, j, k):
        self.lines.append(f"f {i}/{i}/{i} {j}/{j}/{j} {k}/{k}/{k}")

    def strip(self, rings, *, caps=True):
        """Сечения снизу вверх, вершины против часовой стрелки при взгляде сверху."""
        start = self.count + 1
        for row, ring in enumerate(rings):
            for i, (x, y, z, u, v) in enumerate(ring):
                self.lines.append(f"v {x:.5f} {y:.5f} {z:.5f}")
                self.lines.append(self.uv(u, v))
                self.lines.append(f"vn {_normal(rings, row, i)}")
            if row:
                for i in range(self.count + 1, self.count + len(ring)):
                    a = i - len(ring)
                    self.triangle(a, a + 1, i)
                    self.triangle(i, a + 1, i + 1)
            self.count += len(ring)
        if not caps:
            return
        # Торцы обеих половин смыкаются по диаметру (ладони, подошвы, подбородок).
        n = len(rings[0])
        last = self.count - n + 1
        for j in range(1, n - 1):
            self.triangle(start, start + j + 1, start + j)
            self.triangle(last, last + j, last + j + 1)

    def save(self, path: Path):
        path.write_bytes(("\n".join(self.lines) + "\n").encode("ascii"))


# Профиль головы относительно линии глаз, мм: высота, затылок, лоб/скулы, полуширина,
# выступ носа, вертикальное смещение в атласе, полуширина на снимке.
_SKULL = (
    (-115, 49, 56, 6, 0, 89, 5),
    (-109, 17, 81, 33, 0, 86, 25),
    (-94, -15, 89, 54, 0, 77, 41),
    (-70, -55, 96, 68, 0, 57, 50),
    (-49, -84, 94, 77, 9, 39, 55),
    (-39, -93, 92, 81, 23, 31, 57),
    (-19, -104, 93, 85, 15, 15, 58),
    (0, -110, 89, 86, 11, 0, 58),
    (17, -111, 95, 86, 4, -14, 59),
    (47, -105, 92, 85, 0, -39, 58),
    (76, -89, 81, 79, 0, -61, 54),
    (99, -69, 63, 66, 0, -76, 43),
    (116, -41, 39, 43, 0, -84, 26),
    (125, -5, 5, 5, 0, -88, 4),
)


# Собеседники крупным планом. У каждого своя линия глаз в hosts.png, масштаб
# портрета по ширине, расстояние до подбородка и форма лица. Номер из CAST.
# x, y, масштаб U, масштаб V ниже глаз, ширина челюсти, выступ носа, поворот в градусах.
_HOSTS = {
    3: (151, 144, 1.56, 1.62, 0.96, 1.12, -6),
    7: (445, 136, 1.66, 1.67, 1.02, 0.89, 10),
    8: (738, 133, 1.76, 1.74, 1.17, 1.22, -9),
    6: (1035, 132, 1.81, 1.71, 1.16, 0.90, 7),
    16: (1335, 130, 1.48, 1.68, 1.04, 1.27, 0),
    12: (1629, 135, 1.68, 1.65, 0.95, 1.04, 11),
    21: (152, 425, 1.62, 1.66, 1.03, 0.88, 0),
    22: (447, 414, 1.58, 1.85, 1.10, 1.13, -11),
    24: (744, 418, 1.46, 1.66, 1.10, 0.92, 5),
    26: (1039, 422, 1.55, 1.67, 0.93, 1.12, -8),
    27: (1335, 413, 1.66, 1.78, 1.09, 1.17, 0),
    29: (1628, 419, 1.57, 1.80, 1.04, 0.91, 8),
    31: (153, 725, 1.45, 1.64, 1.03, 0.87, -7),
    32: (447, 728, 1.43, 1.62, 0.94, 1.20, -10),
    34: (744, 725, 1.53, 1.62, 1.02, 0.89, 0),
    36: (1038, 710, 1.65, 1.89, 1.15, 1.09, 11),
    37: (1334, 733, 1.54, 1.52, 0.91, 1.02, -4),
    39: (1627, 723, 1.75, 1.66, 1.18, 1.03, 0),
}


# Остальные персонажи из faces.png, порядок полей тот же.
_OTHERS = {
    0: (132, 112, 1.56, 1.55, 1.1, 1.14, 0),
    1: (389, 118, 1.54, 1.48, 1.06, 0.93, 8),
    2: (641, 113, 1.41, 1.53, 1.01, 0.88, -9),
    4: (899, 107, 1.39, 1.63, 1.04, 1.15, -7),
    14: (1410, 118, 1.42, 1.50, 0.94, 1.11, 9),
    15: (131, 367, 1.45, 1.59, 1.01, 0.96, 11),
    11: (1410, 876, 1.58, 1.59, 1.08, 0.94, -10),
    18: (1412, 364, 1.57, 1.61, 1.03, 1.04, -6),
    17: (130, 619, 1.57, 1.57, 1.11, 1.25, 8),
    19: (389, 610, 1.41, 1.73, 0.93, 1.14, -10),
    20: (639, 616, 1.64, 1.65, 1.12, 0.9, -6),
    25: (1154, 617, 1.57, 1.63, 1.03, 1.19, 7),
    28: (1410, 620, 1.36, 1.60, 0.94, 1.17, 11),
    30: (130, 873, 1.47, 1.67, 1.0, 1.20, -8),
    33: (388, 877, 1.58, 1.63, 1.1, 0.86, 6),
    35: (641, 879, 1.45, 1.58, 1.02, 1.13, 5),
    40: (1154, 880, 1.41, 1.59, 0.97, 1.05, -11),
    # Гости сценария «гид» (recess.GUESTS): свободные ячейки faces.png - на этаже этих лиц нет.
    43: (384, 364, 1.58, 1.55, 1.0, 0.95, 4),
    44: (898, 868, 1.62, 1.62, 1.15, 1.05, -3),
}
# Крупная сетка для деталей оправ, век и усов в details.png.
_DETAILS = {
    23: (1290, 702, 3.24, 3.49, 1.09, 0.94, 7),
    13: (772, 674, 3.20, 3.79, 1.02, 1.08, 9),
    41: (265, 205, 3.10, 3.39, 1.08, 1.16, -6),
    10: (773, 198, 3.26, 3.44, 1.13, 0.93, 8),
    5: (1286, 207, 2.81, 3.31, 0.94, 1.0, 6),
    9: (269, 711, 3.20, 3.40, 0.95, 1.03, -6),
}
_PROFILES = {**_HOSTS, **_OTHERS, **_DETAILS, PLUMBER: (462, 390, 5.86, 6.27, 1.09, 1.20, 0)}


def crown(portrait: int) -> float:
    """От линии глаз до макушки, включая кепку. Рост и коллизия не меняются."""
    return 0.145 if portrait == PLUMBER else 0.123


def glance(portrait: int) -> float:
    return math.radians(_PROFILES[portrait][-1])


class _Portrait(_Mesh):
    def __init__(self, portrait):
        if portrait == PLUMBER:
            super().__init__("plumber", 1536, 1024)
            row_height = 1024
        elif portrait in _HOSTS:
            super().__init__("hosts", 1774, 887)
            row_height = 295
        elif portrait in _DETAILS:
            super().__init__("details", 1536, 1024)
            row_height = 512
        else:
            super().__init__("faces", 1536, 1024)
            row_height = 256
        self.cx, self.cy, self.sx, self.sy, self.jaw, self.nose, _ = _PROFILES[portrait]
        self.forehead = (self.cy % row_height - 8) / 92
        # У людей в очках участок под глазом занят оправой. Берём кожу ниже неё.
        self.cheek = 35 if portrait in (9, 23, 41) else 19
        self.width_scale = 1.08 if portrait == 0 else 1.0

    def uv(self, u, v):
        return super().uv(self.cx + u * self.sx, self.cy + v * (self.sy if v > 0 else self.forehead))


def _face_ring(section, mesh, back):
    z, rear, front, width, nose, offset, span = section
    width *= mesh.width_scale * (1 + (mesh.jaw - 1) * min(1.0, max(0, -z - 20) / 63))
    nose *= mesh.nose
    ring = []
    for i in range(-10, 11):
        # У переносицы и губ более частые сечения. Щёки плавно переходят в виски.
        angle = math.pi * i / 20
        side = math.sin(angle)
        depth = math.cos(angle)
        if back:
            x, y = rear * depth, -width * side
            u, v = -30 * side, -84 + 8 * depth * math.cos(z / 24)
        else:
            x = front * depth**0.72 + nose * math.exp(-((side / 0.18) ** 2))
            y = width * side
            u, v = span * side, offset
        # Взгляд чуть вниз, на гостя с камерой у пола. Вращение вокруг линии глаз.
        pitch = math.radians(12)
        px = x * math.cos(pitch) + z * math.sin(pitch)
        pz = z * math.cos(pitch) - x * math.sin(pitch)
        ring.append((px / 1000, y / 1000, pz / 1000, u, v))
    return ring


def _hair(mesh, length):
    """Пряди обрамляют лицо от висков до затылка, не заходя на глаза."""
    rings = []
    for z, depth, width, fringe in (
        (-length, 103, 92, 0.85),
        (-length + 18, 109, 101, 0.82),
        (-30, 121, 97, 1.01),
        (30, 119, 94, 0.93),
        (73, 99, 85, 0.82),
        (95, 78, 70, 0.61),
        (114, 46, 46, 0.38),
        (122, 18, 17, 0.18),
    ):
        ring = []
        for i in range(-20, 21):
            a = math.pi + i / 20 * (math.pi - fringe)
            wave = 0.003 * math.sin(17 * a + z / 32)
            x = (0.008 + depth / 1000 * math.cos(a)) + wave
            y = (width / 1000 + wave) * math.sin(a)
            h = z / 1000 + (wave * 3 if z < 0 else 0)
            ring.append((x, y, h, i * 1.4 + wave * 700, -82 - z / 24))
        # Концы у висков заворачиваются под прядь. Колпачок по хорде перекрыл бы подбородок.
        for index, direction in ((0, 1), (-1, -1)):
            x, y, h, u, v = ring[index]
            edge = (x - 0.036, y * 0.72, h, u - direction * 3, v)
            ring.insert(0 if index == 0 else len(ring), edge)
        rings.append(ring)
    mesh.strip(rings, caps=False)
    mesh.strip([row[::-1] for row in rings], caps=False)


def _head(portrait: int) -> _Mesh:
    mesh = _Portrait(portrait)
    for back in (False, True):
        mesh.strip([_face_ring(section, mesh, back) for section in _SKULL])
    if portrait in (1, 3, 5, 7, 9, 11, 16, 18, 20, 23, 26, 28, 30, 32, 34, 35, 43):
        _hair(mesh, (142, 104, 173)[portrait % 3])
    # Шея и уши берут тон кожи со скулы того же портрета.
    for sign in (-1, 1):
        for back in (False, True):
            rings = []
            for z, r in ((-49, 0.12), (-35, 0.92), (-8, 1), (4, 0.4)):
                ring = []
                for i in range(-4, 5):
                    a = math.pi * (i / 8 + back)
                    ring.append(
                        (
                            -0.003 + 0.014 * r * math.cos(a),
                            sign * 0.081 * mesh.width_scale + 0.011 * r * math.sin(a),
                            z / 1000,
                            sign * (56 + 8 * math.sin(a)),
                            -z * 0.7,
                        )
                    )
                rings.append(ring)
            mesh.strip(rings)
    for back in (False, True):
        rings = []
        for z, radius in ((-0.210, 0.067), (-0.153, 0.050), (-0.126, 0.043), (-0.085, 0.047), (-0.045, 0.054)):
            ring = []
            for i in range(-6, 7):
                a = math.pi * (i / 12 + back)
                ring.append(
                    (
                        -0.013 + radius * math.cos(a),
                        radius * math.sin(a),
                        z,
                        37 + 5 * math.sin(a),
                        mesh.cheek + 3 * math.cos(a) + z * 18,
                    )
                )
            rings.append(ring)
        mesh.strip(rings)
    return mesh


# Ось костюма в двух рядах (анфас/со спины), вырез, пояс и низ пиджака на снимке.
_OUTFITS = (
    (125, 123, 80, 207, 259),
    (315, 316, 91, 188, 227),
    (499, 498, 78, 232, 248),
    (684, 682, 101, 225, 225),
    (866, 865, 80, 210, 317),
    (1054, 1054, 91, 202, 238),
    (1235, 1238, 78, 220, 241),
    (1422, 1426, 101, 205, 205),
)
OUTFIT_NAMES = ("suit", "cardigan", "overshirt", "sweater", "lab_coat", "blazer", "plaid", "blouse", "plumber")


def _garment(mesh, outfit, sections, tilt=0.0):
    """Сечения в мм: центр XYZ, радиусы по X и Y, смещение UV от оси, Y, полуширина UV.

    У бедра/предплечья продольная ось повёрнута на tilt от вертикали к -X.
    """
    ca, sa = math.cos(tilt), math.sin(tilt)
    for back in (False, True):
        rings = []
        for x, y, z, depth, width, u, v, span in sections:
            ring = []
            for i in range(-5, 6):
                a = math.pi * (i / 10 + back)
                d = depth * math.cos(a)
                side = math.sin(a)
                if outfit is None:
                    # Для кистей берём образец кожи со щеки того же персонажа.
                    tx, ty = u + span * side, v
                else:
                    tx = _OUTFITS[outfit][int(back)] + (-1 if back else 1) * (u + span * side)
                    ty = 498 + (v - 5) * 1.035 if back else v
                ring.append(((x + ca * d) / 1000, (y + side * width) / 1000, (z + sa * d) / 1000, tx, ty))
            rings.append(ring)
        mesh.strip(rings)


def _torso(mesh, outfit, drop):
    _, _, collar, belt, hem = _OUTFITS[outfit]
    male = outfit % 2 == 0
    w = 185 if male else 163
    jacket = hem - belt
    bottom = 978 - min(jacket * 3, 125 if drop else 330)
    # Отдельный таз соединяет брючины и остаётся под пиджаком.
    trousers = max(hem + 8, 246)
    _garment(
        mesh,
        outfit,
        [
            (-16, 0, 813 - drop, 85, 145, 0, trousers + 12, 31),
            (-18, 0, 863 - drop, 113, 170, 0, trousers + 2, 36),
            (-9, 0, 1000 - drop, 97, 143, 0, max(hem + 4, belt), 34),
        ],
    )
    _garment(
        mesh,
        outfit,
        [
            (-8, 0, bottom - drop, 135, 192, 0, hem - 3, 42),
            (-4, 0, 995 - drop, 123, 174, 0, belt - 4, 38),
            (4, 0, 1100 - drop, 108, w - 24, 0, belt - 27, 35),
            (7, 0, 1250 - drop, 124, w - 9, 0, collar + 58, 39),
            (0, 0, 1350 - drop, 121, w, 0, collar + 29, 42),
            (-6, 0, 1405 - drop, 98, w + 23, 0, collar + 15, 47),
            (-8, 0, 1427 - drop, 83, w - 16, 0, collar + 9, 39),
            (-12, 0, 1441 - drop, 67, 76, 0, collar + 4, 18),
            (-12, 0, 1454 - drop, 54, 53, 0, collar, 14),
        ],
    )


def _leg(mesh, outfit, sign, sits, thigh=None, foot=None):
    # Бедро в положении сидя идёт от колена к тазу. Стопы остаются на полу; ``foot`` — ботинок отдельной сеткой: голень
    # приседающего наклоняется, а он стоит.
    x = 349 if sits else -12
    y = 93 * sign
    u = (28 if outfit in (0, 2, 4, 6) else 21) * sign
    a = 0 if outfit != 3 else -9
    _garment(
        mesh if foot is None else foot,
        outfit,
        [
            (x + 42, y, 0, 122, 54, u, 476, 10),
            (x + 42, y, 24, 124, 55, u, 473, 11),
            (x + 29, y, 54, 112, 52, u, 466, 11),
            (x, y, 98, 68, 46, u, 457, 9),
            (x, y, 116, 51, 42, u, 454, 8),
        ],
    )
    shin = [
        (x, y, 88, 59, 55, u, 449 + a, 9),
        (x - 3, y, 122, 56, 54, u, 438 + a, 10),
        (x - 14, y, 302, 65, 60, u, 392, 11),
        (x, y, 422, 57, 55, u, 365, 11),
        (x + 9, y, 492, 66, 62, u, 350, 12),
    ]
    t = max(252, _OUTFITS[outfit][4] + 8)
    if sits:
        _garment(mesh, outfit, shin + [(x, y, 548, 47, 53, u, 344, 10)])
        _garment(
            mesh,
            outfit,
            [
                (405, y, 492, 47, 51, u, 349, 10),
                (347, y, 494, 69, 64, u, 341, 12),
                (153, y, 504, 83, 80, u, (340 + t) / 2, 13),
                (-50, y, 503, 94, 86, u, t, 14),
            ],
            math.pi / 2,
        )
    else:
        if thigh is not None:
            _garment(mesh, outfit, shin + [(x, y, 526, 45, 50, u, 344, 10)])
            shin = [(x, y, 458, 52, 50, u, 355, 10), shin[-1]]
            mesh = thigh
        _garment(
            mesh,
            outfit,
            shin
            + [
                (4, y, 648, 81, 75, u, (335 + t) / 2, 13),
                (-6, y, 835, 94, 80, u, t, 15),
                (-13, y, 932, 90, 75, u, t - 3, 14),
            ],
        )


def _wrist(sign, seated):
    """XYZ запястья в мм и наклон предплечья. Общая точка рукава и кисти."""
    if seated:
        return 219, 136, 615, 1.32
    return 54 + 18 * sign, 214, 857, 0.19


def shoulder(outfit: int) -> int:
    """Плечевой сустав от середины тела, мм."""
    return 179 if outfit % 2 == 0 else 158


def _arm(mesh, outfit, sign, drop, forearm=None):
    _, _, collar, _, _ = _OUTFITS[outfit]
    side = shoulder(outfit)
    elbow = side + 26
    uv = (62, 54, 61, 55, 62, 54, 60, 54)[outfit] * sign
    cuff = (240, 249, 216, 248, 243, 244, 200, 257)[outfit]
    # В кресле предплечья лежат на коленях. У стоящего руки слегка согнуты.
    _garment(
        mesh,
        outfit,
        [
            (0, sign * elbow, 1080 - drop, 51, 40, uv, 184, 7),
            (-17, sign * elbow, 1150 - drop, 59, 42, uv, 163, 8),
            (-10, sign * (side + 14), 1335 - drop, 69, 53, uv * 0.94, collar + 41, 7),
            (-6, sign * side, 1390 - drop, 62, 47, uv * 0.86, collar + 24, 7),
            (-6, sign * side, 1418 - drop, 30, 26, uv * 0.81, collar + 18, 4),
        ],
    )
    wrist_x, wrist_y, wrist_z, tilt = _wrist(sign, drop)
    _garment(
        forearm if forearm is not None else mesh,
        outfit,
        [
            (wrist_x, sign * wrist_y, wrist_z, 40, 35, uv, cuff - 3, 6),
            (
                (wrist_x - 8) * 0.56,
                sign * (elbow + wrist_y) / 2,
                (wrist_z + 1110 - drop) / 2,
                50,
                42,
                uv,
                (cuff + 180) / 2,
                7,
            ),
            (-10, sign * elbow, 1115 - drop, 53, 41, uv, 177, 7),
        ],
        tilt,
    )


def _hand(mesh, sign, seated):
    """От запястья к кончикам пальцев. У сидящего ладонь лежит плашмя."""
    *wrist, tilt = _wrist(sign, seated)

    def joint(length, offset, radius, thickness, curl=0):
        dx, dy = (-curl, offset) if seated else (offset, -curl)
        x = wrist[0] + length * math.sin(tilt) + dx * math.cos(tilt)
        z = wrist[2] - length * math.cos(tilt) + dx * math.sin(tilt)
        y = wrist[1] + dy - (length * 0.27 if seated else 0)
        return (
            x,
            sign * y,
            z,
            thickness if seated else radius,
            radius if seated else thickness,
            36 + offset / 12,
            mesh.cheek - 4 + length * 0.06,
            min(5, radius / 5),
        )

    _garment(
        mesh, None, [joint(90, 0, 31, 14), joint(71, 0, 37, 19), joint(22, 0, 29, 21), joint(-12, 0, 26, 20)], tilt
    )
    for offset, tip in ((-25, 129), (-9, 147), (8, 153), (24, 144)):
        _garment(
            mesh,
            None,
            [
                joint(tip, offset, 5, 5, 13),
                joint(tip - 11, offset, 7, 7, 10),
                joint(101, offset, 8, 9, 3),
                joint(73, offset, 9, 11),
            ],
            tilt,
        )
    thumb = -1 if seated else 1
    _garment(
        mesh,
        None,
        [
            joint(91, thumb * 39, 8, 8, 15),
            joint(64, thumb * 36, 12, 13, 12),
            joint(24, thumb * 17, 13, 14),
        ],
        tilt,
    )


def _body(outfit: int, sits: bool, drop: float) -> _Mesh:
    if OUTFIT_NAMES[outfit] == "plumber":
        mesh = _Mesh("plumber", 1536, 1024)
        stage_plumber.uniform(mesh)
        return mesh
    mesh = _Mesh("clothes", 1536, 1024)
    _torso(mesh, outfit, drop)
    for sign in (-1, 1):
        _leg(mesh, outfit, sign, sits)
        _arm(mesh, outfit, sign, drop)
    return mesh


def body_name(outfit: int, sits: bool) -> str:
    return OUTFIT_NAMES[outfit] + ("_seated" if sits else "_standing")


def hands_name(portrait: int, sits: bool) -> str:
    return f"hands_{portrait}_" + ("seated" if sits else "standing")


def write_assets(world: Path, folder: Path, figures, seat_drop: float) -> None:
    """Рядом с выходным SDF оставляем самодостаточную папку OBJ + MTL + PNG."""
    folder.mkdir(parents=True, exist_ok=True)
    textures = ["faces", "clothes", "hosts", "details"]
    if any(f.portrait == PLUMBER or OUTFIT_NAMES[f.look] == "plumber" for f in figures):
        textures.append("plumber")
    for texture in textures:
        source = world.parent / "people" / f"{texture}.png"
        target = folder / source.name
        if source.resolve() != target.resolve():
            shutil.copyfile(source, target)
        material = f"newmtl {texture}\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd {source.name}\n"
        (folder / f"{texture}.mtl").write_bytes(material.encode("ascii"))
    for portrait in sorted({f.portrait for f in figures}):
        _head(portrait).save(folder / f"head_{portrait}.obj")
    for portrait, sits in sorted({(f.portrait, f.sits) for f in figures}):
        hands = _Portrait(portrait)
        for sign in (-1, 1):
            if portrait == PLUMBER and sign == 1:
                stage_plumber.grip(hands)
            else:
                _hand(hands, sign, sits)
        hands.save(folder / f"{hands_name(portrait, sits)}.obj")
    for outfit, sits in sorted({(f.look, f.sits) for f in figures}):
        drop_mm = round(seat_drop * 1000) if sits else 0
        _body(outfit, sits, drop_mm).save(folder / f"{body_name(outfit, sits)}.obj")


def walking_parts(folder: Path, figure):
    """Отдельные OBJ с общей системой координат. Плечо, таз и колено вращает Recess."""

    def clothes():
        return _Mesh("clothes", 1536, 1024)

    torso = clothes()
    _torso(torso, figure.look, 0)
    torso.save(folder / f"{figure.name}_torso.obj")
    for side, sign in (("l", 1), ("r", -1)):
        arm, hand, shin, thigh = clothes(), _Portrait(figure.portrait), clothes(), clothes()
        _arm(arm, figure.look, sign, 0)
        _hand(hand, sign, False)
        _leg(shin, figure.look, sign, False, thigh)
        for part, mesh in (("arm", arm), ("hand", hand), ("shin", shin), ("thigh", thigh)):
            mesh.save(folder / f"{figure.name}_{part}_{side}.obj")

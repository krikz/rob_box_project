"""Статическая сетка интерьера. Один OBJ на материал для всего этажа, размеры в метрах."""

from __future__ import annotations

import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

# У фотографических атласов (ImageGen) по четыре равных области.
# Номера табличек в signs.png идут слева направо по четырём столбцам.
_TILES = {
    "stone": ("surfaces", 0),
    "oak": ("surfaces", 1),
    "plaster": ("surfaces", 2),
    "slats": ("surfaces", 3),
    "garden": ("campus", 0),
    "books": ("campus", 1),
    "notice": ("campus", 2),
    "chalk": ("campus", 3),
    "snow": ("winter", 0),
    "fir": ("winter", 1),
    "garland": ("winter", 2),
    "wrap": ("winter", 3),
}
_COLORS = {
    "ink": "183c44",
    "graphite": "31363b",
    "rubber": "222427",
    "steel": "889497",
    "brass": "d7a663",
    "chalkwhite": "f9f6ec",
    "linen": "e1dbcd",
    "stonegrey": "aba9a4",
    "paper": "fffdf8",
    "celadon": "719c93",
    "sky": "7392a2",
    "clay": "bd7054",
    "sand": "d1aa79",
    "olive": "6f8153",
    "leaf": "426b41",
    "pine": "224f37",
    "rust": "ae5439",
    "seat": "526068",
    "blue": "356486",
    "coffee": "593529",
    "lamp": "fffbe9",
    "berry": "ce1031",
    "ruby": "900324",
    "gold": "ffb944",
    "candle": "ffcf64",
    "ice": "c0f1ff",
}


def _region(finish):
    if isinstance(finish, int):
        name, tile, cols, rows = "signs", finish, 4, 8
    elif finish in _TILES:
        name, tile = _TILES[finish]
        cols, rows = 2, 2
    else:
        return finish, (0, 0, 1, 1)
    row, col = divmod(tile, cols)
    # Отступ в атласе против попадания соседнего рисунка при фильтрации.
    return name, ((col + 0.012) / cols, 1 - (row + 0.988) / rows, (col + 0.988) / cols, 1 - (row + 0.012) / rows)


def _normal(a, b, d):
    x, y, z = (q - p for p, q in zip(a, b))
    u, v, w = (q - p for p, q in zip(a, d))
    n = (y * w - z * v, z * u - x * w, x * v - y * u)
    length = math.hypot(*n)
    return tuple(round(t / length, 6) for t in n)


class _Batch:
    def __init__(self):
        self.lines = []
        self.count = 0
        self.normals = {}

    def add(self, points, uv):
        a, b, c, d = points
        normal = _normal(a, b, d)
        if normal not in self.normals:
            self.normals[normal] = len(self.normals) + 1
            self.lines.append("vn %.6f %.6f %.6f" % normal)
        u, v, r, t = uv
        refs = []
        for point, tex in zip(points, ((u, v), (r, v), (r, t), (u, t))):
            self.lines.append("v %.5f %.5f %.5f" % point)
            self.lines.append("vt %.6f %.6f" % tex)
            self.count += 1
            refs.append(f"{self.count}/{self.count}/{self.normals[normal]}")
        i, j, k, m = refs
        self.lines.extend((f"f {i} {j} {k}", f"f {i} {k} {m}"))

    def write(self, name, folder, source, filename):
        if name in _COLORS:
            prefix = f"mtllib paints.mtl\nusemtl {name}\n"
        else:
            png = f"{name}.png"
            if (source / png).resolve() != (folder / png).resolve():
                shutil.copyfile(source / png, folder / png)
            material = f"newmtl {name}\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd {png}\n"
            (folder / f"{name}.mtl").write_bytes(material.encode("ascii"))
            prefix = f"mtllib {name}.mtl\nusemtl {name}\n"
        (folder / filename).write_bytes((prefix + "\n".join(self.lines) + "\n").encode("ascii"))


class Interior:
    def __init__(self, *, new_year=False):
        self.batches = {}
        self.new_year = new_year

    def quad(self, finish, a, b, c, d, *, uv=None):
        name, uv = _region(finish) if uv is None else (finish, uv)
        if name not in self.batches:
            self.batches[name] = _Batch()
        self.batches[name].add((a, b, c, d), uv)

    def panel(self, finish, x, y, z, width, height, nx=0, ny=-1):
        """Вертикальная плоскость. Нормаль (nx, ny) направлена к зрителю."""
        dx, dy = -ny * width / 2, nx * width / 2
        low, high = z - height / 2, z + height / 2
        self.quad(finish, (x - dx, y - dy, low), (x + dx, y + dy, low), (x + dx, y + dy, high), (x - dx, y - dy, high))

    def tile(self, finish, x, y, z, width, depth, down=False):
        dx, dy = width / 2, depth / 2 * (-1 if down else 1)
        self.quad(finish, (x - dx, y - dy, z), (x + dx, y - dy, z), (x + dx, y + dy, z), (x - dx, y + dy, z))

    def box(self, finish, x, y, z, width, depth, height):
        """Центр и габариты, как в SDF."""
        for sign in (-1, 1):
            self.panel(finish, x, y + sign * depth / 2, z, width, height, 0, sign)
            self.panel(finish, x + sign * width / 2, y, z, depth, height, sign, 0)
            self.tile(finish, x, y, z + sign * height / 2, width, depth, down=sign < 0)

    def pot(self, finish, x, y, z, bottom, top, h):
        """Усечённый конус с основанием на z."""
        for i in range(12):
            a, b = math.tau * i / 12, math.tau * (i + 1) / 12
            self.quad(
                finish,
                (x + bottom * math.cos(a), y + bottom * math.sin(a), z),
                (x + bottom * math.cos(b), y + bottom * math.sin(b), z),
                (x + top * math.cos(b), y + top * math.sin(b), z + h),
                (x + top * math.cos(a), y + top * math.sin(a), z + h),
            )

    def write(self, link, folder: Path, source: Path, scene: str):
        folder.mkdir(parents=True, exist_ok=True)
        paints = "".join(f"newmtl {name}\nKd {_rgb(name)}\nKs 0 0 0\n" for name in _COLORS)
        (folder / "paints.mtl").write_bytes(paints.encode("ascii"))
        for name, batch in self.batches.items():
            # Тени зависят от расстановки людей. Два SDF могут лежать рядом.
            prefix = "ny_" if self.new_year else ""
            filename = prefix + (f"shade_{scene}.obj" if name == "shade" else f"{name}.obj")
            batch.write(name, folder, source, filename)
            visual = ET.SubElement(link, "visual", name=f"interior_{name}")
            mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
            ET.SubElement(mesh, "uri").text = f"interior/{filename}"
            if name in _COLORS:
                _paint(visual, name)
            elif name == "shade":
                ET.SubElement(visual, "transparency").text = "0.15"


def _rgb(name):
    return " ".join(f"{n / 255:.4f}" for n in bytes.fromhex(_COLORS[name]))


def _paint(visual, name):
    rgb = _rgb(name) + " 1"
    material = ET.SubElement(visual, "material")
    for kind in ("ambient", "diffuse"):
        ET.SubElement(material, kind).text = rgb
    if name == "lamp":
        ET.SubElement(material, "emissive").text = "1 0.97 0.88 1"
    elif name == "candle":
        ET.SubElement(material, "emissive").text = "1 0.56 0.10 1"
    elif name == "ice":
        ET.SubElement(material, "emissive").text = "0.36 0.72 1 1"

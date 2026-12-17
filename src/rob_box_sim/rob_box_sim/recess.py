"""Сценарий перемены. План этажа и личности те же, что для неподвижной сцены."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import replace

from rob_box_sim.geometry2d import ROBOT_FOOTPRINT

from rob_box_sim import building_floor as bf
from rob_box_sim import stage_activity, stage_mesh, stage_people

# Студенты уже встали перед первым рядом. Места в столовой и библиотеке
# разные, иначе первый пришедший навсегда перекроет цель следующего.
# Старт, место, цель в координатах building, задержка (с), скорость (м/с).
TRIPS = {
    "person_aud_101_2": ((6.4, 3.0), "canteen", (6.7, -3.1), 3.0, 1.02),
    "person_aud_101_3": ((7.6, 3.0), "library", (20.1, -3.5), 3.4, 1.14),
    "person_aud_101_4": ((8.8, 3.0), "canteen", (9.0, -3.1), 4.1, 0.96),
    "person_aud_102_2": ((14.4, 3.1), "canteen", (11.4, -3.1), 3.1, 1.12),
    "person_aud_102_3": ((15.8, 3.1), "library", (22.0, -2.3), 4.0, 1.05),
}


def standing(figures):
    return [
        replace(f, x=TRIPS[f.name][0][0], y=TRIPS[f.name][0][1], yaw=-math.pi / 2, sits=False) if f.name in TRIPS else f
        for f in figures
    ]


def _grid(boxes):
    """Участок западного крыла. Шаг 10 см, расширение на описанный радиус человека и запас."""
    x0, y0, width, height = 4, -5, 201, 101
    rows = [bytearray(b"." * width) for _ in range(height)]
    for b in boxes:
        radius = math.hypot(b.sx, b.sy) / 2 + 0.38
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        for j in range(max(0, int((b.cy - y0 - radius) * 10)), min(height, int((b.cy - y0 + radius) * 10) + 1)):
            dy = y0 + j / 10 - b.cy
            for i in range(max(0, int((b.cx - x0 - radius) * 10)), min(width, int((b.cx - x0 + radius) * 10) + 1)):
                dx = x0 + i / 10 - b.cx
                u = max(0, abs(c * dx + s * dy) - b.sx / 2)
                v = max(0, abs(c * dy - s * dx) - b.sy / 2)
                if math.hypot(u, v) < 0.38:
                    rows[j][i] = ord("#")
    return f"{x0} {y0} {width} {height}\n" + "\n".join(row.decode() for row in rows)


def scene(figures):
    plugin = ET.Element("plugin", name="rob_box::Recess", filename="librob_box_recess.so")
    boxes = bf.floor_boxes() + [f.box for f in figures if f.name not in TRIPS]
    ET.SubElement(plugin, "grid").text = _grid(boxes)
    fp = ROBOT_FOOTPRINT
    ET.SubElement(plugin, "robot").text = f"{max(-fp.x_min, fp.x_max)} {max(-fp.y_min, fp.y_max)}"
    for f in figures:
        if f.name in TRIPS:
            start, room, goal, delay, speed = TRIPS[f.name]
            ET.SubElement(plugin, "student", name=f.name, to=room).text = " ".join(
                map(str, (*start, *goal, delay, speed, f.scale))
            )
    return plugin


def _student(world, f):
    # Отдельные модели позволяют переносить коллизию корпуса и сгибать
    # конечности в одном тике физики без силовых приводов.
    model = ET.fromstring(stage_people.figure_model(f))
    world.append(model)
    link = model.find("link")
    link.remove(link.find("visual[@name='hands']"))
    link.find("visual[@name='clothes']/geometry/mesh/uri").text = f"people/{f.name}_torso.obj"
    for side in ("l", "r"):
        for part in ("arm", "shin", "thigh"):
            name = f"{f.name}_{part}_{side}"
            limb = ET.SubElement(world, "model", name=name)
            ET.SubElement(limb, "static").text = "true"
            ET.SubElement(limb, "pose").text = model.findtext("pose")
            segment = ET.SubElement(limb, "link", name="body")
            for mesh in (part, "hand") if part == "arm" else (part,):
                segment.append(ET.fromstring(stage_people._mesh(mesh, f"{f.name}_{mesh}_{side}", f.scale, 0)))


def populate(text, figures, folder):
    root = ET.fromstring(text)
    world = root.find("world")
    if world.get("name") != "building" or world.find("model[@name='building_walls']") is None:
        raise ValueError("--recess требует мир building")
    plugin = scene(figures)
    world.append(plugin)
    for f in figures:
        if f.name in TRIPS:
            stage_mesh.walking_parts(folder, f)
            _student(world, f)
        else:
            stage_activity.add(world, plugin, folder, f)
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"

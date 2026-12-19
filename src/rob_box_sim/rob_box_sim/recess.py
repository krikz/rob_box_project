"""Сценарий перемены. План этажа и личности те же, что для неподвижной сцены.

Гости (сценарий «гид», #6270) - двое с улицы: входят из тамбура, ждут в холле у входа и идут за роботом по его следу,
когда он, подъехав к ним ближе ``guide::engage`` (4 м), отъезжает. Робота, едущего на них, пропускают - отходят с его
полосы. Простоявшего у них ``guide::release`` (3 мин) считают концом экскурсии и остаются на месте. Команды гостям
- тема Gazebo ``/rob_box/guests``, строка ``enter`` | ``wait`` | ``follow`` | ``stay`` | ``reset``, всем сразу или одному
по имени (отставший)::

    ign topic -t /rob_box/guests -m ignition.msgs.StringMsg -p 'data: "reset"'
    ign topic -t /rob_box/guests -m ignition.msgs.StringMsg -p 'data: "stay person_guest_2"'

``reset`` возвращает гостей в тамбур, войдут через свою задержку; ``enter`` - войти сейчас; ``wait`` - снова ждать
робота там, где стоят. Движение и правила - ``src/recess.hpp`` (``visit``), проверка - ``tests/unit/sim/guests.cpp``.
"""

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

# Старт в тамбуре, место ожидания в холле (координаты мира), задержка входа (с), скорость (м/с), отставание по следу
# робота (м). Места - сбоку от прохода «вход - холл» (HALL_PATHS) и дальше guide::engage от старта стенда (0; 0):
# робот должен сам подъехать к гостям. Друг за другом: второй на 0,8 м дальше первого по следу. С 1,6 м развернувшийся
# робот видит лицо: верх кадра камеры (наклон 15°) на этом расстоянии выше 1,7 м.
GUESTS = {
    "person_guest_1": ((-7.3, 0.4), (-4.6, 1.5), 20.0, 1.25, 1.6),
    "person_guest_2": ((-7.3, -0.4), (-4.9, 2.3), 21.0, 1.2, 2.4),
}
#: Портрет, комплект одежды и рост гостя. Лица - из свободных ячеек faces.png, у жителей этажа их нет.
GUEST_CAST = {
    "person_guest_1": (stage_mesh.GUEST_PORTRAITS[0], "cardigan", 1.66),
    "person_guest_2": (stage_mesh.GUEST_PORTRAITS[1], "plaid", 1.86),
}


def standing(figures):
    return [
        replace(f, x=TRIPS[f.name][0][0], y=TRIPS[f.name][0][1], yaw=-math.pi / 2, sits=False) if f.name in TRIPS else f
        for f in figures
    ]


def guest_figures():
    """Гости в тамбуре, лицом в холл."""
    figures = []
    for name, (start, _place, _delay, _speed, _gap) in GUESTS.items():
        portrait, outfit, height = GUEST_CAST[name]
        figures.append(
            stage_people.Figure(
                name, "hall", "гость", start[0], start[1], 0.0, height, stage_mesh.OUTFIT_NAMES.index(outfit), False, portrait
            )
        )
    return figures


def walking(figure) -> bool:
    """Фигура ходит сама (студент перемены или гость): у неё отдельные модели конечностей."""
    return figure.name in TRIPS or figure.name in GUESTS


def _grid(boxes, whole_floor=False):
    """Участок западного крыла, с гостями - весь этаж с тамбуром. Шаг 10 см, расширение на описанный радиус человека
    и запас."""
    x0, y0, width, height = (bf.VESTIBULE_X0, -bf.Y_OUT, 601, 151) if whole_floor else (4, -5, 201, 101)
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
    boxes = bf.floor_boxes() + [f.box for f in figures if not walking(f)]
    guests = [f for f in figures if f.name in GUESTS]
    ET.SubElement(plugin, "grid").text = _grid(boxes, whole_floor=bool(guests))
    fp = ROBOT_FOOTPRINT
    ET.SubElement(plugin, "robot").text = f"{max(-fp.x_min, fp.x_max)} {max(-fp.y_min, fp.y_max)}"
    for f in figures:
        if f.name in TRIPS:
            start, room, goal, delay, speed = TRIPS[f.name]
            ET.SubElement(plugin, "student", name=f.name, to=room).text = " ".join(
                map(str, (*start, *goal, delay, speed, f.scale))
            )
    # Плагин читает гостей после студентов: порядок тел тот же.
    for f in guests:
        start, place, delay, speed, gap = GUESTS[f.name]
        ET.SubElement(plugin, "guest", name=f.name).text = " ".join(
            map(str, (*start, *place, delay, speed, f.scale, gap))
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
        if walking(f):
            stage_mesh.walking_parts(folder, f)
            _student(world, f)
        else:
            stage_activity.add(world, plugin, folder, f)
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"

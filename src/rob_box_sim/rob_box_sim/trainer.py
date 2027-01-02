"""Сцена «робот-тренер»: новогодний холл этажа, трое приседают, робот стоит перед ними и смотрит.

Просьба Шифу 31.12.2026: «робот-тренер в симуляторе… пусть манекены приседают, а робот считает и следит за качеством».

    python3 -m rob_box_sim.trainer --world src/rob_box_sim/worlds/building.sdf \\
        --out src/rob_box_sim/worlds/local/trainer/hall_trainer.sdf

Пишет мир и рядом ``people/`` и ``interior/`` — переносить вместе. Робота ставить в :data:`ROBOT`: ``SIM_SPAWN_X``,
``_Y`` и ``_YAW`` команда печатает сама. Приседают они по слову тренера, тема Gazebo ``/rob_box/trainees``
(``src/trainer.cpp``)::

    gz topic -t /rob_box/trainees -m gz.msgs.StringMsg -p 'data: "start"'
    gz topic -t /rob_box/trainees -m gz.msgs.StringMsg -p 'data: "deeper trainee_2"'

Стоят к роботу боком: глубину приседа и наклон спины видно только сбоку. И не ближе четырёх с половиной метров: камера
робота смотрит на 15° вверх, щиколотки в кадре — с четырёх, а без них не видно, как наклонена голень.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import NamedTuple, Optional

from rob_box_sim.robot_camera import CAMERA_ASPECT, CAMERA_HFOV, CAMERA_TILT, CAMERA_Z

from rob_box_sim import stage_interior, stage_mesh, stage_people

#: Где стоит робот: x, y, курс. За спинами приседающих — ёлка.
ROBOT = (-3.4, -1.82, math.radians(50))
#: Расстояние до среднего, шаг между людьми и доворот к камере от чистого «боком», м, м и рад.
AHEAD, APART, TURN = 4.7, 1.7, math.radians(18)
#: Из прежних жителей холла остаются вахтёр и человек у стенда: начальник приседает.
KEEP = ("person_hall_guard", "person_hall_reader")


class Trainee(NamedTuple):
    """Кто и как приседает. ``place`` — место в ряду, слева направо от робота; углы внизу приседа от вертикали, рад:
    голень вперёд, бедро назад, спина вперёд."""

    name: str
    place: int
    portrait: int
    outfit: str
    height: float
    period: float
    phase: float
    shin: float
    thigh: float
    lean: float


#: Первая приседает как надо, второй — мелко, третий валит спину. Услышав замечание, поправляются.
TRAINEES = (
    Trainee("trainee_1", -1, 43, "sweater", 1.68, 3.8, 0.0, 0.50, 1.66, 0.50),
    Trainee("trainee_2", 0, 0, "suit", 1.76, 3.8, 0.12, 0.30, 0.92, 0.36),
    Trainee("trainee_3", 1, 44, "plaid", 1.82, 3.8, 0.25, 0.42, 1.76, 1.30),
)


def figure(one: Trainee) -> stage_people.Figure:
    x, y, course = ROBOT
    side = -one.place * APART  # место слева от робота — это влево от его курса
    return stage_people.Figure(
        one.name,
        "hall",
        "на зарядке",
        round(x + AHEAD * math.cos(course) - side * math.sin(course), 3),
        round(y + AHEAD * math.sin(course) + side * math.cos(course), 3),
        round(course - math.pi / 2 - TURN, 4),
        one.height,
        stage_mesh.OUTFIT_NAMES.index(one.outfit),
        False,
        one.portrait,
    )


def unseen(f: stage_people.Figure) -> Optional[str]:
    """Почему робот не видит человека от щиколоток до макушки; ``None`` — видит."""
    dx, dy = f.x - ROBOT[0], f.y - ROBOT[1]
    ahead = dx * math.cos(ROBOT[2]) + dy * math.sin(ROBOT[2])
    left = dy * math.cos(ROBOT[2]) - dx * math.sin(ROBOT[2])
    half = math.atan(math.tan(CAMERA_HFOV / 2) / CAMERA_ASPECT)
    if (abs(left) + 0.75) / ahead > math.tan(CAMERA_HFOV / 2):
        return "руки не помещаются по ширине"
    if math.atan2(f.top - CAMERA_Z, ahead) > CAMERA_TILT + half:
        return "макушка выше кадра"
    if math.atan2(0.10 * f.scale - CAMERA_Z, ahead) < CAMERA_TILT - half:
        return "щиколотки ниже кадра"
    return None


def _part(world: ET.Element, f: stage_people.Figure, label: str) -> ET.Element:
    model = ET.SubElement(world, "model", name=f"{f.name}_{label}")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{f.x} {f.y} 0 0 0 {f.yaw}"
    return ET.SubElement(model, "link", name="body")


def add(world: ET.Element, plugin: ET.Element, folder: Path, one: Trainee) -> None:
    """Человек по частям: ботинки и коробка-коллизия стоят, остальное двигает ``src/trainer.cpp``."""
    f = figure(one)
    base = ET.fromstring(stage_people.figure_model(f))
    link = base.find("link")
    for name in ("clothes", "hands"):
        link.remove(link.find(f"visual[@name='{name}']"))
    head = link.find("visual[@name='head']")
    link.remove(head)
    world.append(base)

    def cloth():
        return stage_mesh._Mesh("clothes", 1536, 1024)

    def save(where, label, mesh):
        mesh.save(folder / f"{f.name}_{label}.obj")
        where.append(ET.fromstring(stage_people._mesh(label, f"{f.name}_{label}", f.scale, 0)))

    _part(world, f, "head").append(head)
    torso, feet = cloth(), cloth()
    stage_mesh._torso(torso, f.look, 0)
    save(_part(world, f, "torso"), "torso", torso)
    for side, sign in (("l", 1), ("r", -1)):
        arm, hand, shin, thigh = cloth(), stage_mesh._Portrait(f.portrait), cloth(), cloth()
        stage_mesh._arm(arm, f.look, sign, 0)
        stage_mesh._hand(hand, sign, False)
        stage_mesh._leg(shin, f.look, sign, False, thigh, feet)
        limb = _part(world, f, f"arm_{side}")
        save(limb, f"arm_{side}", arm)
        save(limb, f"hand_{side}", hand)
        save(_part(world, f, f"shin_{side}"), f"shin_{side}", shin)
        save(_part(world, f, f"thigh_{side}"), f"thigh_{side}", thigh)
    save(link, "feet", feet)
    ET.SubElement(plugin, "trainee", name=f.name).text = " ".join(
        map(str, (f.x, f.y, f.yaw, f.scale, one.period, one.phase, one.shin, one.thigh, one.lean))
    )


def build(source: Path, out: Path) -> None:
    trainees = [figure(one) for one in TRAINEES]
    problems = [f"{f.name}: {why}" for f in trainees if (why := unseen(f))]
    if problems:
        raise ValueError("; ".join(problems))
    others = [f for f in stage_people.default_figures() if f.name in KEEP]
    text = source.read_text(encoding="utf-8")
    end = text.rfind("</world>")
    text = text[:end] + "".join(map(stage_people.figure_model, others)) + text[end:]
    out.parent.mkdir(parents=True, exist_ok=True)
    text = stage_interior.decorate(text, source.parent / "interior", out, others, new_year=True)
    folder = out.parent / "people"
    stage_mesh.write_assets(source, folder, others + trainees, stage_people.REFERENCE_HEIGHT - stage_people.SIT_TOP)
    root = ET.fromstring(text)
    world = root.find("world")
    plugin = ET.Element("plugin", name="rob_box::Trainer", filename="librob_box_trainer.so")
    for one in TRAINEES:
        add(world, plugin, folder, one)
    world.append(plugin)
    ET.indent(root)
    out.write_bytes((ET.tostring(root, encoding="unicode") + "\n").encode("utf-8"))


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Новогодний холл, где робот-тренер считает приседания")
    parser.add_argument("--world", type=Path, required=True, help="исходный building.sdf")
    parser.add_argument("--out", type=Path, required=True, help="куда писать мир")
    args = parser.parse_args(argv)
    build(args.world, args.out)
    x, y, course = ROBOT
    print(f"[trainer] {args.out}; робот: SIM_SPAWN_X={x} SIM_SPAWN_Y={y} SIM_SPAWN_YAW={course:.4f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

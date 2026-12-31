"""Сцена «робот-хореограф»: пятеро танцуют клином в новогоднем холле, робот стоит перед ними и сверяет с образцом.

Просьба Шифу 31.12.2026: «а можно как хореограф ещё, например группа что танцует?»

    python3 -m rob_box_sim.dancers --world src/rob_box_sim/worlds/building.sdf \\
        --out src/rob_box_sim/worlds/local/dancers/hall_dancers.sdf

Пишет мир и рядом ``people/`` и ``interior/`` — переносить вместе. Робот стоит там же, где тренер
(:data:`trainer.ROBOT`). Танцуют по слову, тема Gazebo ``/rob_box/dancers`` (``src/dancers.cpp``): нулевая доля — на
12,5 с, с нулевой по шестнадцатую — первая, с двадцать четвёртой — все, третий меняет руку::

    gz topic -t /rob_box/dancers -m gz.msgs.StringMsg -p 'data: "music 12.5"'
    gz topic -t /rob_box/dancers -m gz.msgs.StringMsg -p 'data: "dance dancer_1 0 16"'
    gz topic -t /rob_box/dancers -m gz.msgs.StringMsg -p 'data: "dance all 24 72"'
    gz topic -t /rob_box/dancers -m gz.msgs.StringMsg -p 'data: "other dancer_3"'

Ошибки у всех свои, чтобы было кого поправлять: один отстаёт, другой путает руку, третья не дотягивает.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import NamedTuple, Optional

from rob_box_sim.interior_mesh import Interior

from rob_box_sim import stage_interior, stage_mesh, stage_people, trainer

ROBOT = trainer.ROBOT
#: Долей в минуту.
TEMPO = 104.0
BEAT = 60.0 / TEMPO


class Step(NamedTuple):
    """Поза на долю. Руки — градусы от корпуса, если смотреть спереди: 0 висит, 90 в сторону, 180 вверх, меньше нуля —
    поперёк тела. Первое число — плечо, второе — предплечье. Стопы и таз — см влево от места, ``down`` — присесть, см,
    наклон и поворот корпуса — градусы влево."""

    left: tuple[int, int]
    right: tuple[int, int]
    feet: tuple[int, int] = (0, 0)
    sway: int = 0
    down: int = 0
    lean: int = 0
    turn: int = 0


HIP = (42, -54)
#: Танец, свой: шестнадцать долей. Левая и правая здесь — самого танцора.
DANCE = (
    Step(HIP, (138, 142), (0, -28), sway=-15, down=2, lean=-7, turn=8),
    Step((16, 30), (16, 30), down=6),
    Step((138, 142), HIP, (28, 0), sway=15, down=2, lean=7, turn=-8),
    Step((16, 30), (16, 30), down=6),
    Step(HIP, (90, 90), sway=-5, down=2, turn=10),
    Step((90, 90), (90, 90), down=1),
    Step((90, 178), (90, 178), (14, -14), down=11),
    Step((154, 160), (154, 160), (14, -14)),
    Step((128, 130), (50, 52), (14, -14), sway=-9, down=6, lean=-10),
    Step((50, 52), (128, 130), (14, -14), sway=9, down=6, lean=10),
    Step((90, 4), (90, 178), (14, -14), sway=6, down=3),
    Step((90, 178), (90, 4), (14, -14), sway=-6, down=3),
    Step(HIP, HIP, (14, -14), sway=-10, down=5, lean=6),
    Step(HIP, HIP, (14, -14), sway=10, down=5, lean=-6),
    Step((34, 18), (34, 18), (14, -14), down=17),
    Step((158, 166), (158, 166)),
)


class Dancer(NamedTuple):
    """Кто и где: ``ahead`` и ``left`` — от робота, м. Ошибка: отстаёт на столько долей, путает руки, поднимает их не
    до конца (1 — до конца)."""

    name: str
    ahead: float
    left: float
    portrait: int
    outfit: str
    height: float
    late: float = 0.0
    other: bool = False
    reach: float = 1.0


#: Клином: первая показывает танец, за ней по двое. Крайние двое — с ошибками, и один из средних тоже.
DANCERS = (
    Dancer("dancer_1", 4.95, 0.0, 43, "sweater", 1.70),
    Dancer("dancer_2", 5.55, 1.55, 0, "suit", 1.78, late=0.5),
    Dancer("dancer_3", 5.55, -1.55, 44, "plaid", 1.82, other=True),
    Dancer("dancer_4", 6.15, 3.05, 7, "blouse", 1.68, reach=0.62),
    Dancer("dancer_5", 6.15, -3.05, 29, "lab_coat", 1.80),
)
#: Кто из жителей холла остаётся: вахтёр. Остальное место занято.
KEEP = ("person_hall_guard",)


def figure(one: Dancer) -> stage_people.Figure:
    x, y, course = ROBOT
    facing = course + math.pi + 0.5 * math.atan2(one.left, one.ahead)  # вполоборота к роботу, как к зрителю
    return stage_people.Figure(
        one.name,
        "hall",
        "танцует",
        round(x + one.ahead * math.cos(course) - one.left * math.sin(course), 3),
        round(y + one.ahead * math.sin(course) + one.left * math.cos(course), 3),
        round(math.remainder(facing, math.tau), 4),
        one.height,
        stage_mesh.OUTFIT_NAMES.index(one.outfit),
        False,
        one.portrait,
    )


def _shade(folder: Path, source: Path, name: str) -> None:
    """Мягкая тень под человеком: без неё он висит над полом."""
    floor = Interior()
    floor.tile("shade", 0.03, 0, 0, 1.12, 1.16)
    floor.batches["shade"].write("shade", folder, source, f"{name}.obj")


def add(world: ET.Element, plugin: ET.Element, folder: Path, one: Dancer) -> None:
    """Человек по частям: на месте только коробка-коллизия, остальное двигает ``src/dancers.cpp``."""
    f = figure(one)
    base = ET.fromstring(stage_people.figure_model(f))
    link = base.find("link")
    head = link.find("visual[@name='head']")
    for visual in link.findall("visual"):
        link.remove(visual)
    world.append(base)

    def part(label: str, *meshes) -> None:
        model = ET.SubElement(world, "model", name=f"{f.name}_{label}")
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = f"{f.x} {f.y} 0 0 0 {f.yaw}"
        body = ET.SubElement(model, "link", name="body")
        for place, mesh in enumerate(meshes):
            if isinstance(mesh, ET.Element):
                body.append(mesh)
                continue
            file = f"{f.name}_{label}_{place}"
            mesh.save(folder / f"{file}.obj")
            body.append(ET.fromstring(stage_people._mesh(f"mesh_{place}", file, f.scale, 0)))

    def cloth():
        return stage_mesh._Mesh("clothes", 1536, 1024)

    part("head", head)
    torso = cloth()
    stage_mesh._torso(torso, f.look, 0)
    part("torso", torso)
    for side, sign in (("l", 1), ("r", -1)):
        upper, fore, hand = cloth(), cloth(), stage_mesh._Portrait(f.portrait)
        shin, thigh, foot = cloth(), cloth(), cloth()
        stage_mesh._arm(upper, f.look, sign, 0, fore)
        stage_mesh._hand(hand, sign, False)
        stage_mesh._leg(shin, f.look, sign, False, thigh, foot)
        part(f"upper_{side}", upper)
        part(f"fore_{side}", fore, hand)
        part(f"thigh_{side}", thigh)
        part(f"shin_{side}", shin)
        part(f"foot_{side}", foot)
    shade = ET.fromstring(stage_people._mesh("shade", "dancer_shade", f.scale, 0.007))
    ET.SubElement(shade, "transparency").text = "0.15"
    part("shade", shade)
    place = (f.x, f.y, f.yaw, round(f.scale, 4), stage_mesh.shoulder(f.look) / 1000)
    breath = round(1.3 * DANCERS.index(one), 1)  # дышат и покачиваются вразнобой
    ET.SubElement(plugin, "dancer", name=f.name).text = " ".join(
        map(str, (*place, breath, one.late, int(one.other), one.reach))
    )


def step_numbers(step: Step) -> list[float]:
    """Строка таблицы для плагина: руки, стопы, таз, присед, наклон, поворот; длины — в метрах."""
    lengths = [value / 100 for value in (*step.feet, step.sway, step.down)]
    return [*step.left, *step.right, *lengths, step.lean, step.turn]


def build(source: Path, out: Path) -> None:
    figures = [figure(one) for one in DANCERS]
    problems = [f"{f.name}: {why}" for f in figures if (why := trainer.unseen(f))]
    if problems:
        raise ValueError("; ".join(problems))
    others = [f for f in stage_people.default_figures() if f.name in KEEP]
    text = source.read_text(encoding="utf-8")
    end = text.rfind("</world>")
    text = text[:end] + "".join(map(stage_people.figure_model, others)) + text[end:]
    out.parent.mkdir(parents=True, exist_ok=True)
    interior, folder = source.parent / "interior", out.parent / "people"
    text = stage_interior.decorate(text, interior, out, others, new_year=True)
    stage_mesh.write_assets(source, folder, others + figures, stage_people.REFERENCE_HEIGHT - stage_people.SIT_TOP)
    _shade(folder, interior, "dancer_shade")
    root = ET.fromstring(text)
    world = root.find("world")
    plugin = ET.Element("plugin", name="rob_box::Dancers", filename="librob_box_dancers.so")
    ET.SubElement(plugin, "beat").text = f"{BEAT:.6f}"
    for step in DANCE:
        ET.SubElement(plugin, "step").text = " ".join(map(str, step_numbers(step)))
    for one in DANCERS:
        add(world, plugin, folder, one)
    world.append(plugin)
    ET.indent(root)
    out.write_bytes((ET.tostring(root, encoding="unicode") + "\n").encode("utf-8"))


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Новогодний холл, где робот-хореограф сверяет группу с образцом")
    parser.add_argument("--world", type=Path, required=True, help="исходный building.sdf")
    parser.add_argument("--out", type=Path, required=True, help="куда писать мир")
    args = parser.parse_args(argv)
    build(args.world, args.out)
    x, y, course = ROBOT
    print(f"[dancers] {args.out}; робот: SIM_SPAWN_X={x} SIM_SPAWN_Y={y} SIM_SPAWN_YAW={course:.4f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""SDF-мир из коробок и обратно.

``render_world`` пишет мир Gazebo Fortress: физика 1 мс, системы Physics,
UserCommands, SceneBroadcaster, Sensors (ogre2 — нужен gpu_lidar), Imu, солнце,
пол и одна статическая модель ``<world>_walls`` со звеном на каждую коробку.
Цвета коробок и пола мир может задать палитрой (``colors``, ``floor_color``): она
меняет только материал визуалов, геометрия остаётся той же. ``ambient`` и
``background`` — рассеянный свет и фон сцены для камер.

``load_world_boxes`` читает коробки из любого SDF-мира (модели, звенья,
коллизии ``<box>``; поворот только по yaw) — стенд метрик считает по ним
зазор до препятствий по истинной позе робота.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Iterable, Mapping, Optional, Sequence

from rob_box_sim.geometry2d import Box, Pose2D

WALL_COLOR = "0.7 0.7 0.7 1"
LOW_COLOR = "0.8 0.3 0.1 1"  # препятствия ниже лидара — оранжевые, чтобы видеть глазами
FLOOR_COLOR = "0.8 0.8 0.8 1"

_RGBA = re.compile(r"^(0(\.\d+)?|1(\.0+)?)( (0(\.\d+)?|1(\.0+)?)){3}$")
Palette = Optional[Mapping[str, str]]


def check_color(color: str) -> str:
    """Цвет SDF: четыре числа 0…1 через пробел (красный, зелёный, синий, непрозрачность)."""
    if not _RGBA.match(color):
        raise ValueError(f"цвет {color!r}: нужны четыре числа от 0 до 1 через пробел")
    return color


def box_color(box: Box, colors: Palette = None) -> str:
    """Цвет коробки: из палитры мира; без неё стена серая, препятствие ниже лидара — оранжевое."""
    if colors is not None and box.name in colors:
        return check_color(colors[box.name])
    return WALL_COLOR if box.height >= 0.8 else LOW_COLOR


def _f(v: float, digits: int = 3) -> str:
    """Миллиметры для размеров; для угла — 6 знаков (на 20 м от начала 1e-3 рад — уже 2 см)."""
    s = f"{v:.{digits}f}"
    return s[1:] if s.startswith("-") and float(s) == 0 else s


def _box_link(box: Box, colors: Palette = None) -> str:
    size = f"{_f(box.sx)} {_f(box.sy)} {_f(box.height)}"
    color = box_color(box, colors)
    return (
        f'      <link name="{box.name}">\n'
        f"        <pose>{_f(box.cx)} {_f(box.cy)} {_f(box.height / 2)} 0 0 {_f(box.yaw, 6)}</pose>\n"
        f'        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>\n'
        f'        <visual name="visual">\n'
        f"          <geometry><box><size>{size}</size></box></geometry>\n"
        f"          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>\n"
        f"        </visual>\n"
        f"      </link>\n"
    )


def _single_link(boxes: Sequence[Box], colors: Palette = None) -> str:
    """Все коробки — коллизии и визуалы ОДНОГО звена.

    Для карт робота (тысячи коробок): по звену на коробку Gazebo Fortress на
    песочнице не тянул — 2175 звеньев, gazebo 100 % CPU и 7 ГБ, спаунер
    diff_drive_controller упал по таймауту (замер 04.11).
    """
    parts = ['      <link name="walls">\n']
    for i, box in enumerate(boxes):
        size = f"{_f(box.sx)} {_f(box.sy)} {_f(box.height)}"
        color = box_color(box, colors)
        pose = f"<pose>{_f(box.cx)} {_f(box.cy)} {_f(box.height / 2)} 0 0 {_f(box.yaw, 6)}</pose>"
        parts.append(
            f'        <collision name="c{i}">{pose}<geometry><box><size>{size}</size></box></geometry></collision>\n'
            f'        <visual name="v{i}">{pose}<geometry><box><size>{size}</size></box></geometry>'
            f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>\n"
        )
    parts.append("      </link>\n")
    return "".join(parts)


def render_world(
    name: str,
    boxes: Sequence[Box],
    description: str,
    single_link: bool = False,
    colors: Palette = None,
    floor_color: str = FLOOR_COLOR,
    ambient: Optional[str] = None,
    background: Optional[str] = None,
) -> str:
    """Текст SDF-мира. ``description`` уходит в шапку-комментарий (без ``--``).

    ``single_link`` — все коробки в одном звене (большие миры из карты робота).
    ``colors`` — палитра: имя коробки → цвет её визуала; ``floor_color`` — цвет пола. Палитра меняет только
    материал: gpu_lidar рендерит визуалы, поэтому их размеры и места от цвета не зависят (#5682).
    ``ambient`` и ``background`` — рассеянный свет и фон сцены (``<scene>``). Солнце в мире одно и светит сверху:
    без рассеянного света стены, на которые оно не падает, в кадре камеры почти чёрные, какого бы цвета ни были.
    """
    names = [b.name for b in boxes]
    if len(set(names)) != len(names):
        raise ValueError(f"имена коробок в мире {name} повторяются")
    if "--" in description:
        raise ValueError("в XML-комментарии нельзя «--»")
    unknown = sorted(set(colors or ()) - set(names))
    if unknown:
        raise ValueError(f"палитра мира {name} называет коробки, которых нет: {', '.join(unknown[:5])}")
    check_color(floor_color)
    scene = ""
    if ambient is not None or background is not None:
        scene = "    <scene>\n"
        if ambient is not None:
            scene += f"      <ambient>{check_color(ambient)}</ambient>\n"
        if background is not None:
            scene += f"      <background>{check_color(background)}</background>\n"
        scene += "    </scene>\n\n"
    links = _single_link(boxes, colors) if single_link else "".join(_box_link(b, colors) for b in boxes)
    return f"""<?xml version="1.0"?>
<!--
{description.rstrip()}

  Файл сгенерирован: python3 -m rob_box_sim.worlds_catalog (или grid_to_sdf). Руками не править.
  Системы мира: Sensors (ogre2) нужен gpu_lidar, Imu — IMU-сенсору робота.
-->
<sdf version="1.8">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>

{scene}    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>{floor_color}</ambient><diffuse>{floor_color}</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="{name}_walls">
      <static>true</static>
{links}    </model>
  </world>
</sdf>
"""


def _pose_of(elem: ET.Element) -> tuple[Pose2D, float]:
    """(поза в плане, z) из ``<pose>x y z roll pitch yaw</pose>``; крен/тангаж должны быть 0."""
    p = elem.find("pose")
    if p is None or not (p.text or "").strip():
        return Pose2D(0.0, 0.0, 0.0), 0.0
    vals = [float(v) for v in p.text.split()]
    if len(vals) != 6:
        raise ValueError(f"pose: ждал 6 чисел, получил {p.text!r}")
    if abs(vals[3]) > 1e-6 or abs(vals[4]) > 1e-6:
        raise ValueError(f"pose с креном/тангажом не поддерживается: {p.text!r}")
    return Pose2D(vals[0], vals[1], vals[5]), vals[2]


def boxes_from_sdf(text: str) -> list[Box]:
    """Все коллизии-коробки статических и нестатических моделей мира, в мировой системе."""
    root = ET.fromstring(text)
    world = root.find("world")
    if world is None:
        raise ValueError("в SDF нет <world>")
    out: list[Box] = []
    for model in world.findall("model"):
        m_pose, m_z = _pose_of(model)
        for link in model.findall("link"):
            l_pose, l_z = _pose_of(link)
            for col in link.findall("collision"):
                size = col.find("geometry/box/size")
                if size is None:
                    continue
                c_pose, c_z = _pose_of(col)
                sx, sy, sz = (float(v) for v in size.text.split())
                p = m_pose.compose(l_pose).compose(c_pose)
                zc = m_z + l_z + c_z
                top = zc + sz / 2
                name = f"{model.get('name')}::{link.get('name')}::{col.get('name')}"
                out.append(Box(name, p.x, p.y, sx, sy, top, p.yaw))
    return out


def load_world_boxes(path: str | Path) -> list[Box]:
    return boxes_from_sdf(Path(path).read_text(encoding="utf-8"))


def gap_between(boxes: Iterable[Box], x: float, eps: float = 1e-6) -> list[float]:
    """Ширины просветов по Y в перегородке x=const (для коробок без поворота).

    Нужна тестам и сценариям: «проход 0.9 м» должен быть 0.9 м и в SDF.
    """
    spans = sorted(
        (b.cy - b.sy / 2, b.cy + b.sy / 2)
        for b in boxes
        if abs(math.sin(b.yaw)) < eps and b.cx - b.sx / 2 - eps <= x <= b.cx + b.sx / 2 + eps
    )
    gaps = []
    for (_, hi), (lo, _) in zip(spans, spans[1:]):
        if lo - hi > eps:
            gaps.append(round(lo - hi, 6))
    return gaps

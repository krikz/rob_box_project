#!/usr/bin/env python3
"""Хвост пути NavFn за увиденной стеной — по bag прогона (#4771, #6302, раздел 5 первого испытания Lyrical).

Доработка ``docker/main/nav2/navfn_refuse_unknown_tail.patch`` отказывает путь, который проходит по летальной
клетке или уходит в неизвестное (255) после клетки увиденной стены (253 или 254). Nav2 1.5.4 так путь не
проверяет и ничего об этом не пишет (``navfn_planner.cpp`` ``createPlan`` возвращает путь как есть,
``planner_server.cpp`` ``validatePath`` смотрит только на пустоту), поэтому беду видно только сверкой
``/plan`` с глобальной картой. Повтор точки Depot ``scripts/hil/repeat/run_m1_repeat.sh`` пишет оба топика
(``/plan`` и ``/global_costmap/costmap_raw``, публикация карты включена его оверлеем) — этот скрипт читает
такой bag и для каждого пути применяет то же правило, что ``NavfnPlanner::pathTailBlocked``.

Сверка с картой, ближайшей ДО пути (карта публикуется раз в секунду): возраст карты печатается. Путь
проверяется целиком, как при его создании.

    # в контейнере с ROS (rosbag2_py), например образ сима на песочнице:
    docker run --rm --network none -v <каталог прогона>:/data -v <чекаут>/scripts:/scripts:ro \\
        --entrypoint bash $HIL_SIM_IMAGE -c 'source /opt/ros/lyrical/setup.bash && \\
        python3 /scripts/hil/diagnostics/plan_tail_check.py /data/bag --events'
    # → PLAN_TAIL_SUMMARY plans=… blocked=… lethal_on_path=… unknown_after_seen_wall=… no_costmap=…
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

LETHAL = 254
SEEN_WALL = 253
UNKNOWN = 255

PLAN_TOPIC = "/plan"
COSTMAP_TOPIC = "/global_costmap/costmap_raw"


def tail_blocked(costs: Sequence[int]) -> tuple[str | None, int | None]:
    """Правило ``NavfnPlanner::pathTailBlocked``: (ветка, номер точки) или (None, None).

    Летальная клетка на пути — отказ сразу. Клетка 253/254 (не 255) — «стена увидена»; неизвестная клетка
    после неё — отказ, номер — первой такой клетки, но летальная клетка дальше по пути всё равно побеждает
    (C++ возвращает из цикла на ней). Неизвестное до первой стены разрешено: цель в ещё не обследованном.
    """
    seen_wall = False
    unknown_after_wall: int | None = None
    for index, cost in enumerate(costs):
        if cost == LETHAL:
            return "lethal_on_path", index
        if cost >= SEEN_WALL and cost != UNKNOWN:
            seen_wall = True
        elif seen_wall and cost == UNKNOWN and unknown_after_wall is None:
            unknown_after_wall = index
    if unknown_after_wall is not None:
        return "unknown_after_seen_wall", unknown_after_wall
    return None, None


def world_to_map(wx: float, wy: float, origin_x: float, origin_y: float, resolution: float, size_x: int, size_y: int):
    """``Costmap2D::worldToMap``: клетка или None вне карты."""
    if wx < origin_x or wy < origin_y:
        return None
    mx = int((wx - origin_x) / resolution)
    my = int((wy - origin_y) / resolution)
    if mx < size_x and my < size_y:
        return mx, my
    return None


def path_costs(points, grid) -> list[int]:
    """Стоимости клеток под точками пути; точки вне карты пропускаются, как в патче."""
    origin_x, origin_y, resolution, size_x, size_y, data = grid
    costs = []
    for wx, wy in points:
        cell = world_to_map(wx, wy, origin_x, origin_y, resolution, size_x, size_y)
        if cell is None:
            continue
        mx, my = cell
        costs.append(int(data[my * size_x + mx]))
    return costs


def check_plan(points, grid) -> tuple[str | None, int | None, int]:
    """(ветка, номер точки среди точек на карте, число точек на карте)."""
    costs = path_costs(points, grid)
    branch, index = tail_blocked(costs)
    return branch, index, len(costs)


def _storage_id(bag: Path) -> str:
    metadata = bag / "metadata.yaml"
    if metadata.is_file():
        for raw in metadata.read_text(encoding="utf-8", errors="replace").splitlines():
            stripped = raw.strip()
            if stripped.startswith("storage_identifier:"):
                return stripped.split(":", 1)[1].strip()
    return ""


def read_bag(bag: Path):
    """(время bag, топик, сообщение) по порядку записи. Нужен rosbag2_py (контейнер с ROS)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=_storage_id(bag)),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    wanted = [name for name in (PLAN_TOPIC, COSTMAP_TOPIC) if name in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {name: get_message(types[name]) for name in wanted}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        yield stamp * 1e-9, topic, deserialize_message(raw, classes[topic])


def scan_bag(bag: Path, events: bool) -> dict[str, int]:
    counts = {"plans": 0, "blocked": 0, "lethal_on_path": 0, "unknown_after_seen_wall": 0, "no_costmap": 0}
    grid = None
    grid_time = None
    for stamp, topic, message in read_bag(bag):
        if topic == COSTMAP_TOPIC:
            meta = message.metadata
            grid = (
                meta.origin.position.x,
                meta.origin.position.y,
                meta.resolution,
                meta.size_x,
                meta.size_y,
                bytes(message.data),
            )
            grid_time = stamp
            continue
        counts["plans"] += 1
        if grid is None:
            counts["no_costmap"] += 1
            continue
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
        branch, index, on_map = check_plan(points, grid)
        if branch is not None:
            counts["blocked"] += 1
            counts[branch] += 1
        if events:
            verdict = "blocked" if branch else "ok"
            where = f" branch={branch} index={index}" if branch else ""
            print(
                f"PLAN_TAIL t={stamp:.3f} poses={len(points)} on_map={on_map} verdict={verdict}{where} "
                f"costmap_age={stamp - grid_time:.2f}s"
            )
    return counts


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", type=Path, help="каталог bag (с metadata.yaml)")
    parser.add_argument("--events", action="store_true", help="строка PLAN_TAIL на каждый путь")
    args = parser.parse_args(argv)
    counts = scan_bag(args.bag, args.events)
    print("PLAN_TAIL_SUMMARY " + " ".join(f"{key}={value}" for key, value in counts.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())

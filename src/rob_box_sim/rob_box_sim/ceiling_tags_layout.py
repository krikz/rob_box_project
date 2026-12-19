"""Раскладка меток потолка темой для консоли площадки и шлема (#5888): ``/ceiling_tags/layout``.

Консоль не видит файлов сима, поэтому сим публикует раскладку мира ``<мир>.tags.json`` (её пишет
``stage_people --ceiling-tags``, #5877) защёлкнутой строкой ``std_msgs/String`` и повторяет раз в ``repeat_s`` (5 с),
как ``/navigation/waypoints``.

Кадр. В файле координаты мира Gazebo (``"frame": "world"``), план этажа консоль рисует в ``map``. На стенде HIL они
совпадают по построению: поза робота задаётся по истине Gazebo, карта ``l03b`` снята от начала мира. Поэтому
координаты идут как есть, а в сообщении стоят ``"frame": "map"`` и ``"source": "sim"``. На роботе раскладки пока нет:
настоящих меток нет, будут — из карты.

Запуск — ``sim.launch.py`` при ``ceiling_camera:=true``: ``python3 -m rob_box_sim.ceiling_tags_layout --world <sdf>``.
Файла раскладки рядом с миром нет — строка в журнал и выход: публиковать нечего.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

LAYOUT_TOPIC = "/ceiling_tags/layout"


def layout_path(world: str) -> Path:
    """``…/building_new_year_close.sdf`` → ``…/building_new_year_close.tags.json``."""
    path = Path(world)
    return path.with_name(path.stem + ".tags.json") if path.suffix == ".sdf" else path.with_name(path.name + ".tags.json")


def layout_message(layout: dict) -> str:
    """Раскладка мира → JSON темы: кадр ``map`` (на стенде совпадает с ``world``), источник ``sim``."""
    if layout.get("frame", "world") not in ("world", "map"):
        raise ValueError(f"кадр раскладки {layout.get('frame')!r}: ждал world или map")
    out = dict(layout)
    out["frame"] = "map"
    out["source"] = "sim"
    out["tags"] = {str(tag_id): tag for tag_id, tag in sorted(layout["tags"].items(), key=lambda item: int(item[0]))}
    return json.dumps(out, ensure_ascii=False, separators=(",", ":"))


def main(argv=None) -> int:  # pragma: no cover — нужен ROS
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--world", required=True, help="путь к .sdf мира")
    parser.add_argument("--repeat-s", type=float, default=5.0)
    args, ros_args = parser.parse_known_args(argv)
    path = layout_path(args.world)
    if not path.exists():
        print(f"[ceiling_tags_layout] раскладки {path} нет — {LAYOUT_TOPIC} не публикую", flush=True)
        return 0
    message = layout_message(json.loads(path.read_text(encoding="utf-8")))

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    from rob_box_sim.ros_exit import shutdown_rclpy

    rclpy.init(args=ros_args)
    node = Node("ceiling_tags_layout")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, LAYOUT_TOPIC, qos)
    publish = lambda: publisher.publish(String(data=message))  # noqa: E731
    publish()
    node.create_timer(args.repeat_s, publish)
    count = len(json.loads(message)["tags"])
    node.get_logger().info(f"{path.name}: {count} меток → {LAYOUT_TOPIC} (кадр map = world стенда), повтор {args.repeat_s:g} с")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

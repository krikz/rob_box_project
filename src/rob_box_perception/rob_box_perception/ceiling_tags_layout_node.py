"""Издатель раскладки меток потолка из файла (#6760): ``/ceiling_tags/layout`` на роботе.

В симе раскладку издаёт ``rob_box_sim.ceiling_tags_layout`` из файла мира. На роботе файл снимает сам робот
(``ceiling_tags_survey_node``) в кадре ``map`` своей карты; эта нода отдаёт его консоли и шлему (#5888) и
``ceiling_relocalization_node`` (#5896) — так же, как сим: защёлкнутая строка ``std_msgs/String``, повтор раз в
``repeat_s`` (5 с). Файла нет или в нём нет меток — строка в журнал и выход: публиковать нечего.

Запуск: ``python3 -m rob_box_perception.ceiling_tags_layout_node --ros-args -p layout_file:=<карта>.tags.json``.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Optional

from rob_box_perception.ceiling_relocalization import parse_layout
from rob_box_perception.ros_exit import shutdown_rclpy

LAYOUT_TOPIC = "/ceiling_tags/layout"


def layout_message(layout: dict) -> str:
    """Раскладка из файла → JSON темы: только кадр ``map``, метки по номеру, без пробелов.

    Кадр не ``map`` или меток нет — ``ValueError``: такую раскладку потребители всё равно отбросят.
    """
    if layout.get("frame") != "map":
        raise ValueError(f"кадр раскладки {layout.get('frame')!r}: на роботе нужен map")
    raw = layout.get("tags")
    if not isinstance(raw, dict) or not raw:
        raise ValueError("в раскладке нет меток")
    out = dict(layout)
    out["tags"] = {str(tag_id): tag for tag_id, tag in sorted(raw.items(), key=lambda item: int(item[0]))}
    message = json.dumps(out, ensure_ascii=False, separators=(",", ":"))
    tags, _frame = parse_layout(message)
    if len(tags) != len(raw):
        raise ValueError(f"в раскладке {len(raw) - len(tags)} меток без x/y")
    return message


def load_message(path: Path) -> str:
    return layout_message(json.loads(path.read_text(encoding="utf-8")))


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(args=argv)
    node = Node("ceiling_tags_layout")
    path = Path(str(node.declare_parameter("layout_file", "").value))
    repeat_s = float(node.declare_parameter("repeat_s", 5.0).value)
    try:
        message = load_message(path) if path.name else None
    except (OSError, ValueError) as error:
        node.get_logger().warning(f"раскладка {path}: {error} — {LAYOUT_TOPIC} не публикую")
        message = None
    if message is None:
        if not path.name:
            node.get_logger().info(f"файла раскладки нет (layout_file пуст) — {LAYOUT_TOPIC} не публикую")
        node.destroy_node()
        shutdown_rclpy(rclpy)
        return 0
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, LAYOUT_TOPIC, qos)

    def publish() -> None:
        publisher.publish(String(data=message))

    publish()
    node.create_timer(repeat_s, publish)
    count = len(json.loads(message)["tags"])
    node.get_logger().info(f"{path.name}: {count} меток → {LAYOUT_TOPIC} (кадр map), повтор {repeat_s:g} с")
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

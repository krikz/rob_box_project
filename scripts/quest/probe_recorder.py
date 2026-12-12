#!/usr/bin/env python3
"""Запись тем с отметками времени для пробы Э1 (docs/runbooks/quest-site-probe.md, раздел 4).

Работает в контейнере на Main Pi, где есть rclpy, geometry_msgs и sensor_msgs (контейнер nav2).
Запускает его scripts/quest/probe_record.sh; руками:

    python3 probe_recorder.py <файл.csv> <секунд>

Узел только слушает. На каждое сообщение пишет строку: время часов платы, тема, два числа (что это за числа —
в probe_stop_times.TOPICS). Время берётся по часам платы в момент прихода сообщения: у Twist метки времени нет.
Файл probe_stop_times.py должен лежать рядом: в нём список тем и колёс, он же разбирает запись.
"""

from __future__ import annotations

import csv
import sys
import time

from probe_stop_times import HEADER, JOINTS, LEFT_WHEELS, RIGHT_WHEELS, TOPICS

#: Раз в столько секунд запись сбрасывается на диск: её можно забрать, не останавливая рекордер.
FLUSH_PERIOD_S = 1.0
#: Очередь подписки. Самая частая тема — /joint_states, 50 Гц: запас на четыре секунды простоя узла.
QUEUE_DEPTH = 200


def twist_values(message) -> tuple[float, float]:
    """geometry_msgs/Twist -> (linear.x, angular.z)."""
    return float(message.linear.x), float(message.angular.z)


def joints_values(message) -> tuple[float, float] | None:
    """sensor_msgs/JointState -> скорость (левый борт, правый борт), рад/с.

    Из колёс борта берётся то, что вращается быстрее: одно застрявшее колесо не должно скрыть, что второе едет.
    None — в сообщении нет скоростей колёс (другой издатель /joint_states или пустой массив velocity).
    """
    speeds = dict(zip(message.name, message.velocity))
    left = [float(speeds[name]) for name in LEFT_WHEELS if name in speeds]
    right = [float(speeds[name]) for name in RIGHT_WHEELS if name in speeds]
    if not left and not right:
        return None
    return max(left, key=abs, default=0.0), max(right, key=abs, default=0.0)


def format_row(moment: float, topic: str, values: tuple[float, float]) -> tuple[str, str, str, str]:
    return f"{moment:.6f}", topic, f"{values[0]:.5f}", f"{values[1]:.5f}"


def record(target: str, seconds: float) -> dict[str, int]:
    # rclpy и типы сообщений есть только в контейнере робота: импорт здесь, чтобы разбор значений выше
    # проверялся тестами без ROS.
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    # BEST_EFFORT и VOLATILE совместимы с любым издателем: рекордеру всё равно, как тему объявил её хозяин.
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=QUEUE_DEPTH,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    rclpy.init()
    node = Node("quest_probe_recorder")
    counts = {topic: 0 for topic in TOPICS}
    with open(target, "w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(HEADER)

        def subscribe(topic: str, message_type, values_of) -> None:
            def on_message(message) -> None:
                values = values_of(message)
                if values is None:
                    return
                writer.writerow(format_row(time.time(), topic, values))
                counts[topic] += 1

            node.create_subscription(message_type, topic, on_message, qos)

        for topic, (kind, _) in TOPICS.items():
            if kind == JOINTS:
                subscribe(topic, JointState, joints_values)
            else:
                subscribe(topic, Twist, twist_values)
        output.flush()
        print(f"RECORDER пишет {target} на {seconds:g} с; темы: {list(TOPICS)}", flush=True)
        deadline = time.monotonic() + seconds
        next_flush = time.monotonic() + FLUSH_PERIOD_S
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if time.monotonic() >= next_flush:
                    output.flush()
                    next_flush = time.monotonic() + FLUSH_PERIOD_S
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    print(f"RECORDER закончил: {counts}", flush=True)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return counts


def main(arguments: list[str] | None = None) -> int:
    arguments = sys.argv[1:] if arguments is None else arguments
    if len(arguments) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    record(arguments[0], float(arguments[1]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

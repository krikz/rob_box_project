"""Контур корпуса БЕЗ ``footprint_padding`` для поведений Nav2: Spin, BackUp, DriveOnHeading (#6302).

Зачем. ``behavior_server`` проверяет столкновение поведений по контуру из темы ``local_footprint_topic``. Штатно это
``local_costmap/published_footprint`` — контур карты, то есть уже с ``footprint_padding`` 0.03, как у DWB. В тупике DWB
подводит корпус к стене на 5–8 см, и проверка с запасом 3 см на клетках 5 см начинается с текущей позы: отказ
«Collision Ahead» в любую сторону, отъезд, отъезд вперёд и разворот не трогаются с места (стенд 20.12, кадры карты:
заперто 51 из 72 пробных движений с запасом, 18 из 72 без него). Сим ``dead_end``, 3+3 прогона (20.12.2026):
``turn_out`` 0/3 с запасом против 3/3 без него, простоев «Failed to make progress» 3×30 с — 2 из 3 против 0.

Карта и контроллер свой запас сохраняют: голый контур получают только поведения. Включает его
``NAV2_BEHAVIOR_BARE_FOOTPRINT=true`` (``start_nav2_direct.sh``): скрипт публикует контур, а ``behavior_server``
получает ``-p local_footprint_topic:=behavior_footprint``. ``false`` — как до 20.12: контур карты.

Контур берётся из тех же файлов параметров, что у узлов Nav2 (``nav2_params.yaml`` и оверлеи сима, последний
главнее), из ``local_costmap``: ``footprint``, а если он пуст — круг ``robot_radius`` из 16 точек, как
``makeFootprintFromRadius`` Nav2. Кадр — ``robot_base_frame`` той же карты.

Два режима:

* ``--print <yaml>...`` — без ROS: напечатать контур одной строкой, код 0; контур не прочитан — код 2. Так
  ``start_nav2_direct.sh`` решает, включать ли голый контур: прочитать нечего — поведения остаются на контуре карты.
* ``<yaml>... [--ros-args ...]`` — узел ``behavior_footprint``: публикует ``geometry_msgs/PolygonStamped`` в
  ``behavior_footprint`` раз в секунду. ``FootprintSubscriber`` Nav2 хранит последнее сообщение без срока годности, так
  что период нужен только поздно подписавшемуся серверу (перезапуск узла).
"""

from __future__ import annotations

import json
import math
import sys
from typing import Iterable, Optional, Sequence

#: Тема голого контура. Относительная, как ``local_costmap/published_footprint``; её же даёт
#: ``start_nav2_direct.sh`` серверу поведений.
TOPIC = "behavior_footprint"
#: Имя узла в графе ROS.
NODE_NAME = "behavior_footprint"
#: Период публикации, с.
PERIOD_S = 1.0
#: Точек круга ``robot_radius`` — как ``nav2_costmap_2d::makeFootprintFromRadius``.
RADIUS_POINTS = 16
#: Умолчания ``Costmap2DROS`` (costmap_2d_ros.cpp), если ключа нет ни в одном файле.
DEFAULT_ROBOT_RADIUS = 0.1
DEFAULT_BASE_FRAME = "base_link"
#: Код выхода ``--print``: контур не прочитан.
EXIT_NO_FOOTPRINT = 2


class FootprintNotFound(ValueError):
    """Контур из файлов параметров не прочитан."""


def _costmap_params(document: object) -> dict:
    """``local_costmap: local_costmap: ros__parameters`` одного файла (или пусто)."""
    if not isinstance(document, dict):
        return {}
    outer = document.get("local_costmap")
    if not isinstance(outer, dict):
        return {}
    inner = outer.get("local_costmap")
    if not isinstance(inner, dict):
        return {}
    params = inner.get("ros__parameters")
    return params if isinstance(params, dict) else {}


def merged_costmap_params(documents: Iterable[object]) -> dict:
    """Ключи ``local_costmap`` из файлов по порядку: последний файл главнее, как ``--params-file`` у узла."""
    merged: dict = {}
    for document in documents:
        merged.update(_costmap_params(document))
    return merged


def parse_footprint_string(value: object) -> list[tuple[float, float]]:
    """``"[[x, y], ...]"`` (или список) → точки. Пусто или ``"[]"`` → пустой список (тогда круг)."""
    if isinstance(value, str):
        text = value.strip()
        if text in ("", "[]"):
            return []
        try:
            value = json.loads(text)
        except json.JSONDecodeError as exc:
            raise FootprintNotFound(f"footprint не разобран: {value!r} ({exc.msg})") from None
    if not isinstance(value, list):
        raise FootprintNotFound(f"footprint не список точек: {value!r}")
    points = []
    for item in value:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise FootprintNotFound(f"точка footprint не пара чисел: {item!r}")
        x_value, y_value = item
        if isinstance(x_value, bool) or isinstance(y_value, bool):
            raise FootprintNotFound(f"точка footprint не пара чисел: {item!r}")
        if not isinstance(x_value, (int, float)) or not isinstance(y_value, (int, float)):
            raise FootprintNotFound(f"точка footprint не пара чисел: {item!r}")
        points.append((float(x_value), float(y_value)))
    if points and len(points) < 3:
        raise FootprintNotFound(f"в footprint меньше трёх точек: {value!r}")
    return points


def circle_footprint(radius: float) -> list[tuple[float, float]]:
    """Круг из 16 точек, как ``makeFootprintFromRadius`` Nav2."""
    if not radius > 0.0:
        raise FootprintNotFound(f"robot_radius не положительный: {radius!r}")
    angles = [index * 2.0 * math.pi / RADIUS_POINTS for index in range(RADIUS_POINTS)]
    return [(math.cos(angle) * radius, math.sin(angle) * radius) for angle in angles]


def bare_footprint(params: dict) -> tuple[list[tuple[float, float]], str]:
    """Голый контур и кадр из слитых ключей ``local_costmap``: ``footprint`` главнее ``robot_radius``, как в Nav2."""
    points = parse_footprint_string(params.get("footprint", "[]"))
    if not points:
        radius = params.get("robot_radius", DEFAULT_ROBOT_RADIUS)
        if isinstance(radius, bool) or not isinstance(radius, (int, float)):
            raise FootprintNotFound(f"robot_radius не число: {radius!r}")
        points = circle_footprint(float(radius))
    frame = params.get("robot_base_frame", DEFAULT_BASE_FRAME)
    if not isinstance(frame, str) or not frame:
        raise FootprintNotFound(f"robot_base_frame пуст: {frame!r}")
    return points, frame


def load_documents(paths: Sequence[str]) -> list[object]:
    import yaml

    documents = []
    for path in paths:
        try:
            with open(path, encoding="utf-8") as handle:
                documents.append(yaml.safe_load(handle))
        except (OSError, yaml.YAMLError) as exc:
            raise FootprintNotFound(f"{path} не прочитан: {exc}") from None
    return documents


def footprint_from_files(paths: Sequence[str]) -> tuple[list[tuple[float, float]], str]:
    if not paths:
        raise FootprintNotFound("не дано ни одного файла параметров")
    return bare_footprint(merged_costmap_params(load_documents(paths)))


def describe(points: Sequence[tuple[float, float]], frame: str) -> str:
    """Одна строка для журнала контейнера: кадр, число точек и сами точки."""
    shown = ", ".join(f"[{x_value:.4f}, {y_value:.4f}]" for x_value, y_value in points)
    return f"кадр {frame}, {len(points)} точек: [{shown}]"


def split_ros_args(argv: Sequence[str]) -> tuple[list[str], list[str]]:
    """Файлы параметров — до ``--ros-args``; всё начиная с него — rclpy."""
    if "--ros-args" in argv:
        index = list(argv).index("--ros-args")
        return list(argv[:index]), list(argv[index:])
    return list(argv), []


def run_publisher(points: Sequence[tuple[float, float]], frame: str, ros_args: Sequence[str]) -> int:
    import rclpy
    from geometry_msgs.msg import Point32, PolygonStamped
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=["behavior_footprint", *ros_args])
    node = rclpy.create_node(NODE_NAME)
    publisher = node.create_publisher(PolygonStamped, TOPIC, 1)
    message = PolygonStamped()
    message.header.frame_id = frame
    message.polygon.points = [Point32(x=float(x_value), y=float(y_value), z=0.0) for x_value, y_value in points]

    def publish() -> None:
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)

    node.get_logger().info(f"голый контур поведениям в {TOPIC}: {describe(points, frame)}")
    publish()
    node.create_timer(PERIOD_S, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGTERM от start_nav2_direct.sh (docker stop) или SIGINT: под rmw_zenoh контекст закрывается, и spin
        # бросает ExternalShutdownException — это штатная остановка, без трассы и с кодом 0.
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    print_only = bool(args) and args[0] == "--print"
    if print_only:
        args = args[1:]
    paths, ros_args = split_ros_args(args)
    try:
        points, frame = footprint_from_files(paths)
    except FootprintNotFound as exc:
        print(f"голый контур поведениям не прочитан: {exc}", file=sys.stderr)
        return EXIT_NO_FOOTPRINT
    if print_only:
        print(describe(points, frame))
        return 0
    return run_publisher(points, frame, ros_args)


if __name__ == "__main__":
    sys.exit(main())

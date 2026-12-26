"""Нода слоя карты (ADR-0169, #4369): где на активной карте стоят неподвижные предметы, которые видит камера.

Решает ``map_layer.runner`` — он без ROS; здесь темы, часы и пути к файлам.

Вход:
  ``/perception/frames``               std_msgs/String: где камера на карте и что она видит (``camera_frame``);
  ``/rtabmap/info``                    rtabmap_msgs/Info: поза, поправка карты и пройденный путь (``rtabmap_stats``);
  ``/rtabmap/map``                     nav_msgs/OccupancyGrid, защёлкнутая: где стены и не заслоняют ли они Предмет;
  ``/rtabmap/initialpose``             позу роботу задали со стороны;
  ``/navigation/localization_guard``   std_msgs/String, защёлкнутая: живы ли одометрия и поза;
  ``/map_layer/portraits``             std_msgs/String: что облачная модель сказала о Предмете (``portraits``);
  ``/perception/read/result``          std_msgs/String: что робот прочёл перед собой (``read_text``);
  ``/perception/people/names``         std_msgs/String, защёлкнутая: имена людей — Предмету такой клички не даём;
  ``/rtabmap/rtabmap/get_parameters``  режим rtabmap: слой копит только при локализации;
  ``/maps/.active_db`` и сама база     какая карта активна (только чтение).
Выход: ``/map_layer/items`` (std_msgs/String, защёлкнутая); в ``/map_layer`` — файлы слоёв, свой у каждой карты, и
снимки предметов.
Сервисы: ``/map_layer/rename`` (rob_box_perception_msgs/RenameMapItem) — человек назвал предмет;
``/map_layer/photo`` (rob_box_perception_msgs/MapItemPhoto) — снимок предмета.

Время — часы ноды: на стенде HIL это время сима (``use_sim_time``).
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Optional

from rob_box_nav_common import localization_guard_status, map_layer_status
from rob_box_nav_common.rtabmap_stats import map_update
from rob_box_perception import camera_frame, people_names_topic, read_text
from rob_box_perception.active_map import DEFAULT_DB, DEFAULT_STATE, MAPS_ROOT, active_map
from rob_box_perception.map_layer import portraits
from rob_box_perception.map_layer.runner import MapLayerRunner
from rob_box_perception.map_layer.visibility import GridView
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.rtabmap_mode import RtabmapModeProbe
from rob_box_perception.tracking.observation_adapter import stamp_seconds
from rob_box_perception.utils.log_by_level import log_by_level

LAYER_ROOT = "/map_layer"
INFO_TOPIC = "/rtabmap/info"
GRID_TOPIC = "/rtabmap/map"
POSE_SET_TOPIC = "/rtabmap/initialpose"
MODE_SERVICE = "/rtabmap/rtabmap/get_parameters"
_TICK_SEC = 1.0
#: Втрое чаще, чем ответ о режиме устаревает (``rtabmap_mode.STALE_AFTER_S``).
_MODE_POLL_SEC = 5.0


def grid_view(message: Any) -> GridView:
    """Сетка слоя из ``nav_msgs/OccupancyGrid``. Поворота у неё нет: rtabmap кладёт сетку вдоль осей карты."""
    info = message.info
    corner = info.origin.position
    return GridView(info.resolution, corner.x, corner.y, info.width, info.height, message.data)


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from rcl_interfaces.srv import GetParameters
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rob_box_perception_msgs.srv import MapItemPhoto, RenameMapItem
    from rtabmap_msgs.msg import Info
    from std_msgs.msg import String

    rclpy.init(args=argv)
    node = Node("map_layer")
    declare = node.declare_parameter
    state_path = str(declare("maps_state", DEFAULT_STATE).value)
    default_db = str(declare("default_db", DEFAULT_DB).value)
    maps_root = str(declare("maps_root", MAPS_ROOT).value)
    layer_root = Path(str(declare("layer_root", LAYER_ROOT).value))
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, map_layer_status.TOPIC, latched)
    runner = MapLayerRunner(
        layer_root,
        lambda: active_map(state_path, default_db, maps_root),
        lambda text: publisher.publish(String(data=text)),
        log_by_level(node.get_logger()),
    )

    def now() -> float:
        return node.get_clock().now().nanoseconds / 1e9

    mode_client = node.create_client(GetParameters, MODE_SERVICE)
    rtabmap = RtabmapModeProbe(mode_client, GetParameters.Request, now, node.get_logger())

    def tick() -> None:
        at = now()
        runner.on_mode(rtabmap.mode(at), at)
        runner.tick(at)

    def filled(response: Any, outcome: Any) -> Any:
        for field, value in outcome._asdict().items():
            setattr(response, field, value)
        return response

    def rename(request: Any, response: Any) -> Any:
        return filled(response, runner.rename(request.item_id, request.class_name, request.nickname, now()))

    def photo(request: Any, response: Any) -> Any:
        return filled(response, runner.photo(request.item_id))

    def listen(kind: Any, topic: str, callback: Any, qos: Any = 10) -> None:
        node.create_subscription(kind, topic, callback, qos)

    listen(String, camera_frame.TOPIC, lambda message: runner.on_frame(message.data, now()))
    listen(Info, INFO_TOPIC, lambda message: runner.on_update(map_update(message), stamp_seconds(message)))
    listen(PoseWithCovarianceStamped, POSE_SET_TOPIC, lambda _message: runner.on_pose_set(now()))
    listen(OccupancyGrid, GRID_TOPIC, lambda message: runner.on_grid(grid_view(message)), latched)
    listen(String, localization_guard_status.TOPIC, lambda message: runner.on_guard(message.data, now()), latched)
    listen(String, portraits.TOPIC, lambda message: runner.on_portrait(message.data))
    listen(String, read_text.RESULT_TOPIC, lambda message: runner.on_reading(message.data))
    listen(String, people_names_topic.TOPIC, lambda message: runner.on_people(message.data), latched)
    node.create_service(RenameMapItem, map_layer_status.RENAME_SERVICE, rename)
    node.create_service(MapItemPhoto, map_layer_status.PHOTO_SERVICE, photo)
    node.create_timer(_MODE_POLL_SEC, rtabmap.poll)
    node.create_timer(_TICK_SEC, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        runner.stop()
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""map_layer_source.py - что слой карты рассказал последним (#4369): один слушатель на все тулы о предметах карты.

Предметы копит нода ``map_layer`` на Main и рассказывает о них защёлкнутой темой: меняется слой редко, а последнее
сообщение приходит и опоздавшему, поэтому подписка постоянная.
"""

from __future__ import annotations

from typing import Any, Dict, Optional

from rob_box_nav_common import map_layer_status


class MapLayerSource:
    """Последнее сообщение слоя карты; ничего не пришло - ``None``."""

    def __init__(self, node: Any) -> None:
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415 - только в рантайме ноды
        from std_msgs.msg import String  # noqa: PLC0415

        self._node = node
        self._layer: Optional[Dict[str, Any]] = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, map_layer_status.TOPIC, self.on_layer, qos)

    def on_layer(self, message: Any) -> None:
        """Сообщение слоя карты. Чужого формата - остаётся прежнее."""
        layer = map_layer_status.parse(message.data)
        if layer is None:
            self._node.get_logger().warning(f"{map_layer_status.TOPIC}: сообщение чужого формата")
            return
        self._layer = layer

    def __call__(self) -> Optional[Dict[str, Any]]:
        return self._layer

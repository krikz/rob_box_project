"""Срок жизни меток дальномеров в глобальной карте Nav2 (#6972).

Зачем. Дальномер у пола видит на 1.3 м. Метку поддона в глобальной карте стирает только луч, который прошёл через это
место насквозь, а робот, объехавший поддон, туда больше не смотрит. Поддон увезли — метка осталась, и робот обходит
пустое место до перезапуска Nav2 (сим 23.12.2026: 58 клеток, крюк 1.1 м). Лидар её не сотрёт: он выше, и слой у
дальномеров свой. В локальной карте этого нет, она едет вместе с роботом.

Раз в ``PERIOD_S`` узел просит глобальную карту забыть слой ``LAYER`` везде, кроме квадрата ``KEEP_M`` вокруг робота:
внутри него метку проверяют сами датчики, снаружи её проверить некому.

* ``PERIOD_S``: 180 с — это 27 м пути на 0.15 м/с, длинный низкий ряд робот успевает обойти и не вернуться к нему.
  Проход, закрытый унесённым предметом совсем, открывается раньше: планировщик отказал — дерево поведения чистит карту.
* ``KEEP_M``: датчик стоит в 0.31 м от центра робота и видит на 1.3 м, в обе стороны — 3.22 м.

Запускает ``start_nav2_direct.sh`` вместе с ``/config/nav2/tof.yaml`` (``TOF_SENSORS``). Без узла Nav2 едет как ехал,
только метки живут без срока.
"""

from __future__ import annotations

import sys
from typing import Optional, Sequence

NODE_NAME = "tof_forget"
#: Сервис глобальной карты «забыть всё, кроме квадрата вокруг робота».
SERVICE = "/global_costmap/clear_except_global_costmap"
#: Слой дальномеров — имя из /config/nav2/tof.yaml. Остальные слои карты узел не трогает.
LAYER = "tof_layer"
PERIOD_S = 180.0
KEEP_M = 3.3


def main(argv: Optional[Sequence[str]] = None) -> int:
    import rclpy
    from nav2_msgs.srv import ClearCostmapExceptRegion
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=[NODE_NAME, *(sys.argv[1:] if argv is None else argv)])
    node = rclpy.create_node(NODE_NAME)
    client = node.create_client(ClearCostmapExceptRegion, SERVICE)
    request = ClearCostmapExceptRegion.Request(reset_distance=KEEP_M, plugins=[LAYER])

    def warn(reason: str) -> None:
        node.get_logger().warning(f"старые метки дальномеров остались в карте: {reason}; повтор через {PERIOD_S:.0f} с")

    def check(future) -> None:
        if future.exception() is not None:
            warn(f"{SERVICE} не ответил ({future.exception()})")
        elif not future.result().success:
            warn("карта отказала, причина — в журнале global_costmap")

    def forget() -> None:
        if client.service_is_ready():
            client.call_async(request).add_done_callback(check)
        else:
            warn(f"нет сервиса {SERVICE}")

    node.create_timer(PERIOD_S, forget)
    node.get_logger().info(f"раз в {PERIOD_S:.0f} с забываю {LAYER} дальше квадрата {KEEP_M} м вокруг робота")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Штатная остановка (stop_nodes в start_nav2_direct.sh): под rmw_zenoh spin бросает ExternalShutdownException.
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

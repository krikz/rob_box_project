#!/usr/bin/env python3
"""
node_monitor.py - ROS2 Node Availability Monitor.

Мониторинг доступности ROS2 нод в реальном времени.
Список активных нод берётся из графа ROS самой ноды-владельца.

Команду ``ros2 node list`` монитор не запускает (#5516, #5242). Она стартовала каждые
5 секунд: новый процесс Python на Main Pi, исполнитель ноды стоит до ответа команды (до 2 с),
а демон ros2cli из-за этих запросов не выходит по своему сроку простоя (2 часа).
Сломанный демон (``!rclpy.ok()``, #2703 п.1) при этом оставлял монитор без списка.
"""

import time
from typing import Dict, Iterable, List, Optional, Tuple, TYPE_CHECKING

if TYPE_CHECKING:  # rclpy нужен только для аннотаций: монитор тестируется без ROS
    from rclpy.node import Node

#: Нода диалога: после PR-15 (#3711, v1 удалён) и #4354 A5 она одна, ``/dialog_node``.
DIALOG_NODE = '/dialog_node'

#: Стенд HIL (#5551): ``scripts/hil/hil.sh on`` останавливает драйверы камеры и лидара, их данные даёт симулятор.
#: Ожидаемая нода жива, если в графе есть она сама или любой её заменитель. Без этого на стенде здоровье -
#: «DEGRADED: Упавшие ноды: /camera/camera, /lslidar_driver_node», и модель честно говорит «камера сбоит»
#: (стенд 17.12.2026 21:15Z). Кадры OAK-D в HIL - декодер JPEG сима на Vision
#: (``scripts/hil/vision/camera_decoder.py``), скан - мост Gazebo на песочнице (``sim.launch.py``, ``bridge_hil``:
#: ``parameter_bridge`` без имени). В бою заменителей в графе нет - поведение прежнее.
HIL_SUBSTITUTES: Dict[str, Tuple[str, ...]] = {
    '/camera/camera': ('/hil_camera_decoder',),
    '/lslidar_driver_node': ('/ros_gz_bridge',),
}


def full_node_names(names_and_namespaces: Iterable[Tuple[str, str]]) -> List[str]:
    """
    Полные имена нод, как их печатает ``ros2 node list``.

    ``[('camera', '/camera'), ('dialog_node', '/')]`` ->
    ``['/camera/camera', '/dialog_node']``. Формула та же, что в ``ros2node.api.get_node_names``.
    """
    return [
        namespace + ('' if namespace.endswith('/') else '/') + name
        for name, namespace in names_and_namespaces
    ]


class NodeAvailabilityMonitor:
    """
    Мониторинг доступности ROS2 нод.

    Периодически проверяет список активных нод и сравнивает
    с ожидаемым списком критичных нод системы.

    Attributes
    ----------
    node : Node
        ROS2 нода для логирования
    expected_nodes : List[str]
        Список ожидаемых критичных нод
    node_status : Dict[str, Dict]
        Словарь со статусами нод

    """

    def __init__(
        self,
        node: 'Node',
        expected_nodes: Optional[List[str]] = None,
        substitutes: Optional[Dict[str, Tuple[str, ...]]] = None,
    ):
        """
        Инициализация монитора.

        Parameters
        ----------
        node : Node
            ROS2 нода для логирования
        expected_nodes : List[str], optional
            Список ожидаемых нод (опционально)
        substitutes : Dict[str, Tuple[str, ...]], optional
            Заменители ожидаемых нод (по умолчанию :data:`HIL_SUBSTITUTES`)

        """
        self.node = node
        self.expected_nodes = list(expected_nodes) if expected_nodes is not None else [
            '/audio_node',
            '/stt_node',
            '/tts_node',
            DIALOG_NODE,
            '/context_aggregator',
            # OAK-D camera node (oak-d container, namespace /camera)
            '/camera/camera',
            '/lslidar_driver_node',  # LS LiDAR driver node (lslidar container)
            # RTAB-Map SLAM node (rtabmap container, namespaced)
            '/rtabmap/rtabmap',
        ]
        self.substitutes: Dict[str, Tuple[str, ...]] = dict(
            HIL_SUBSTITUTES if substitutes is None else substitutes
        )
        self.node_status: Dict[str, Dict] = {}

        # Периодическая проверка (каждые 5 секунд)
        self.check_timer = self.node.create_timer(5.0, self.check_nodes)

        self.node.get_logger().info(
            f'📡 Node Monitor: отслеживаем {len(self.expected_nodes)} нод'
        )

    def check_nodes(self):
        """
        Проверить доступность всех ожидаемых нод.

        Граф читается у ноды-владельца (``get_node_names_and_namespaces``): это тот же
        источник, из которого отвечает демон ros2cli. Вызов не блокирует исполнитель
        и не создаёт процессов.
        """
        try:
            active_nodes = set(full_node_names(self.node.get_node_names_and_namespaces()))
        except Exception as e:
            # rclpy бросает разное; сбой чтения графа не меняет прошлых статусов
            self.node.get_logger().error(f'❌ Ошибка проверки нод: {e}')
            return

        for expected_node in self.expected_nodes:
            if self._alive(expected_node, active_nodes):
                # Нода активна
                prev_status = (
                    self.node_status.get(expected_node, {}).get('status')
                )
                if prev_status != 'active':
                    self.node.get_logger().info(
                        f'✅ Нода восстановлена: {expected_node}'
                    )

                self.node_status[expected_node] = {
                    'status': 'active', 'last_seen': time.time()}
            else:
                # Нода отсутствует
                if expected_node not in self.node_status:
                    # Первая проверка - нода missing
                    self.node_status[expected_node] = {
                        'status': 'missing', 'last_seen': None
                    }
                    self.node.get_logger().warning(
                        f'⚠️ Нода не найдена: {expected_node}'
                    )
                elif self.node_status[expected_node]['status'] == 'active':
                    # Нода была активна, теперь пропала
                    self.node_status[expected_node]['status'] = 'failed'
                    self.node.get_logger().error(
                        f'❌ Нода упала: {expected_node}'
                    )

    def _alive(self, expected_node: str, active_nodes: set) -> bool:
        """Нода в графе - или её работу делает заменитель (стенд HIL, :data:`HIL_SUBSTITUTES`)."""
        if expected_node in active_nodes:
            return True
        return any(name in active_nodes for name in self.substitutes.get(expected_node, ()))

    def get_active_nodes(self) -> List[str]:
        """
        Получить список активных нод.

        Returns
        -------
        List[str]
            Список названий активных нод

        """
        return [
            node for node, status in self.node_status.items()
            if status['status'] == 'active'
        ]

    def get_failed_nodes(self) -> List[str]:
        """
        Получить список упавших нод.

        Returns
        -------
        List[str]
            Список названий упавших нод

        """
        return [
            node for node, status in self.node_status.items()
            if status['status'] == 'failed'
        ]

    def get_missing_nodes(self) -> List[str]:
        """
        Получить список отсутствующих нод.

        Returns
        -------
        List[str]
            Список названий отсутствующих нод

        """
        return [
            node for node, status in self.node_status.items()
            if status['status'] == 'missing'
        ]

    def get_status_summary(self) -> Dict:
        """
        Получить сводку статусов нод.

        Returns
        -------
        Dict
            Словарь со статистикой

        """
        active = self.get_active_nodes()
        failed = self.get_failed_nodes()
        missing = self.get_missing_nodes()

        return {
            'total': len(self.expected_nodes),
            'active': len(active),
            'failed': len(failed),
            'missing': len(missing),
            'active_list': active,
            'failed_list': failed,
            'missing_list': missing,
        }

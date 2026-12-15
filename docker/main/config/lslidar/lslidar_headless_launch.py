#!/usr/bin/python3
# LSLIDAR N10 Headless Launch - без RViz2 для Vision Pi
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode

import os

def generate_launch_description():
    """
    Headless launch для LSLIDAR N10
    Только драйвер, без визуализации RViz2
    Использует кастомный конфиг; порт - из окружения (#5677)
    """
    # Используем наш кастомный конфиг вместо стандартного
    driver_dir = '/config/lslidar/lsx10_custom.yaml'
    # Порт лидара находит start_lslidar.sh по USB-номеру адаптера и передаёт сюда. В yaml ключа serial_port_
    # нет нарочно: один источник - не о чем спорить двум файлам параметров.
    serial_port = os.environ.get('LSLIDAR_SERIAL_PORT', '').strip() or '/dev/ttyACM0'

    driver_node = LifecycleNode(
        package='lslidar_driver',
        executable='lslidar_driver_node',
        name='lslidar_driver_node',
        output='screen',
        emulate_tty=True,
        namespace='',
        parameters=[driver_dir, {'serial_port_': serial_port}],
    )

    return LaunchDescription([
        driver_node,
    ])

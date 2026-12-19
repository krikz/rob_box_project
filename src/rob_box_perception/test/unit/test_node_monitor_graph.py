"""``NodeAvailabilityMonitor`` читает граф ROS у своей ноды (#5516, #5242).

До правки монитор каждые 5 секунд запускал ``subprocess.run(['ros2', 'node', 'list'],
timeout=2.0)``: процесс Python на Main Pi, исполнитель ``context_aggregator`` стоит до ответа
команды, демон ros2cli не выходит по сроку простоя, а при сломанном демоне (``!rclpy.ok()``,
#2703 п.1) список не приходит.

Без ROS: ``rclpy`` монитору нужен только для аннотаций.

Запуск:
    python -m pytest src/rob_box_perception/test/unit/test_node_monitor_graph.py -v -o addopts=""
"""

from __future__ import annotations

import importlib
import subprocess
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

node_monitor = importlib.import_module('rob_box_perception.utils.node_monitor')

#: Граф, каким его отдаёт ``Node.get_node_names_and_namespaces()``: (имя, пространство имён).
_GRAPH = [
    ('audio_node', '/'),
    ('stt_node', '/'),
    ('tts_node', '/'),
    ('dialog_node', '/'),
    ('context_aggregator', '/'),
    ('camera', '/camera'),
    ('lslidar_driver_node', '/'),
    ('rtabmap', '/rtabmap'),
    ('icp_odometry', '/rtabmap'),
]


def _monitor(graph):
    node = MagicMock()
    node.get_node_names_and_namespaces.return_value = list(graph)
    return node_monitor.NodeAvailabilityMonitor(node)


@pytest.fixture
def no_processes(monkeypatch):
    """Любой запуск процесса во время проверки - провал теста."""

    def refuse(*args, **kwargs):
        raise AssertionError(f'монитор запустил процесс: {args!r}')

    monkeypatch.setattr(subprocess, 'run', refuse)
    monkeypatch.setattr(subprocess, 'Popen', refuse)


def test_full_names_match_ros2_node_list():
    pairs = [
        ('dialog_node', '/'),
        ('camera', '/camera'),
        ('rtabmap', '/rtabmap'),
        ('deep', '/a/b/'),
    ]

    assert node_monitor.full_node_names(pairs) == [
        '/dialog_node',
        '/camera/camera',
        '/rtabmap/rtabmap',
        '/a/b/deep',
    ]


def test_all_expected_nodes_are_active_from_graph(no_processes):
    monitor = _monitor(_GRAPH)

    monitor.check_nodes()

    summary = monitor.get_status_summary()
    assert summary['active'] == summary['total'] == 8
    assert summary['missing_list'] == [] and summary['failed_list'] == []
    monitor.node.get_node_names_and_namespaces.assert_called_once_with()


def test_namespace_is_part_of_the_name(no_processes):
    """``camera`` в корне и ``rtabmap`` в чужом пространстве имён - не ожидаемые ноды."""
    graph = [pair for pair in _GRAPH if pair[0] not in ('camera', 'rtabmap')]
    monitor = _monitor(graph + [('camera', '/'), ('rtabmap', '/other')])

    monitor.check_nodes()

    assert sorted(monitor.get_missing_nodes()) == ['/camera/camera', '/rtabmap/rtabmap']


def test_node_that_left_the_graph_is_failed_and_comes_back(no_processes):
    monitor = _monitor(_GRAPH)
    monitor.check_nodes()

    monitor.node.get_node_names_and_namespaces.return_value = [
        p for p in _GRAPH if p[0] != 'rtabmap'
    ]
    monitor.check_nodes()
    assert monitor.get_failed_nodes() == ['/rtabmap/rtabmap']

    monitor.node.get_node_names_and_namespaces.return_value = list(_GRAPH)
    monitor.check_nodes()
    assert monitor.get_failed_nodes() == []
    assert '/rtabmap/rtabmap' in monitor.get_active_nodes()


def test_hil_substitutes_keep_camera_and_lidar_alive(no_processes):
    """Стенд HIL: драйверы остановлены, кадры даёт декодер сима, скан - мост Gazebo - не «упавшие ноды»."""
    monitor = _monitor(_GRAPH)
    monitor.check_nodes()

    hil_graph = [pair for pair in _GRAPH if pair[0] not in ('camera', 'lslidar_driver_node')]
    monitor.node.get_node_names_and_namespaces.return_value = hil_graph + [
        ('hil_camera_decoder', '/'),
        ('ros_gz_bridge', '/'),
    ]
    monitor.check_nodes()

    summary = monitor.get_status_summary()
    assert summary['failed_list'] == [] and summary['missing_list'] == []
    assert summary['active'] == summary['total'] == 8


def test_a_stopped_driver_without_its_substitute_is_still_failed(no_processes):
    monitor = _monitor(_GRAPH)
    monitor.check_nodes()

    monitor.node.get_node_names_and_namespaces.return_value = [
        pair for pair in _GRAPH if pair[0] != 'lslidar_driver_node'
    ] + [('hil_camera_decoder', '/')]
    monitor.check_nodes()

    assert monitor.get_failed_nodes() == ['/lslidar_driver_node'], 'декодер камеры лидар не заменяет'


def test_substitutes_can_be_turned_off(no_processes):
    node = MagicMock()
    node.get_node_names_and_namespaces.return_value = [
        pair for pair in _GRAPH if pair[0] != 'camera'
    ] + [('hil_camera_decoder', '/')]
    monitor = node_monitor.NodeAvailabilityMonitor(node, substitutes={})

    monitor.check_nodes()

    assert monitor.get_missing_nodes() == ['/camera/camera']


def test_graph_error_keeps_previous_statuses(no_processes):
    monitor = _monitor(_GRAPH)
    monitor.check_nodes()
    before = {name: dict(status) for name, status in monitor.node_status.items()}

    monitor.node.get_node_names_and_namespaces.side_effect = RuntimeError('context is shut down')
    monitor.check_nodes()

    assert monitor.node_status == before
    monitor.node.get_logger.return_value.error.assert_called_once()


def test_monitor_module_has_no_subprocess():
    """Модуль не импортирует ``subprocess``: запуск CLI вернулся бы только через новый импорт."""
    assert not hasattr(node_monitor, 'subprocess')
    source = Path(node_monitor.__file__).read_text(encoding='utf-8')
    assert "['ros2'" not in source and 'Popen' not in source


def test_check_period_is_five_seconds():
    monitor = _monitor(_GRAPH)

    monitor.node.create_timer.assert_called_once_with(5.0, monitor.check_nodes)

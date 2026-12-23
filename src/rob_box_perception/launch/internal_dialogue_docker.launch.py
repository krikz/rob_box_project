#!/usr/bin/env python3
"""
internal_dialogue_docker.launch.py - Launch perception pipeline inside Docker.

Phase 6 v2 / W11. Perception package is now a thin sensor bridge — no LLM,
no reflection node, no vision stub, no startup greeting. The dialogue shell
(src/rob_box_voice) owns all reasoning.

Launches:
1. context_aggregator - aggregates topics into /perception/context_update
2. health_monitor - watches /rosout, publishes on /voice/sound/trigger
3. battery_state_publisher - /dynamic_joint_states (battery/voltage) -> /battery_state
4. ceiling_tags_layout - раскладка меток потолка активной карты (/maps/<база>.tags.json) -> /ceiling_tags/layout (#6760)
5. map_layer - где на активной карте стоят неподвижные предметы -> /map_layer/items и файл слоя (ADR-0169, #4369)
6. ceiling_relocalization - поза по метке потолка -> /rtabmap/initialpose (#5896); только при
   CEILING_RELOCALIZATION_ENABLED=true (docker/main/.env), когда включать - docs/runbooks/ceiling-tags-survey.md

Мост платы датчиков (perception_bridge -> /sensors/data, /perception/health) здесь не запускается:
плата подключена к Sound Pi, и мост живёт там отдельным сервисом sensor-bridge (ADR-0159 §2.4:
одна реализация, не две; #3869, #5611). На Main Pi он был заглушкой без порта.

Context aggregator params are loaded from /config/perception/context_aggregator.yaml
(mounted via docker) with optional overrides from CONTEXT_PUBLISH_RATE / MEMORY_WINDOW / TIMEZONE.
"""

import os

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Сформировать launch-описание perception pipeline (docker)."""
    # Context Aggregator config file path (mounted via docker)
    config_file = '/config/perception/context_aggregator.yaml'

    # Environment variable overrides for context_aggregator
    env_overrides = {}
    if 'CONTEXT_PUBLISH_RATE' in os.environ:
        env_overrides['publish_rate'] = float(
            os.environ['CONTEXT_PUBLISH_RATE']
        )
    if 'MEMORY_WINDOW' in os.environ:
        env_overrides['memory_window'] = int(os.environ['MEMORY_WINDOW'])
    if 'TIMEZONE' in os.environ:
        env_overrides['timezone'] = os.environ['TIMEZONE']

    # Перелокализация по меткам потолка (#5896). Healthcheck контейнера её не знает (флаг может быть выключен), поэтому
    # упавший узел поднимает сам launch.
    optional_nodes = []
    if os.environ.get('CEILING_RELOCALIZATION_ENABLED', 'false').strip().lower() == 'true':
        optional_nodes.append(Node(
            package='rob_box_perception',
            executable='ceiling_relocalization',
            name='ceiling_relocalization',
            output='screen',
            parameters=[{'enabled': True}],
            respawn=True,
            respawn_delay=5.0,
        ))

    return LaunchDescription([
        # Context Aggregator - publishes aggregated /perception/context_update
        Node(
            package='rob_box_perception',
            executable='context_aggregator',
            name='context_aggregator',
            output='screen',
            parameters=[
                config_file,
                env_overrides,
            ],
        ),

        # Battery state - sensor_msgs/BatteryState from ros2_control voltage (#4002)
        Node(
            package='rob_box_perception',
            executable='battery_state_publisher',
            name='battery_state_publisher',
            output='screen',
            parameters=[{
                'publish_rate': 2.0,
                'stale_timeout': 5.0,
                'smoothing_tau': 45.0,
            }],
        ),

        # Раскладка меток потолка активной карты (#6760): файла у карты нет - молчит; /maps - только чтение.
        Node(
            package='rob_box_perception',
            executable='ceiling_tags_layout',
            name='ceiling_tags_layout',
            output='screen',
        ),

        # Слой карты (ADR-0169, #4369). Кадры камеры он сверяет со своими часами: на стенде HIL они - время сима,
        # переменную ставит docker/main/compose.hil.yaml.
        Node(
            package='rob_box_perception',
            executable='map_layer',
            name='map_layer',
            output='screen',
            parameters=[{'use_sim_time': os.environ.get('USE_SIM_TIME', 'false') == 'true'}],
        ),

        # Health Monitor - watches /rosout, publishes status
        Node(
            package='rob_box_perception',
            executable='health_monitor',
            name='health_monitor',
            output='screen',
            parameters=[{
                'check_rate': 1.0,
                'error_window': 30,
                'degraded_threshold': 5,
                'critical_threshold': 10,
                'enable_sounds': True,
            }],
        ),
        *optional_nodes,
    ])

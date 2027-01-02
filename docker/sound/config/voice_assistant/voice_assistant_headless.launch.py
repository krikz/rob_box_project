#!/usr/bin/env python3
"""
Headless Voice Assistant Launch для Vision Pi
Лицо LED-матрицы здесь не запускается: face_node живёт в led-matrix на Vision Pi (ADR-0150 PR-3a)

Issue #1004 fix (ADR-0004): каждый Node грузит СВОЙ per-node YAML
(audio_node.yaml / tts_node.yaml / ...) из config_dir — по умолчанию
/config/voice_assistant: сюда монтируется docker/sound/config/voice_assistant,
единственная копия YAML узлов (#6302: в образе и в пакете их нет).
start_voice_assistant.sh передаёт тот же config_dir явно.
Монолитного voice_assistant.yaml нет: вложенные <node>: секции создавали
dotted-имена, которые ноды не читали (issue #1004).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from rob_box_core import dialog_engine


def generate_launch_description():
    """Generate launch description для Voice Assistant (headless)"""

    # Аргументы
    config_dir_arg = DeclareLaunchArgument(
        'config_dir',
        default_value='/config/voice_assistant',
        description='Каталог YAML узлов (том docker/sound/config/voice_assistant)'
    )

    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Namespace для всех нод'
    )

    # Конфигурация
    config_dir = LaunchConfiguration('config_dir')
    namespace = LaunchConfiguration('namespace')

    # Per-node config paths (issue #1004 fix).
    audio_node_yaml = PathJoinSubstitution([config_dir, 'audio_node.yaml'])
    led_node_yaml = PathJoinSubstitution([config_dir, 'led_node.yaml'])
    tts_node_yaml = PathJoinSubstitution([config_dir, 'tts_node.yaml'])
    stt_node_yaml = PathJoinSubstitution([config_dir, 'stt_node.yaml'])
    sound_node_yaml = PathJoinSubstitution([config_dir, 'sound_node.yaml'])
    command_node_yaml = PathJoinSubstitution([config_dir, 'command_node.yaml'])
    speaker_id_node_yaml = PathJoinSubstitution([config_dir, 'speaker_id_node.yaml'])
    mcp_server_yaml = PathJoinSubstitution([config_dir, 'mcp_server.yaml'])

    # === Audio Node ===
    audio_node = Node(
        package='rob_box_voice',
        executable='audio_node',
        name='audio_node',
        namespace=namespace,
        parameters=[audio_node_yaml],
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === LED Node ===
    led_node = Node(
        package='rob_box_voice',
        executable='led_node',
        name='led_node',
        namespace=namespace,
        parameters=[led_node_yaml],
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # Лицо LED-матрицы — face_node в контейнере led-matrix на Vision Pi (ADR-0150 PR-3a, #3689).

    # Нода диалога — dialog_node: её строит dialog_engine.launch_nodes (OpaqueFunction ниже) из
    # config_dir/dialog_node.yaml. Нода v1 удалена в PR-15 (#3711), флаг движка — в #4354 A3.

    # === TTS Node (Phase 2: Silero TTS v4 с бурундуком) ===
    tts_node_args = dict(
        package='rob_box_voice',
        executable='tts_node',
        name='tts_node',
        namespace=namespace,
        parameters=[tts_node_yaml],
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === STT Node (Phase 3: Vosk offline recognition) ===
    stt_node = Node(
        package='rob_box_voice',
        executable='stt_node',
        name='stt_node',
        namespace=namespace,
        parameters=[stt_node_yaml],
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === Sound Node (Phase 4: Sound Effects) ===
    sound_node = Node(
        package='rob_box_voice',
        executable='sound_node',
        name='sound_node',
        namespace=namespace,
        parameters=[sound_node_yaml],
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === Command Node (Phase 5: Command recognition + Nav2) ===
    command_node = Node(
        package='rob_box_voice',
        executable='command_node',
        name='command_node',
        namespace=namespace,
        parameters=[command_node_yaml],
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === MCP Server (Model Context Protocol Tools) ===
    mcp_server = Node(
        package='rob_box_mcp_tools',
        executable='mcp_server',
        name='mcp_server',
        namespace=namespace,
        parameters=[mcp_server_yaml],
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === Startup Greeting: в ноде диалога (issue #1003, 06.08; v2 — #3912) ===
    # Отдельная нода приветствия убрана — страдала гонкой с
    # инициализацией tts_node (фраза терялась). dialog_node сам
    # говорит приветствие через startup_greeting_sec / startup_greeting_text.

    # === Speaker ID Node (issue #1077 — голосовая биометрия; модель — voice_model_profile, #3999) ===
    speaker_id_node = Node(
        package='rob_box_voice',
        executable='speaker_id_node',
        name='speaker_id_node',
        namespace=namespace,
        parameters=[speaker_id_node_yaml],
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === Журнал встреч («кто, где, когда» - для «найди человека», слово владельца 17.12) ===
    # Пишет в базу реестра карт и точек (WAYPOINT_DB_PATH, как mcp_server): у стенда HIL свой реестр.
    face_sightings_node = Node(
        package='rob_box_mcp_tools',
        executable='face_sightings_node',
        name='face_sightings',
        namespace=namespace,
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        arguments=['--ros-args', '--log-level', 'info']
    )

    # === Ухо (#7608): откуда и насколько громко звучит вокруг, числами в /audio/heard ===
    # Включает EAR_ENABLED (docker/sound/.env). Пока выключено, audio_node сырых микрофонов не издаёт, журнал звуков пуст.
    ear_nodes = []
    if os.environ.get('EAR_ENABLED', 'false').strip().lower() == 'true':
        ear_nodes.append(Node(
            package='rob_box_voice',
            executable='ear_node',
            name='ear_node',
            namespace=namespace,
            output='screen',
            respawn=True,
            respawn_delay=5.0,
            arguments=['--ros-args', '--log-level', 'info']
        ))

    return LaunchDescription([
        config_dir_arg,
        namespace_arg,
        audio_node,
        led_node,
        # dialog_node + tts_node
        OpaqueFunction(function=dialog_engine.launch_nodes, args=[tts_node_args]),
        stt_node,
        sound_node,
        command_node,
        speaker_id_node,
        mcp_server,
        face_sightings_node,
        *ear_nodes,
    ])

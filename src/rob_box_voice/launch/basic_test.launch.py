"""
Launch file для базового тестирования AudioNode и LEDNode.

Issue #1004 fix (ADR-0004): каждый Node грузит СВОЙ per-node YAML
(audio_node.yaml / led_node.yaml), а не общий voice_assistant.yaml.
YAML узлов живут только в docker/sound/config/voice_assistant (#6302): ``config_dir`` обязателен.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    # Путь к per-node конфигам (issue #1004): каталог робота, копий в пакете нет (#6302).
    config_dir_arg = DeclareLaunchArgument(
        'config_dir',
        description='Каталог YAML узлов: docker/sound/config/voice_assistant (на роботе /config/voice_assistant)'
    )
    config_dir = LaunchConfiguration('config_dir')
    audio_node_yaml = PathJoinSubstitution([config_dir, 'audio_node.yaml'])
    led_node_yaml = PathJoinSubstitution([config_dir, 'led_node.yaml'])

    # Аргументы
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    # AudioNode
    audio_node = Node(
        package='rob_box_voice',
        executable='audio_node',
        name='audio_node',
        output='screen',
        parameters=[
            audio_node_yaml,
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        remappings=[
            # Добавить при необходимости
        ]
    )

    # LEDNode
    led_node = Node(
        package='rob_box_voice',
        executable='led_node',
        name='led_node',
        output='screen',
        parameters=[
            led_node_yaml,
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ]
    )
    
    return LaunchDescription([
        config_dir_arg,
        use_sim_time_arg,
        LogInfo(msg=['Запуск rob_box_voice базовых нод...']),
        audio_node,
        led_node,
    ])

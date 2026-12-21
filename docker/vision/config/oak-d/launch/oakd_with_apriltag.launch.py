from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

# OAK-D и детектор AprilTag — в одном процессе: контейнер компонентов /camera/camera_container.

# Кадр цвета передаётся детектору внутри процесса, без сериализации (use_intra_process_comms у обоих).
INTRA_PROCESS = [{'use_intra_process_comms': True}]


def oak_driver():
    """Драйвер depthai_ros_driver 3.x — компонентом в контейнере компонентов, как у Luxonis.

    Так запускает его сам пакет (``share/depthai_ros_driver/launch/driver.launch.py`` 3.5.0:
    ``ComposableNodeContainer`` + ``plugin="depthai_ros_driver::Driver"``). Исполняемый ``driver`` сам слинкован
    с ``libdepthai_ros_driver.so``: классы конвейера (``pipeline_gen::RGBD``) регистрируются при его загрузке до
    pluginlib, и драйвер падает «MultiLibraryClassLoader: … no factory exists for it» — первое испытание Lyrical,
    Vision Pi, 20.12.2026 11:11Z (#6302).

    namespace='camera' + name='camera' — путь узла /camera/camera, ключ /camera/camera: в oak_d_config.yaml.
    Топики те же: /camera/camera/color/image_raw и т. д.
    """
    return ComposableNode(
        package='depthai_ros_driver',
        plugin='depthai_ros_driver::Driver',
        name='camera',
        namespace='camera',
        parameters=['/config/oak-d/oak_d_config.yaml'],
        extra_arguments=INTRA_PROCESS,
    )


def apriltag_detector():
    """Детектор меток apriltag_ros (компонент ``AprilTagNode``) — рядом с драйвером, на сыром кадре.

    Раньше это был отдельный процесс ``apriltag_node`` с ``image_transport: compressed``: драйвер всё время кодировал
    JPEG 1280×720 5 Гц ради одних меток, детектор декодировал его обратно и искал углы по JPEG-артефактам (оценка
    Lyrical, 20.12.2026, #6302). В одном процессе кадр идёт без кодирования и сериализации.

    Без namespace: компонент не наследует пространство имён контейнера (component_container грузит узлы с
    use_global_arguments=false), узел — /apriltag, его ключ apriltag: в apriltag_config.yaml.
    """
    return ComposableNode(
        package='apriltag_ros',
        plugin='AprilTagNode',
        name='apriltag',
        parameters=['/config/apriltag/apriltag_config.yaml'],
        remappings=[
            ('image_rect', '/camera/camera/color/image_raw'),  # rs_compat: rgb→color
            ('camera_info', '/camera/camera/color/camera_info'),
            ('detections', '/detections'),
        ],
        extra_arguments=INTRA_PROCESS,
    )


def generate_launch_description():
    """Контейнер /camera/camera_container (по нему healthcheck oak-d в docker/vision/docker-compose.yaml)."""
    return LaunchDescription([
        ComposableNodeContainer(
            name='camera_container',
            namespace='camera',
            package='rclcpp_components',
            executable='component_container',
            output='screen',
            composable_node_descriptions=[oak_driver(), apriltag_detector()],
        ),
    ])

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

# OAK-D with integrated AprilTag detection
# This combines camera and AprilTag detection in a single container
# to reduce resource usage on Vision Pi


def oak_driver_container():
    """Драйвер depthai_ros_driver 3.x — компонентом в контейнере компонентов, как у Luxonis.

    Так запускает его сам пакет (``share/depthai_ros_driver/launch/driver.launch.py`` 3.5.0:
    ``ComposableNodeContainer`` + ``plugin="depthai_ros_driver::Driver"``). Исполняемый ``driver`` сам слинкован
    с ``libdepthai_ros_driver.so``: классы конвейера (``pipeline_gen::RGBD``) регистрируются при его загрузке до
    pluginlib, и драйвер падает «MultiLibraryClassLoader: … no factory exists for it» — первое испытание Lyrical,
    Vision Pi, 20.12.2026 11:11Z (#6302).

    namespace='camera' + name='camera' — путь узла /camera/camera, ключ /camera/camera: в oak_d_config.yaml.
    Топики те же: /camera/camera/color/image_raw и т. д. Контейнер — /camera/camera_container
    (по нему healthcheck oak-d в docker/vision/docker-compose.yaml).
    """
    return ComposableNodeContainer(
        name='camera_container',
        namespace='camera',
        package='rclcpp_components',
        executable='component_container',
        output='screen',
        composable_node_descriptions=[
            ComposableNode(
                package='depthai_ros_driver',
                plugin='depthai_ros_driver::Driver',
                name='camera',
                namespace='camera',
                parameters=['/config/oak-d/oak_d_config.yaml'],
            ),
        ],
    )


def generate_launch_description():
    return LaunchDescription([
        # OAK-D Camera (component depthai_ros_driver::Driver)
        oak_driver_container(),

        # AprilTag Detection Node (runs in the same container)
        Node(
            package='apriltag_ros',
            executable='apriltag_node',
            name='apriltag',
            output='screen',
            parameters=['/config/apriltag/apriltag_config.yaml'],
            remappings=[
                ('image_rect', '/camera/camera/color/image_raw'),  # rs_compat: rgb→color
                ('camera_info', '/camera/camera/color/camera_info'),
                ('detections', '/detections'),
            ],
        ),
    ])

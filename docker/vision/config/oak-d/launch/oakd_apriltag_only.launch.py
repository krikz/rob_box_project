from launch import LaunchDescription
from launch_ros.actions import Node


# OAK-D launch for depthai_ros_driver v3 (3.5.0, ros-lyrical-depthai-ros; arm64+amd64)
# Publishes:
#   /camera/color/image_raw       — colour image (rs_compat)
#   /camera/color/camera_info     — colour camera_info
#   /camera/depth/image_rect_raw — aligned depth
def generate_launch_description():
    return LaunchDescription([
        Node(
            package='depthai_ros_driver',
            executable='driver',  # depthai_ros_driver 3.x (v3): компонент Driver, не camera_node v2
            name='camera',
            output='screen',
            parameters=['/config/oak-d/oak_d_config.yaml'],
        ),
    ])

"""Setup script for the rob_box_perception ROS2 package."""

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rob_box_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Установка launch файлов
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Prompts
        (os.path.join('share', package_name, 'prompts'),
            glob('prompts/*.txt')),
    ],
    install_requires=['setuptools', 'pytz'],
    zip_safe=True,
    maintainer='ros2',
    maintainer_email='kukoreken@rob-box.local',
    description=(
        'Internal Dialogue Agent - Perception and Reflection for Rob Box'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'context_aggregator = '
            'rob_box_perception.context_aggregator_node:main',
            'health_monitor = '
            'rob_box_perception.health_monitor:main',
            # #4002: /battery_state из joint battery/voltage ros2_control.
            'battery_state_publisher = '
            'rob_box_perception.battery_state_node:main',
            # #4346 вариант B, прототип: тег с известной позой → /rtabmap/initialpose.
            # Не в console_scripts (tests/unit/docker/test_tagreloc_b_off.py): автозапуска нет,
            # на роботе ноду никто не поднимает. В симе — сервис tagreloc за профилем reloc,
            # `python3 -m rob_box_perception.tag_relocalization_node` (docker/sim/compose.loc.yaml).
            'perception_bridge = '
            'rob_box_perception.perception_bridge:main',
            # ADR-0089 Phase 1: AI HAT+ inference node. Stub publishes
            # deterministic test events when no HEF is configured; real
            # HEF loading is gated by the hailo_enabled launch parameter.
            'vision_hailo = '
            'rob_box_perception.vision_hailo_node:main',
            # ADR-0089 Phase 2 (issue #2599 PR-A): face detection node
            # (RetinaFace), отдельный процесс на том же контракте.
            'vision_face = '
            'rob_box_perception.vision_face_node:main',
            # #6158: наблюдение «понаблюдай» - серия вырезок → визуальная модель, ролик (контейнер vision-face).
            'observe_node = '
            'rob_box_perception.observe_node:main',
            # #7602: поза людей - yolov8s_pose, семнадцать точек тела → /perception/poses (контейнер vision-hailo).
            'pose_node = '
            'rob_box_perception.pose_node:main',
            # #6302, докстанция: метка станции (TF apriltag_ros) → detected_dock_pose для opennav_docking.
            'dock_tag_pose = '
            'rob_box_perception.dock_tag_pose_node:main',
            # #6302: то же по меткам на потолке - робот заезжает на станцию задом, и метка у него над камерой.
            'dock_ceiling_pose = '
            'rob_box_perception.dock_ceiling_pose_node:main',
            # #6760: раскладка меток потолка активной карты (/maps/<база>.tags.json) → /ceiling_tags/layout.
            'ceiling_tags_layout = '
            'rob_box_perception.ceiling_tags_layout_node:main',
            # #5896: поза по метке потолка → /rtabmap/initialpose. Launch поднимает только при
            # CEILING_RELOCALIZATION_ENABLED=true (docker/main/.env), сам узел по умолчанию выключен.
            'ceiling_relocalization = '
            'rob_box_perception.ceiling_relocalization_node:main',
            # #4369: где на активной карте стоят неподвижные предметы - /map_layer/items и файл слоя на карту.
            'map_layer = '
            'rob_box_perception.map_layer_node:main',
        ],
    },
)

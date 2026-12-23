"""Передняя камера робота (OAK-D): где стоит и сколько видит.

Числа — из ``rob_box.xacro`` (макрос ``oak_d_camera`` на ``base_link`` и сенсор ``oak_rgb_sensor``); сверяет их
``tests/unit/sim/test_sim_robot_camera.py``.
"""

from __future__ import annotations

import math

from rob_box_sim.geometry2d import BASE_LINK_Z, Pose2D

#: Место в ``base_footprint``; смотрит вперёд.
CAMERA = Pose2D(-0.1079, -0.0002)
#: Высота над полом, м: ``base_link`` над полом и камера над ``base_link``.
CAMERA_Z = BASE_LINK_Z + 0.4567
#: Насколько ось поднята над горизонтом, рад: проставка ``camera_mount_tilt_deg`` (#5790).
CAMERA_TILT = math.radians(15.0)
#: Поле зрения по горизонтали, рад, и отношение ширины кадра к высоте.
CAMERA_HFOV = 1.2165
CAMERA_ASPECT = 16 / 9

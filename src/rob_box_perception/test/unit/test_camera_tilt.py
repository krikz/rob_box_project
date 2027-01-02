"""Наклон корпуса по IMU камеры на живом rclpy (#6972): отсчёты ждут в очереди, поза IMU приходит из ``/tf_static``.

Сам расчёт - src/rob_box_nav_common/test/test_hull_tilt.py. Запуск (нужен ROS 2):
    python -m pytest src/rob_box_perception/test/unit/test_camera_tilt.py -q --no-cov
"""

from __future__ import annotations

import math
import time

import pytest

np = pytest.importorskip("numpy")
rclpy = pytest.importorskip("rclpy")
tf2_ros = pytest.importorskip("tf2_ros")

from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

from rob_box_perception.camera_tilt import CameraTilt  # noqa: E402

#: Сколько ждать того, что приходит за десятые доли секунды: запас на загруженный раннер.
PATIENCE = 10.0
AHEAD_AND_BACK = np.array([0.0, math.pi])
#: Оси IMU на корпусе: X вправо, Y вниз, Z вперёд (rpy -90° 0 -90°).
IMU_ON_THE_HULL = (-0.5, 0.5, -0.5, 0.5)
STEP_S, G = 0.005, 9.81


@pytest.fixture(scope="module", autouse=True)
def ros():
    started_here = not rclpy.ok()
    if started_here:
        rclpy.init()
    yield
    if started_here:
        rclpy.try_shutdown()


@pytest.fixture
def camera():
    """Камера: шлёт отсчёты IMU с шагом 5 мс и говорит, как IMU стоит на корпусе."""
    node = rclpy.create_node("tilt_camera")
    yield Camera(node)
    node.destroy_node()


@pytest.fixture
def reader():
    """Узел, который спрашивает наклон, и его исполнитель."""
    node = rclpy.create_node("tilt_reader")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    yield node, executor
    executor.shutdown()
    node.destroy_node()


class Camera:

    def __init__(self, node):
        self._publisher = node.create_publisher(Imu, "/camera/camera/imu", 300)
        self._static = tf2_ros.StaticTransformBroadcaster(node)
        self.now = 100.0

    def tell_the_pose(self):
        message = TransformStamped()
        message.header.frame_id, message.child_frame_id = "base_link", "camera_imu_frame"
        quaternion = message.transform.rotation
        quaternion.x, quaternion.y, quaternion.z, quaternion.w = IMU_ON_THE_HULL
        self._static.sendTransform(message)

    def shoot(self, count, pitch=0.0, rate=0.0):
        """``count`` отсчётов: нос опущен на ``pitch`` и опускается со скоростью ``rate``, рад и рад/с."""
        for _ in range(count):
            self.now += STEP_S
            pitch += rate * STEP_S
            message = Imu()
            message.header.frame_id = "camera_imu_frame"
            message.header.stamp.sec = int(self.now)
            message.header.stamp.nanosec = round((self.now - int(self.now)) * 1e9)
            message.angular_velocity.x = -rate
            message.linear_acceleration.y = -G * math.cos(pitch)
            message.linear_acceleration.z = -G * math.sin(pitch)
            self._publisher.publish(message)
        return pitch


def _until(question):
    """Спрашивать, пока ответ - не ``None``."""
    deadline = time.monotonic() + PATIENCE
    while time.monotonic() < deadline:
        answer = question()
        if answer is not None:
            return answer
        time.sleep(0.01)
    raise AssertionError(f"за {PATIENCE:.0f} с ответа нет")


def test_lean_comes_from_the_messages_that_waited_in_the_queue(reader, camera):
    """Исполнитель крутит узел и отсчётов не трогает (never_called уронил бы spin): их забирает сам вопрос."""
    node, executor = reader
    tilt = CameraTilt(node)

    def level():
        camera.shoot(5)
        executor.spin_once(timeout_sec=0.02)
        return tilt.towards(AHEAD_AND_BACK, 0.0)

    camera.shoot(5)
    executor.spin_once(timeout_sec=0.1)
    assert tilt.towards(AHEAD_AND_BACK, 0.0) is None  # как IMU стоит на корпусе, ещё не сказано
    camera.tell_the_pose()
    assert _until(level) == pytest.approx([0.0, 0.0], abs=math.radians(0.1))

    pitch = camera.shoot(40, rate=math.radians(20.0))
    camera.shoot(40, pitch=pitch)
    ahead, back = _until(lambda: tilt.towards(AHEAD_AND_BACK, camera.now - STEP_S / 2))
    assert math.degrees(ahead) == pytest.approx(4.0, abs=0.7)
    assert back == pytest.approx(-ahead, abs=math.radians(0.1))


def test_silent_imu_is_no_lean_and_not_a_zero(reader, camera):
    node, executor = reader
    tilt = CameraTilt(node)
    camera.tell_the_pose()
    executor.spin_once(timeout_sec=0.2)
    assert tilt.towards(AHEAD_AND_BACK, 0.0) is None

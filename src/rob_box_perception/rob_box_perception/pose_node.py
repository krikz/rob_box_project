#!/usr/bin/env python3
"""pose_node — поза людей перед передней камерой: ``/perception/poses`` (#7602).

Кадр берёт у «Взгляда» (ADR-0104), точки считает ``yolov8s_pose`` на ускорителе. Это свой процесс, а не вторая модель у
``vision_hailo`` (ADR-0112 §4): оборвётся счёт позы — люди и предметы видны по-прежнему. По глубине того же кадра говорит и
сколько метров до каждого сустава (``joint_depth``): по ним видно, куда показывает рука. Глубины нет — поза идёт без неё.

Считает, только пока тему кто-то слушает: нет слушателя — нет и подписок на камеру. Модель при этом остаётся открытой:
закрытая штатно роняет службу HailoRT (ADR-0112 §3).

Позу не выдумывает. Нет файла модели, ускорителя или камеры — сообщений нет: причину узел один раз пишет в журнал, а
слушатель узнаёт о ней по тишине. Пропавшую службу HailoRT здесь не ждём: ``vision_hailo`` в том же контейнере выйдет
сам (#5365), и docker поднимет обоих.
"""

from __future__ import annotations

from dataclasses import replace
from typing import List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rob_box_nav_common import people_pose
from std_msgs.msg import String

from rob_box_perception.gaze import Frame, OakDSource
from rob_box_perception.hef_session import HefSession
from rob_box_perception.joint_depth import joint_depths
from rob_box_perception.observation_frames import BASE_FRAME, NoTransform, RigidTransform, Tf2Lookup, TransformStale
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.utils.pull_tf import PullTfBuffer
from rob_box_perception.vision_pose_loader import DEFAULT_LEAST, PoseLoader

#: Как часто смотреть, есть ли слушатель и новый кадр, с. Камера даёт пять кадров в секунду.
TICK_S = 0.05


class Look:
    """Подписки на камеру и на то, как она стоит. Живут, пока позу слушают."""

    def __init__(self, node: Node) -> None:
        self._camera = OakDSource(node, info_enabled=True)
        self._frames: Optional[PullTfBuffer] = PullTfBuffer(node)
        self._stamp: Optional[float] = None
        self._on_robot: Optional[RigidTransform] = None

    def frame(self) -> Optional[Frame]:
        """Кадр, которого ещё не отдавали; нового нет — ``None``."""
        frame = self._camera.poll_latest()
        if frame is None or frame.stamp == self._stamp:
            return None
        self._stamp = frame.stamp
        return frame

    def camera(self, frame: Frame) -> Optional[people_pose.Camera]:
        """Чем снят кадр. Камера привинчена к роботу: как она стоит, спрашиваем один раз."""
        if self._frames is not None:
            try:
                self._on_robot = Tf2Lookup(self._frames).latest(BASE_FRAME, frame.frame_id, 0.0)
            except (NoTransform, TransformStale):
                return None
            self._frames.close()
            self._frames = None
        if frame.intrinsics is None or self._on_robot is None:
            return None
        mount = (*self._on_robot.translation, *self._on_robot.rotation)
        return people_pose.Camera(*frame.intrinsics, up=up_in_camera(self._on_robot), mount=mount)

    def close(self) -> None:
        self._camera.stop()
        if self._frames is not None:
            self._frames.close()


def up_in_camera(camera_on_robot: RigidTransform) -> Tuple[float, float, float]:
    """Отвес вверх в осях камеры. Робот стоит на полу ровно, поэтому верх — это z его корпуса."""
    _, _, origin = camera_on_robot.apply((0.0, 0.0, 0.0))
    x, y, z = (camera_on_robot.apply(axis)[2] - origin for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
    return x, y, z


def measured(frame: Frame, person: people_pose.Person) -> people_pose.Person:
    """Он же с расстоянием до суставов; глубины у кадра нет — как есть."""
    if frame.depth_mm is None or frame.intrinsics is None:
        return person
    return replace(person, deep=joint_depths(frame.depth_mm, person, frame.intrinsics[0]))


class PoseNode(Node):
    """По сообщению на каждый кадр камеры, пока ``/perception/poses`` слушают."""

    def __init__(self) -> None:
        super().__init__("pose_node")
        self.declare_parameter("hef_path", "")
        self.declare_parameter("confidence", DEFAULT_LEAST)
        hef_path = str(self.get_parameter("hef_path").value)
        self._loader = PoseLoader(HefSession(hef_path), least=float(self.get_parameter("confidence").value))
        self._poses = self.create_publisher(String, people_pose.TOPIC, 5)
        self._look: Optional[Look] = None
        self._broken = False
        self.create_timer(TICK_S, self._tick)
        self.get_logger().info(f"поза: {hef_path or 'файл модели не указан'} → {people_pose.TOPIC}, пока слушают")

    def _tick(self) -> None:
        if self._poses.get_subscription_count() == 0:
            self._close_look()
            return
        if self._look is None:
            self._look = Look(self)
        frame = self._look.frame()
        if frame is None:
            return
        try:
            people = tuple(measured(frame, person) for person in self._loader.people(frame))
        except Exception as error:  # noqa: BLE001 - узел жив и без позы, следующий кадр попробует снова
            if not self._broken:
                self.get_logger().error(f"поза не считается: {error}")
            self._broken = True
            return
        if self._broken:
            self.get_logger().info("поза снова считается")
        self._broken = False
        counted = people_pose.PoseFrame(
            stamp=frame.stamp,
            width=frame.original_w,
            height=frame.original_h,
            camera=self._look.camera(frame),
            people=people,
        )
        self._poses.publish(String(data=people_pose.payload(counted)))

    def _close_look(self) -> None:
        if self._look is not None:
            self._look.close()
            self._look = None

    def destroy_node(self) -> bool:
        self._close_look()
        return super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = PoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == "__main__":
    main()

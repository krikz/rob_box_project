#!/usr/bin/env python3
"""«Робот» пробы всего линка: то, что консоль площадки получает от робота и просит у него (#6302).

Запускается в образе консоли, в сети роутера платы пробы (docker/site/compose.link-trial.yaml) — и только там:

    docker run --rm -d --name link-trial-robot --network container:link-trial-robot-router \
        -e ROS_DOMAIN_ID=0 -e ROS_DISTRO=lyrical -e RMW_IMPLEMENTATION=rmw_zenoh_cpp \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROBOT_ID=<ID робота> -e ZENOH_LISTEN_IP=172.31.250.20 \
        -v "$PWD/../common/scripts:/ros_scripts:ro" -v "$PWD/../common/config:/common_config:ro" \
        -v "$PWD/scripts/link_trial_robot.py:/probe.py:ro" \
        --entrypoint /ros_scripts/ros_with_namespace.sh <образ консоли> \
        bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; source /ws/install/setup.bash; timeout 600 python3 /probe.py'

Что издаёт и обслуживает (всё, кроме помеченного, есть в белом списке шлюза):

* темы: одометрия, цветная камера, потолочная камера (15 раз в секунду — шлюз прореживает её до 6), звук TTS;
  тема вне белого списка — до площадки дойти не должна;
* «защёлкнутые» темы, по одной публикации при старте: ``/voice/wake_words`` — её историю поздний подписчик площадки
  получает; карта ``/rtabmap/map`` — её история площадке запрещена, новая публикация (по просьбе сверки) доходит;
* подписка на звук оператора ``/audio/quest_in``: сколько дошло, сообщает ответ службы лиц;
* службы: руль ``/supervisor/execute``, лица ``/perception/people`` (снимок — ``uint8[]`` на 150 КБ), карта
  ``/rtabmap/rtabmap/get_map`` (решётка одним ответом — так консоль берёт карту, раз истории темы у неё нет);
  служба вне белого списка — площадка ответа получить не должна;
* действие ``navigate_to_pose``: цель с x < 0 отвергает; от цели с y < −0,5 отказывается после первой обратной
  связи — «пути нет», в итоге код ошибки планировщика и слова (так отказывает Nav2 1.5; у Nav2 Humble итог пуст);
  остальные «проезжает» за 3 с с обратной связью;
* действия стыковки ``dock_robot`` / ``undock_robot`` (opennav_docking, плитка «СТАНЦИЯ», #6302; только в образе с
  ``DockRobot`` — Nav2 1.5): станцию не из базы (не ``home``) отказывает кодом ``DOCK_NOT_IN_DB``; к ``home``
  «стыкуется» за 3 с с обратной связью по шагам (подъезд, поиск станции, заезд); съезд — за 1 с.

Сверку со стороны площадки делает ``link_trial_check.py``.
"""

from __future__ import annotations

import json
import math
import time

import rclpy
from audio_common_msgs.msg import AudioData
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.srv import GetMap
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rob_box_perception_msgs.srv import People
from rob_box_supervisor_msgs.srv import ExecuteCommand

try:  # Nav2 1.5 (Lyrical); у Nav2 Humble действий стыковки нет — «робот» их не обслуживает.
    from nav2_msgs.action import DockRobot, UndockRobot
except ImportError:  # pragma: no cover — образ Humble
    DockRobot = UndockRobot = None

ODOM_TOPIC = "/odom"
COLOR_TOPIC = "/camera/camera/color/image_raw/compressed"
CEILING_TOPIC = "/ceiling_camera/image_raw/compressed"
TTS_AUDIO_TOPIC = "/avatar/tts/audio"
QUEST_AUDIO_TOPIC = "/audio/quest_in"
LATCHED_TOPIC = "/voice/wake_words"
MAP_TOPIC = "/rtabmap/map"
GET_MAP_SERVICE = "/rtabmap/rtabmap/get_map"
OFF_LIST_TOPIC = "/link_trial/off_list"
OFF_LIST_SERVICE = "/link_trial/off_list_service"
# Значение поля filter службы лиц, по которому «робот» издаёт карту заново: просьба сверки, у настоящего владельца
# лиц такого значения нет.
REPUBLISH_MAP_FILTER = "link_trial:republish_map"

BASE_HZ = 10.0
CEILING_HZ = 15.0
FRAME_BYTES = 20_000
AUDIO_BYTES = 960
PHOTO_BYTES = 150_000
MAP_SIDE = 10
NAV_STEPS = 10
NAV_STEP_S = 0.3
# От цели с y ниже этого «робот» отказывается, как планировщик, не нашедший пути. То же число у сверки.
NAV_NO_PATH_BELOW_Y = -0.5
NAV_NO_PATH_MESSAGE = "link trial: no valid path to the goal"
# Станция в базе «робота» (как dock_id консоли по умолчанию, core/dock.py). Другую он не знает. То же у сверки.
DOCK_ID = "home"
DOCK_STEP_S = 0.3
DOCK_STEPS_PER_STATE = 3
UNDOCK_S = 1.0
DOCK_NOT_IN_DB_MESSAGE = "link trial: no such dock"


def pattern(size: int, seed: int = 0) -> bytes:
    """Байты с узнаваемым узором: на стороне площадки сверяются целиком."""
    return bytes((index * 7 + seed) % 251 for index in range(size))


class LinkTrialRobot(Node):
    def __init__(self) -> None:
        super().__init__("link_trial_robot")
        group = ReentrantCallbackGroup()
        self._odom = self.create_publisher(Odometry, ODOM_TOPIC, 10)
        self._color = self.create_publisher(CompressedImage, COLOR_TOPIC, 10)
        self._ceiling = self.create_publisher(CompressedImage, CEILING_TOPIC, 10)
        self._tts_audio = self.create_publisher(AudioData, TTS_AUDIO_TOPIC, 10)
        self._off_list = self.create_publisher(String, OFF_LIST_TOPIC, 10)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self._latched = self.create_publisher(String, LATCHED_TOPIC, latched)
        self._map = self.create_publisher(OccupancyGrid, MAP_TOPIC, latched)
        self._map_seq = 0
        self._quest_audio_heard = 0
        self.create_subscription(AudioData, QUEST_AUDIO_TOPIC, self._on_quest_audio, 10, callback_group=group)
        self.create_service(ExecuteCommand, "/supervisor/execute", self._on_execute, callback_group=group)
        self.create_service(People, "/perception/people", self._on_people, callback_group=group)
        self.create_service(GetMap, GET_MAP_SERVICE, self._on_get_map, callback_group=group)
        self.create_service(Trigger, OFF_LIST_SERVICE, self._on_off_list, callback_group=group)
        self._navigate = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self._drive,
            goal_callback=self._on_goal,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=group,
        )
        if DockRobot is not None:
            self._dock = ActionServer(
                self,
                DockRobot,
                "dock_robot",
                execute_callback=self._dock_run,
                cancel_callback=lambda _goal: CancelResponse.ACCEPT,
                callback_group=group,
            )
            self._undock = ActionServer(
                self,
                UndockRobot,
                "undock_robot",
                execute_callback=self._undock_run,
                cancel_callback=lambda _goal: CancelResponse.ACCEPT,
                callback_group=group,
            )
        self._frame = pattern(FRAME_BYTES)
        self._audio = pattern(AUDIO_BYTES, seed=3)
        self.create_timer(1.0 / BASE_HZ, self._tick, callback_group=group)
        self.create_timer(1.0 / CEILING_HZ, self._tick_ceiling, callback_group=group)
        # «Защёлкнутые» темы — по одной публикации при старте: сверка приходит позже и видит только историю.
        self._latched.publish(String(data=json.dumps({"link_trial": "latched"})))
        self._publish_map()
        self.get_logger().info("робот пробы линка поднят")

    def _image(self) -> CompressedImage:
        message = CompressedImage()
        message.header.stamp = self.get_clock().now().to_msg()
        message.format = "jpeg"
        message.data = self._frame
        return message

    def _tick(self) -> None:
        odometry = Odometry()
        odometry.header.stamp = self.get_clock().now().to_msg()
        self._odom.publish(odometry)
        self._color.publish(self._image())
        self._tts_audio.publish(AudioData(data=self._audio))
        self._off_list.publish(String(data="вне белого списка"))

    def _tick_ceiling(self) -> None:
        self._ceiling.publish(self._image())

    def _grid(self) -> OccupancyGrid:
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = "map"
        grid.info.resolution = 0.05
        grid.info.width = MAP_SIDE
        grid.info.height = MAP_SIDE
        grid.data = [self._map_seq % 100] * (MAP_SIDE * MAP_SIDE)
        return grid

    def _publish_map(self) -> None:
        self._map_seq += 1
        self._map.publish(self._grid())

    def _on_get_map(self, _request, response):
        response.map = self._grid()
        return response

    def _on_quest_audio(self, _message: AudioData) -> None:
        self._quest_audio_heard += 1

    def _on_execute(self, _request, response):
        return response

    def _on_people(self, request, response):
        if request.filter == REPUBLISH_MAP_FILTER:
            self._publish_map()
        response.ok = True
        response.data_json = json.dumps({"quest_audio_heard": self._quest_audio_heard, "map_seq": self._map_seq})
        if request.op == People.Request.OP_PHOTO:
            response.jpeg = pattern(PHOTO_BYTES)
        return response

    def _on_off_list(self, _request, response):
        response.success = True
        response.message = "эта служба не в белом списке: площадка этот ответ увидеть не должна"
        return response

    def _on_goal(self, goal_request) -> GoalResponse:
        return GoalResponse.REJECT if goal_request.pose.pose.position.x < 0.0 else GoalResponse.ACCEPT

    def _drive(self, goal_handle):
        goal = goal_handle.request.pose.pose.position
        for step in range(1, NAV_STEPS + 1):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return NavigateToPose.Result()
            feedback = NavigateToPose.Feedback()
            feedback.current_pose.header.frame_id = "map"
            feedback.current_pose.header.stamp = self.get_clock().now().to_msg()
            feedback.current_pose.pose.position.x = goal.x * step / NAV_STEPS
            feedback.current_pose.pose.position.y = goal.y * step / NAV_STEPS
            feedback.distance_remaining = math.hypot(goal.x, goal.y) * (NAV_STEPS - step) / NAV_STEPS
            goal_handle.publish_feedback(feedback)
            time.sleep(NAV_STEP_S)
            if goal.y < NAV_NO_PATH_BELOW_Y:
                goal_handle.abort()
                return self._no_path_result()
        goal_handle.succeed()
        return NavigateToPose.Result()

    def _dock_run(self, goal_handle):
        """Стыковка: станция не из базы — отказ кодом сервера; ``home`` — шаги подъезд → поиск → заезд и «встал»."""
        result = DockRobot.Result()
        if goal_handle.request.dock_id != DOCK_ID:
            result.success = False
            result.error_code = DockRobot.Result.DOCK_NOT_IN_DB
            result.error_msg = DOCK_NOT_IN_DB_MESSAGE
            goal_handle.abort()
            return result
        started = time.monotonic()
        states = (
            DockRobot.Feedback.NAV_TO_STAGING_POSE,
            DockRobot.Feedback.INITIAL_PERCEPTION,
            DockRobot.Feedback.CONTROLLING,
        )
        for state in states:
            for _ in range(DOCK_STEPS_PER_STATE):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    return result
                feedback = DockRobot.Feedback()
                feedback.state = state
                elapsed = time.monotonic() - started
                feedback.docking_time.sec = int(elapsed)
                feedback.docking_time.nanosec = int((elapsed % 1.0) * 1e9)
                goal_handle.publish_feedback(feedback)
                time.sleep(DOCK_STEP_S)
        goal_handle.succeed()
        result.success = True
        return result

    def _undock_run(self, goal_handle):
        time.sleep(UNDOCK_S)
        goal_handle.succeed()
        result = UndockRobot.Result()
        result.success = True
        return result

    @staticmethod
    def _no_path_result():
        """Итог «пути нет». Nav2 1.5 кладёт в него код действия, на котором дерево сдалось, и слова; число кода —
        из ``nav2_msgs``. У Nav2 Humble полей кода в итоге нет — он остаётся пустым."""
        result = NavigateToPose.Result()
        code = getattr(ComputePathToPose.Result, "NO_VALID_PATH", None)
        if code is not None and hasattr(result, "error_code"):
            result.error_code = code
            result.error_msg = NAV_NO_PATH_MESSAGE
        return result


def main() -> None:
    rclpy.init()
    node = LinkTrialRobot()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

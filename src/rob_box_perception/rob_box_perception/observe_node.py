#!/usr/bin/env python3
"""observe_node.py - узел наблюдения «понаблюдай» на Vision (#6158): запрос и итог - JSON по темам.

Запрос ``/perception/observe/request`` (``std_msgs/String``): ``{"request_id", "question", "ids", "who", "seconds"}``.
Узел подписывается на камеру (``gaze.OakDSource``, без глубины) и на ``/perception/observations`` только на время
наблюдения, ведёт ход :class:`observe_runner.ObserveRunner` в своём потоке и публикует итог в
``/perception/observe/result``: ``{"request_id", "ok", "reason", "answer", "at_s", "evidence", "frames", "video", ...}``.
Типов сообщений между Pi не добавляет (как ``/mcp/execute``).

Модель - та же облачная vision-LLM, что у кличек лиц (``vision_llm``, ключи ``FACE_PERSONA_VLM_*``), свой потолок
вызовов в час - ``OBSERVE_VLM_MAX_PER_HOUR`` (60: наблюдение - до 4 вызовов, чтение - 2). Режим приватности
``exhibition`` - наблюдение не идёт (кадры с лицами не уходят в облако и не пишутся в архив).

Чтение надписей («что тут написано?», :mod:`read_text`) - тем же порядком: запрос ``/perception/read/request``
``{"request_id", "what"}``, итог ``/perception/read/result`` ``{"request_id", "ok", "reason", "texts", ...}``. Взгляд на
комнату на обходе (:mod:`room_look`) - тоже: запрос ``/perception/room/request`` ``{"request_id", "who"}``. Камера общая,
поэтому разом они не идут: второму - ``busy``.

Надписи узел читает и сам (:mod:`local_read`), когда облако молчит; в ``exhibition`` - только сам, и кадр не сохраняет.
С ``SIGNS_ON_THE_WAY=true`` - ещё и на ходу, без запроса (:mod:`road_reader`): прочитанное - той же темой, на карту.
"""

from __future__ import annotations

import array
import collections
import json
import math
import os
import threading
import time
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from . import local_read
from . import observe_runner as orun
from . import read_text, road_reader, room_look, sign_watch, vision_llm
from .observation_frames import BASE_FRAME, NoTransform, RigidTransform, Tf2Lookup, TransformStale
from .ros_exit import shutdown_rclpy

REQUEST_TOPIC = "/perception/observe/request"
RESULT_TOPIC = "/perception/observe/result"
OBSERVATIONS_TOPIC = "/perception/observations"
#: Решающая мозаика итога - картинкой для мостика (слово vector4 17.12 20:13Z): ``header.frame_id`` - id наблюдения.
MOSAIC_TOPIC = "/perception/observe/mosaic"
MOSAIC_MAX_BYTES = 150 * 1024
#: Ролик и мозаика по id наблюдения - для бота ТГ (слово vector2 17.12 20:13Z), тип ``People.srv`` без сборки msgs.
CLIP_SERVICE = "/perception/observe/clip"
#: Сколько ждать первый кадр камеры, с.
FIRST_FRAME_WAIT_S = 5.0
#: Сколько ждать ``/tf_static``, с: тема защёлкнута, приходит вместе с подпиской.
CAMERA_TF_WAIT_S = 2.0
#: Наблюдения детектора к кадру: не дальше по времени, с.
NEAR_STAMP_S = 0.6
#: Потолок вызовов модели в час для наблюдений.
ENV_MAX_PER_HOUR = "OBSERVE_VLM_MAX_PER_HOUR"
DEFAULT_MAX_PER_HOUR = 60
#: Только переднюю камеру: потолочная видит сверху, рамки её - в другом кадре.
FRONT_SOURCE = "oak_d"
#: Читать таблички на ходу; где робот - по этой теме (``nav_msgs/Odometry``).
ENV_ON_THE_WAY = "SIGNS_ON_THE_WAY"
ODOM_TOPIC = "/odom"


#: Работа по запросу и отправка её итога: наблюдение и чтение отличаются только ими.
Work = Callable[[Dict[str, Any]], Dict[str, Any]]
Publish = Callable[[str, Dict[str, Any]], None]


def result_message(request_id: str, result: Dict[str, Any]) -> String:
    """Итог с номером запроса - строкой JSON."""
    message = String()
    message.data = json.dumps({"request_id": request_id, **result}, ensure_ascii=False)
    return message


def observation_dict(message: Any) -> Dict[str, Any]:
    """``Observation`` → словарь для ``observe.choose_target``."""
    stamp = float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9
    return {
        "class_name": str(message.class_name),
        "source": str(message.source),
        "stamp": stamp,
        "candidate_id": str(message.candidate_id or ""),
        "bbox": (float(message.bbox_cx_px), float(message.bbox_cy_px), float(message.bbox_w_px),
                 float(message.bbox_h_px)),
    }


def odometry_place(message: Any) -> sign_watch.Place:
    """``Odometry`` → где робот: x, y и курс."""
    pose = message.pose.pose
    turn = pose.orientation
    yaw = math.atan2(2.0 * (turn.w * turn.z + turn.x * turn.y), 1.0 - 2.0 * (turn.y * turn.y + turn.z * turn.z))
    return sign_watch.Place(float(pose.position.x), float(pose.position.y), yaw)


def near_stamp(items: List[Dict[str, Any]], stamp: float, window_s: float = NEAR_STAMP_S) -> List[Dict[str, Any]]:
    """Наблюдения передней камеры не дальше ``window_s`` от кадра."""
    return [item for item in items if item.get("source") == FRONT_SOURCE and abs(item["stamp"] - stamp) <= window_s]


class RoadEyes:
    """Передняя камера с глубиной, открытая на время езды (:class:`road_reader.Eyes`)."""

    def __init__(self, node: "ObserveNode") -> None:
        from .gaze import OakDSource  # noqa: PLC0415 - камера только на время чтения

        self._camera = OakDSource(node)

    def view(self) -> Optional[read_text.View]:
        return ObserveNode._view(self._camera)

    def close(self) -> None:
        self._camera.stop()


class ObserveNode(Node):
    """Наблюдение по запросу: одно за раз, своим потоком; итог - в тему результата."""

    def __init__(self) -> None:
        super().__init__("observe_node")
        env = dict(os.environ)
        self._describe, why = vision_llm.describer_from_env(env, on_usage=self.get_logger().info)
        self._read_frame, reader = vision_llm.describer_from_env(env, reading=True, on_usage=self.get_logger().info)
        self._budget = vision_llm.budget_from_env(env, ENV_MAX_PER_HOUR, DEFAULT_MAX_PER_HOUR)
        self._room_budget = vision_llm.budget_from_env(env, room_look.ENV_MAX_PER_HOUR, room_look.DEFAULT_MAX_PER_HOUR)
        self._privacy = (env.get("FACE_PRIVACY_MODE") or "").strip().lower()
        self._own_reader = local_read.OnDemand(log=self.get_logger().info)
        self._root = orun.observations_root(env)
        self._busy = threading.Lock()
        self._results = self.create_publisher(String, RESULT_TOPIC, 10)
        self._readings = self.create_publisher(String, read_text.RESULT_TOPIC, 10)
        self._rooms = self.create_publisher(String, room_look.RESULT_TOPIC, 10)
        self._mosaics = self._mosaic_publisher()
        self._clip_srv = self._serve_clips()
        self.create_subscription(String, REQUEST_TOPIC, self._on_request, 10)
        self.create_subscription(String, read_text.REQUEST_TOPIC, self._on_read_request, 10)
        self.create_subscription(String, room_look.REQUEST_TOPIC, self._on_room_request, 10)
        on_the_way = (env.get(ENV_ON_THE_WAY) or "").strip().lower() == "true" and self._own_reader.ready
        if on_the_way:
            self._read_on_the_way()
        self.get_logger().info(
            f"#6158 наблюдение: {REQUEST_TOPIC} → {RESULT_TOPIC}; {why}; чтение: {reader}, {self._own_reader.about}"
            f"{', на ходу - на карту' if on_the_way else ''}; "
            f"потолок {self._budget.per_window}/ч; архив {self._root} (неделя, ≤500 МБ)"
        )

    def _read_on_the_way(self) -> None:
        """Чтение на ходу: своим потоком и своей камерой; пока робот отвечает на вопрос, ждёт."""
        from nav_msgs.msg import Odometry  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        from .utils.pull_subscription import PullQueue, never_called, pull_group  # noqa: PLC0415

        subscription = self.create_subscription(Odometry, ODOM_TOPIC, never_called, 1, callback_group=pull_group())
        odom = PullQueue(self, subscription)
        seats: Dict[str, Any] = {}  # как стоит камера: узнаём один раз
        place: List[sign_watch.Place] = []

        def where() -> Optional[sign_watch.Place]:
            message = odom.newest()
            if message is not None:
                place[:] = [odometry_place(message)]
            return place[0] if place else None

        def camera(frame_id: str) -> Optional[RigidTransform]:
            from .utils.pull_tf import PullTfBuffer  # noqa: PLC0415

            if seats.get(frame_id) is None:
                frames = PullTfBuffer(self)
                seats[frame_id] = self._camera_on_robot(frames, frame_id)
                frames.close()
            return seats[frame_id]

        road_reader.RoadReader(
            place=where,
            open_eyes=lambda: RoadEyes(self),
            camera=camera,
            read=self._own_reader,
            publish=self._publish_reading,
            busy=self._busy.locked,
            log=self.get_logger().info,
        ).start()

    def _mosaic_publisher(self) -> Any:
        from sensor_msgs.msg import CompressedImage  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        return self.create_publisher(CompressedImage, MOSAIC_TOPIC, 2)

    def _serve_clips(self) -> Any:
        """Сервис ролика и мозаики по id наблюдения: ``person_id`` - id, ``op`` 0 - ролик, 1 - мозаика."""
        try:
            from rob_box_perception_msgs.srv import People  # noqa: PLC0415
        except ImportError:  # pragma: no cover - вне ROS-окружения
            return None
        return self.create_service(People, CLIP_SERVICE, self._on_clip)

    def _on_clip(self, request: Any, response: Any) -> Any:
        if self._privacy == "exhibition":
            ok, reason, data, payload = False, orun.REASON_PRIVACY, {}, b""
        else:
            try:
                ok, reason, data, payload = orun.clip_reply(self._root, str(request.person_id), int(request.op))
            except Exception as exc:  # noqa: BLE001 - клиент получает причину, узел не падает
                ok, reason, data, payload = False, "error", {"error": str(exc)[:200]}, b""
        response.ok, response.reason = ok, reason
        response.data_json = json.dumps(data, ensure_ascii=False)
        response.jpeg = array.array("B", payload)
        return response

    def _publish(self, request_id: str, result: Dict[str, Any]) -> None:
        self._results.publish(result_message(request_id, result))
        self._publish_mosaic(result)

    def _publish_reading(self, request_id: str, result: Dict[str, Any]) -> None:
        self._readings.publish(result_message(request_id, result))

    def _publish_mosaic(self, result: Dict[str, Any]) -> None:
        """Решающая мозаика - картинкой (≤150 КБ), ``frame_id`` - id наблюдения; нет мозаики - ничего."""
        from sensor_msgs.msg import CompressedImage  # noqa: PLC0415

        from .people_service import fit_jpeg  # noqa: PLC0415

        path = result.get("mosaic")
        if not path or not os.path.isfile(path):
            return
        with open(path, "rb") as handle:
            data = fit_jpeg(handle.read(), limit=MOSAIC_MAX_BYTES)
        if not data:
            return
        message = CompressedImage()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = str(result.get("id") or "")
        message.format = "jpeg"
        message.data = array.array("B", data)
        self._mosaics.publish(message)

    def _on_request(self, message: Any) -> None:
        self._take(message, self._observe, self._publish)

    def _on_read_request(self, message: Any) -> None:
        self._take(message, self._read, self._publish_reading, at_home=self._own_reader.ready)

    def _on_room_request(self, message: Any) -> None:
        self._take(message, self._shoot_room, self._publish_room)

    def _publish_room(self, request_id: str, result: Dict[str, Any]) -> None:
        self._rooms.publish(result_message(request_id, result))

    def _take(self, message: Any, work: Work, publish: Publish, at_home: bool = False) -> None:
        """Запрос - в свой поток; приватность и занятая камера - отказ сразу. ``at_home`` - обойдётся без облака."""
        try:
            request = json.loads(message.data)
        except (TypeError, ValueError):
            return
        request_id = str(request.get("request_id") or "") if isinstance(request, dict) else ""
        if not request_id:
            return
        if self._privacy == "exhibition" and not at_home:
            publish(request_id, {"ok": False, "reason": orun.REASON_PRIVACY})
            return
        if not self._busy.acquire(blocking=False):
            publish(request_id, {"ok": False, "reason": orun.REASON_BUSY})
            return
        threading.Thread(target=self._serve, args=(request_id, request, work, publish), daemon=True).start()

    def _serve(self, request_id: str, request: Dict[str, Any], work: Work, publish: Publish) -> None:
        try:
            result = work(request)
        except Exception as exc:  # noqa: BLE001 - любой сбой - честный итог, а не тишина до таймаута тула
            self.get_logger().error(f"#6158 {request_id} упало: {exc!r}")
            result = {"ok": False, "reason": "error", "error": str(exc)[:200]}
        finally:
            self._busy.release()
        outcome = f"надписей {len(result['texts'])}" if "texts" in result else result.get("answer") or "снимок"
        self.get_logger().info(f"#6158 итог {request_id}: {outcome} ({result.get('reason') or 'ok'})")
        publish(request_id, result)

    def _observe(self, request: Dict[str, Any]) -> Dict[str, Any]:
        from .gaze import OakDSource  # noqa: PLC0415 - камера только на время наблюдения
        from rob_box_perception_msgs.msg import Observation  # noqa: PLC0415

        boxes: Deque[Dict[str, Any]] = collections.deque(maxlen=400)
        camera = OakDSource(self, depth_enabled=False)
        subscription = self.create_subscription(
            Observation, OBSERVATIONS_TOPIC, lambda m: boxes.append(observation_dict(m)), 20
        )
        try:
            self._wait_first_frame(camera)
            runner = orun.ObserveRunner(
                frame=lambda: self._frame(camera),
                observations=lambda stamp: near_stamp(list(boxes), stamp),
                describe=self._describe,
                budget=self._budget,
                log=self.get_logger().info,
            )
            slug = str(request.get("who") or "scene")
            return runner.run(request, orun.Archive(self._root, slug, time.time()))
        finally:
            camera.stop()
            self.destroy_subscription(subscription)

    def _read(self, request: Dict[str, Any]) -> Dict[str, Any]:
        from .gaze import OakDSource  # noqa: PLC0415 - камера только на время чтения
        from .utils.pull_tf import PullTfBuffer  # noqa: PLC0415

        private = self._privacy == "exhibition"
        camera = OakDSource(self)  # с глубиной: по ней видно, где надпись висит
        frames = PullTfBuffer(self)
        try:
            self._wait_first_frame(camera)
            reader = read_text.TextReader(
                view=lambda: self._view(camera),
                describe=None if private else self._read_frame,
                budget=self._budget,
                camera=lambda frame_id: self._camera_on_robot(frames, frame_id),
                own=self._own_reader,
                log=self.get_logger().info,
            )
            return reader.run(request, None if private else orun.Archive(self._root, "read", time.time()))
        finally:
            camera.stop()
            frames.close()

    def _shoot_room(self, request: Dict[str, Any]) -> Dict[str, Any]:
        """Снять комнату и отпустить камеру; что на снимке, модель скажет вторым сообщением, своим потоком."""
        from .gaze import OakDSource  # noqa: PLC0415 - камера только на время съёмки

        if self._describe is None:
            return {"ok": False, "reason": orun.REASON_NO_MODEL}
        camera = OakDSource(self, depth_enabled=False)
        try:
            self._wait_first_frame(camera)
            look = room_look.RoomLook(
                view=lambda: self._view(camera),
                describe=self._describe,
                budget=self._room_budget,
                enumerate_things=self._read_frame,
                log=self.get_logger().info,
            )
            jpeg = look.shoot()
        finally:
            camera.stop()
        if jpeg is None:
            return {"ok": False, "reason": orun.REASON_CAMERA_SILENT}
        threading.Thread(target=self._judge_room, args=(look, jpeg, request), daemon=True).start()
        return {"ok": True, "reason": ""}

    def _judge_room(self, look: room_look.RoomLook, jpeg: bytes, request: Dict[str, Any]) -> None:
        archive = orun.Archive(self._root, str(request.get("who") or "room"), time.time())
        self._publish_room(str(request["request_id"]) + room_look.ANSWER_SUFFIX, look.judge(jpeg, archive))

    def _camera_on_robot(self, frames: Any, frame_id: str) -> Optional[RigidTransform]:
        """Как камера стоит на роботе. TF молчит - текст всё равно прочитан, места у надписей не будет."""
        try:
            return Tf2Lookup(frames).latest(BASE_FRAME, frame_id, CAMERA_TF_WAIT_S)
        except (NoTransform, TransformStale) as error:
            self.get_logger().warning(f"чтение: как стоит камера, неизвестно: {error}")
            return None

    @staticmethod
    def _wait_first_frame(camera: Any) -> None:
        deadline = time.monotonic() + FIRST_FRAME_WAIT_S
        while camera.poll_latest() is None and time.monotonic() < deadline:
            time.sleep(0.1)

    @staticmethod
    def _view(camera: Any) -> Optional[read_text.View]:
        frame = camera.poll_latest()
        if frame is None:
            return None
        return read_text.View(
            frame.rgb, float(frame.stamp), frame.frame_id, frame.depth_mm, frame.intrinsics, frame.depth_status
        )

    @staticmethod
    def _frame(camera: Any) -> Optional[Tuple[Any, Tuple[int, int], float]]:
        frame = camera.poll_latest()
        if frame is None:
            return None
        return frame.rgb, (int(frame.original_w), int(frame.original_h)), float(frame.stamp)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = ObserveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == "__main__":
    main()

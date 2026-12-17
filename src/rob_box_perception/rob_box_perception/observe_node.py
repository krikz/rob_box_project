#!/usr/bin/env python3
"""observe_node.py - узел наблюдения «понаблюдай» на Vision (#6158): запрос и итог - JSON по темам.

Запрос ``/perception/observe/request`` (``std_msgs/String``): ``{"request_id", "question", "ids", "who", "seconds"}``.
Узел подписывается на камеру (``gaze.OakDSource``, без глубины) и на ``/perception/observations`` только на время
наблюдения, ведёт ход :class:`observe_runner.ObserveRunner` в своём потоке и публикует итог в
``/perception/observe/result``: ``{"request_id", "ok", "reason", "answer", "at_s", "evidence", "frames", "video", ...}``.
Типов сообщений между Pi не добавляет (как ``/mcp/execute``).

Модель - та же облачная vision-LLM, что у кличек лиц (``vision_llm``, ключи ``FACE_PERSONA_VLM_*``), свой потолок
вызовов в час - ``OBSERVE_VLM_MAX_PER_HOUR`` (по умолчанию 60: наблюдение - до 4 вызовов). Режим приватности
``exhibition`` - наблюдение не идёт (кадры с лицами не уходят в облако и не пишутся в архив).
"""

from __future__ import annotations

import collections
import json
import os
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from rob_box_core import persona

from . import observe_runner as orun
from . import vision_llm

REQUEST_TOPIC = "/perception/observe/request"
RESULT_TOPIC = "/perception/observe/result"
OBSERVATIONS_TOPIC = "/perception/observations"
#: Сколько ждать первый кадр камеры, с.
FIRST_FRAME_WAIT_S = 5.0
#: Наблюдения детектора к кадру: не дальше по времени, с.
NEAR_STAMP_S = 0.6
#: Потолок вызовов модели в час для наблюдений.
ENV_MAX_PER_HOUR = "OBSERVE_VLM_MAX_PER_HOUR"
DEFAULT_MAX_PER_HOUR = 60
#: Только переднюю камеру: потолочная видит сверху, рамки её - в другом кадре.
FRONT_SOURCE = "oak_d"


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


def near_stamp(items: List[Dict[str, Any]], stamp: float, window_s: float = NEAR_STAMP_S) -> List[Dict[str, Any]]:
    """Наблюдения передней камеры не дальше ``window_s`` от кадра."""
    return [item for item in items if item.get("source") == FRONT_SOURCE and abs(item["stamp"] - stamp) <= window_s]


def budget_per_hour(env: Dict[str, str]) -> int:
    raw = (env.get(ENV_MAX_PER_HOUR) or "").strip()
    try:
        return max(0, int(raw)) if raw else DEFAULT_MAX_PER_HOUR
    except ValueError:
        return DEFAULT_MAX_PER_HOUR


class ObserveNode(Node):
    """Наблюдение по запросу: одно за раз, своим потоком; итог - в тему результата."""

    def __init__(self) -> None:
        super().__init__("observe_node")
        env = dict(os.environ)
        self._describe, why = vision_llm.describer_from_env(env)
        self._budget = persona.CallBudget(per_window=budget_per_hour(env))
        self._privacy = (env.get("FACE_PRIVACY_MODE") or "").strip().lower()
        self._root = orun.observations_root(env)
        self._busy = threading.Lock()
        self._results = self.create_publisher(String, RESULT_TOPIC, 10)
        self.create_subscription(String, REQUEST_TOPIC, self._on_request, 10)
        self.get_logger().info(
            f"#6158 наблюдение: {REQUEST_TOPIC} → {RESULT_TOPIC}; {why}; потолок {budget_per_hour(env)}/ч; "
            f"архив {self._root} (неделя, ≤500 МБ)"
        )

    def _publish(self, request_id: str, result: Dict[str, Any]) -> None:
        message = String()
        message.data = json.dumps({"request_id": request_id, **result}, ensure_ascii=False)
        self._results.publish(message)

    def _on_request(self, message: Any) -> None:
        try:
            request = json.loads(message.data)
        except (TypeError, ValueError):
            return
        request_id = str(request.get("request_id") or "") if isinstance(request, dict) else ""
        if not request_id:
            return
        if self._privacy == "exhibition":
            self._publish(request_id, {"ok": False, "reason": orun.REASON_PRIVACY})
            return
        if not self._busy.acquire(blocking=False):
            self._publish(request_id, {"ok": False, "reason": orun.REASON_BUSY})
            return
        threading.Thread(target=self._serve, args=(request_id, request), daemon=True).start()

    def _serve(self, request_id: str, request: Dict[str, Any]) -> None:
        try:
            result = self._observe(request)
        except Exception as exc:  # noqa: BLE001 - любой сбой - честный итог, а не тишина до таймаута тула
            self.get_logger().error(f"#6158 наблюдение упало: {exc!r}")
            result = {"ok": False, "reason": "error", "error": str(exc)[:200]}
        finally:
            self._busy.release()
        self.get_logger().info(f"#6158 итог {request_id}: {result.get('answer')} ({result.get('reason') or 'ok'})")
        self._publish(request_id, result)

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

    @staticmethod
    def _wait_first_frame(camera: Any) -> None:
        deadline = time.monotonic() + FIRST_FRAME_WAIT_S
        while camera.poll_latest() is None and time.monotonic() < deadline:
            time.sleep(0.1)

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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

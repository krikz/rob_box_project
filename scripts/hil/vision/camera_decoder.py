#!/usr/bin/env python3
"""HIL: JPEG камеры сима -> сырой кадр и camera_info для узлов зрения робота (#5801).

В HIL настоящая камера остановлена, а сим отдаёт роботу только JPEG в /camera/camera/color/image_raw/compressed
(rob_box_sim.camera_stream). Узлы vision-hailo и vision-face ждут сырой sensor_msgs/Image в
/camera/camera/color/image_raw (rob_box_perception.gaze.OakDSource). Этот узел работает на Vision Pi рядом с ними:
по сети идёт JPEG (33 кБ на кадр 1280x720 при качестве 92), сырой кадр 2,8 МБ остаётся внутри платы - как у
настоящей OAK-D. Время и frame_id кадра - из JPEG-сообщения (время сима).

Глубину сима (HIL_SIM_DEPTH=true, #7302) раскрывает так же: PNG в миллиметрах -> сырой 16UC1 в теме глубины OAK-D. Она
снята с той же точки и того же размера, что цветной кадр, - как глубина OAK-D, выровненная по нему.

Запускается в образе узлов зрения (rclpy, numpy, cv2 там есть; пакета rob_box_sim нет - поэтому счёт периода
здесь свой, тот же, что в rob_box_sim.camera_stream). Решения - чистые функции, тест
tests/unit/scripts/test_hil_camera_decoder.py; узел - тонкая rclpy-обёртка :func:`main`.

  python3 camera_decoder.py --hz 5 --hfov 1.2165

Замер на стенде 14.12.2026 (Vision Pi 5, кадр 1280x720): 5 сырых кадров в секунду, декод 8 мс на кадр, 16 % ядра.
"""

from __future__ import annotations

import argparse
import array
import math
import sys
import time
from typing import Any, Optional

IN_TOPIC = "/camera/camera/color/image_raw/compressed"
OUT_TOPIC = "/camera/camera/color/image_raw"
INFO_TOPIC = "/camera/camera/color/camera_info"
#: Глубина: имя сырой темы - у ``gaze.OakDSource.depth_topic``. Без глубины сима тема PNG молчит.
IN_DEPTH_TOPIC = "/camera/camera/depth/image_rect_raw/compressed"
OUT_DEPTH_TOPIC = "/camera/camera/depth/image_rect_raw"
#: Частота сырых кадров по умолчанию - как у цветного потока настоящей камеры (oak_d_config.yaml: i_fps 5).
DEFAULT_HZ = 5.0
#: Угол передней камеры сима по горизонтали, рад (rob_box.xacro, сенсор oak_rgb_sensor). Тест сверяет с xacro.
DEFAULT_HFOV = 1.2165
#: Доля периода, которую кадру прощают: штампы сенсора Gazebo дрожат на наносекунды.
PERIOD_SLACK = 0.1
#: Строка журнала о первом отданном кадре. По ней hil.sh on понимает, что узлам зрения есть что читать
#: (первого кадра они ждут 10 с и без него выходят). Тест сверяет строку с hil.sh.
FIRST_FRAME_MARK = "первый кадр"


def period_ns(hz: float) -> int:
    if not hz > 0:
        raise ValueError(f"hz должен быть > 0, получено {hz!r}")
    return int(round(1e9 / hz))


def should_forward(stamp_ns: int, last_ns: Optional[int], period: int) -> bool:
    """Отдавать ли кадр со штампом ``stamp_ns`` узлам зрения.

    Первый кадр - всегда. Время назад (сим перезапущен) - всегда: иначе узлы зрения молчали бы, пока новое время
    не догонит старое. Иначе - когда с прошлого отданного кадра прошёл период за вычетом :data:`PERIOD_SLACK`.
    """
    if last_ns is None or stamp_ns < last_ns:
        return True
    return stamp_ns - last_ns >= period - int(period * PERIOD_SLACK)


def intrinsics(width: int, height: int, hfov: float) -> tuple:
    """``fx, fy, cx, cy`` камеры без искажений с углом ``hfov`` по горизонтали (квадратный пиксель)."""
    if width <= 0 or height <= 0 or not 0 < hfov < math.pi:
        raise ValueError(f"кадр {width}x{height}, угол {hfov!r}: так не бывает")
    focal = (width / 2.0) / math.tan(hfov / 2.0)
    return focal, focal, width / 2.0, height / 2.0


def decode_bgr(data: bytes) -> Any:
    """JPEG -> массив ``высота x ширина x 3`` в порядке BGR; ``None`` - не картинка."""
    import cv2
    import numpy

    if not data:
        return None
    pixels = cv2.imdecode(numpy.frombuffer(data, dtype=numpy.uint8), cv2.IMREAD_COLOR)
    if pixels is None or pixels.ndim != 3 or pixels.shape[2] != 3:
        return None
    return pixels


def decode_depth(data: bytes) -> Any:
    """PNG глубины -> массив ``высота x ширина``, мм, 16 бит; ``None`` - не глубина."""
    import cv2
    import numpy

    if not data:
        return None
    depth = cv2.imdecode(numpy.frombuffer(data, dtype=numpy.uint8), cv2.IMREAD_UNCHANGED)
    return depth if depth is not None and depth.ndim == 2 and depth.dtype == numpy.uint16 else None


def image_payload(pixels: Any) -> array.array:
    """Байты кадра для поля ``data`` сообщения - ``array('B')``, а не ``bytes``.

    Сеттер сообщения rclpy готовый ``array('B')`` берёт как есть, а ``bytes`` проверяет по одному элементу:
    на кадре 1280x720 это 2,8 млн проверок, 0,4 с и целое ядро Vision Pi - узлы зрения получали 2,2 кадра в
    секунду вместо пяти (замер 14.12.2026).
    """
    payload = array.array("B")
    payload.frombytes(pixels.tobytes())
    return payload


def fill_image(message: Any, header: Any, pixels: Any) -> Any:
    """Заполнить ``sensor_msgs/Image`` кадром BGR или глубиной; время и frame_id - из ``header`` сжатого сообщения."""
    height, width = int(pixels.shape[0]), int(pixels.shape[1])
    message.header = header
    message.height = height
    message.width = width
    message.encoding = "bgr8" if pixels.ndim == 3 else "16UC1"
    message.is_bigendian = 0
    message.step = width * (3 if pixels.ndim == 3 else 2)
    message.data = image_payload(pixels)
    return message


def fill_camera_info(message: Any, header: Any, width: int, height: int, hfov: float) -> Any:
    """Заполнить ``sensor_msgs/CameraInfo`` камеры без искажений."""
    fx, fy, cx, cy = intrinsics(width, height, hfov)
    message.header = header
    message.height = height
    message.width = width
    message.distortion_model = "plumb_bob"
    message.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    message.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    message.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    message.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return message


def main(argv: Optional[list] = None) -> int:
    parser = argparse.ArgumentParser(description="JPEG камеры сима -> сырой кадр для узлов зрения (HIL)")
    parser.add_argument(
        "--hz", type=float, default=DEFAULT_HZ, help="наибольшая частота сырых кадров по времени кадра, Гц"
    )
    parser.add_argument("--hfov", type=float, default=DEFAULT_HFOV, help="угол камеры по горизонтали, рад")
    arguments = parser.parse_args(argv)
    period = period_ns(arguments.hz)
    intrinsics(2, 2, arguments.hfov)  # негодный угол - отказ до подписки, а не на первом кадре

    import rclpy
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image

    rclpy.init()
    node = rclpy.create_node("hil_camera_decoder")
    # Настоящая камера публикует кадр надёжно; узлы зрения берут из очереди самый свежий (gaze.OakDSource).
    reliable = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    image_publisher = node.create_publisher(Image, OUT_TOPIC, reliable)
    info_publisher = node.create_publisher(CameraInfo, INFO_TOPIC, reliable)
    depth_publisher = node.create_publisher(Image, OUT_DEPTH_TOPIC, reliable)
    state = {"last": None, "in": 0, "out": 0, "bad": 0, "decode_s": 0.0, "frame": None, "depth": 0}

    def on_jpeg(message: CompressedImage) -> None:
        state["in"] += 1
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if not should_forward(stamp, state["last"], period):
            return
        started = time.monotonic()
        pixels = decode_bgr(bytes(message.data))
        if pixels is None:
            state["bad"] += 1
            return
        state["decode_s"] += time.monotonic() - started
        image = fill_image(Image(), message.header, pixels)
        info = fill_camera_info(CameraInfo(), message.header, image.width, image.height, arguments.hfov)
        image_publisher.publish(image)
        info_publisher.publish(info)
        state["last"] = stamp
        state["out"] += 1
        frame = f"{image.width}x{image.height} {message.header.frame_id}"
        if state["frame"] is None:
            node.get_logger().info(f"{FIRST_FRAME_MARK}: {frame}, не чаще {arguments.hz:g} Гц")
        state["frame"] = frame

    def on_depth(message: CompressedImage) -> None:
        depth = decode_depth(bytes(message.data))
        if depth is None:
            state["bad"] += 1
            return
        depth_publisher.publish(fill_image(Image(), message.header, depth))
        state["depth"] += 1

    latest = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
    node.create_subscription(CompressedImage, IN_TOPIC, on_jpeg, latest)
    node.create_subscription(CompressedImage, IN_DEPTH_TOPIC, on_depth, latest)

    def report() -> None:
        mean_ms = 1000.0 * state["decode_s"] / state["out"] if state["out"] else 0.0
        node.get_logger().info(
            f"декодер камеры: JPEG {state['in']}, сырых кадров {state['out']}, брак {state['bad']} за 10 с; "
            f"декод {mean_ms:.1f} мс на кадр; кадр {state['frame']}; подписчиков сырого кадра "
            f"{image_publisher.get_subscription_count()}; не чаще {arguments.hz:g} Гц; глубины {state['depth']}"
        )
        state["in"] = state["out"] = state["bad"] = state["depth"] = 0
        state["decode_s"] = 0.0

    node.create_timer(10.0, report)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

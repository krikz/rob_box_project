"""HIL: поток камеры сима для мостика шлема (шаг 2b плана HIL, docs/research/2026-11-04-hil-robot-on-gazebo-data.md).

В HIL узлы зрения робота остановлены, а картинку Gazebo мост раньше не отдавал вовсе: сырой кадр 640×360 — это
0.69 МБ, пять кадров в секунду по сети робота — 3.5 МБ/с. Консоль шлема (``quest_node``) ждёт то же, что даёт
настоящая OAK-D: JPEG в ``/camera/camera/color/image_raw/compressed`` (поток ``camera_rear``, главный экран мостика).

Поэтому мост Gazebo пишет сырой кадр в частную тему песочницы ``/sim/camera/color/image_raw`` (на роботе у неё
подписчиков нет, по сети она не идёт), а этот узел отдаёт наружу только JPEG:

* не чаще ``--hz`` кадров в секунду СИМ-времени (как ``clock_relay``: при RTF 0.5 робот получит вдвое меньше кадров
  в секунду по часам стены, штампы не искажаются). Допуск — десятая часть периода: сенсор, настроенный ровно на
  эту частоту, отдаёт каждый кадр, даже когда его штамп на наносекунду раньше срока;
* только пока у темы есть подписчик — консоль подписывается, когда шлем смотрит поток; без зрителя кадры не
  кодируются и никуда не уходят.

Глубина (сенсор ``oak_depth_sensor``, ``SIM_DEPTH=true``) идёт тем же путём: сырой кадр 1280×720 — это 3,7 МБ, по сети
робота вместо него уходит PNG в миллиметрах, 16 бит, — столько же, сколько хранит OAK-D. На Vision Pi его раскрывает
``scripts/hil/vision/camera_decoder.py``.

Решения «отдавать ли кадр» и «как его сжать» — чистые функции (ADR-0148), тест tests/unit/sim/test_sim_camera_stream.py.
Узел — тонкая rclpy-обёртка :func:`main`.

  python3 -m rob_box_sim.camera_stream --hz 5 --quality 70
"""

from __future__ import annotations

import argparse
import sys
from typing import Optional

RAW_TOPIC = "/sim/camera/color/image_raw"
OUT_TOPIC = "/camera/camera/color/image_raw/compressed"
RAW_DEPTH_TOPIC = "/sim/camera/depth/image_raw"
OUT_DEPTH_TOPIC = "/camera/camera/depth/image_rect_raw/compressed"
#: Больше в 16 бит не войдёт, мм.
DEPTH_MAX_MM = 65535
DEFAULT_HZ = 5.0
DEFAULT_QUALITY = 70
#: Доля периода, которую кадру прощают: штампы сенсора Gazebo дрожат на наносекунды, а частота сенсора в HIL
#: равна частоте потока. Без допуска кадр со штампом 199.999998 мс при периоде 200 мс пропускался бы, и поток
#: шёл бы вдвое реже заданного.
PERIOD_SLACK = 0.1
#: Кадры, которые узел умеет сжимать: байт на пиксель и порядок каналов.
CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


def period_ns(hz: float) -> int:
    if not hz > 0:
        raise ValueError(f"hz должен быть > 0, получено {hz!r}")
    return int(round(1e9 / hz))


def should_publish(stamp_ns: int, last_ns: Optional[int], period: int) -> bool:
    """Отдавать ли кадр со штампом ``stamp_ns``.

    Первый кадр — всегда. Время назад (сим перезапущен) — всегда: иначе поток молчал бы, пока новое время
    не догонит старое. Иначе — когда с прошлого отданного кадра прошёл период за вычетом допуска
    :data:`PERIOD_SLACK`.
    """
    if last_ns is None or stamp_ns < last_ns:
        return True
    return stamp_ns - last_ns >= period - int(period * PERIOD_SLACK)


def checked_quality(quality: int) -> int:
    if not 1 <= quality <= 100:
        raise ValueError(f"качество JPEG — от 1 до 100, получено {quality!r}")
    return int(quality)


def frame_rows(width: int, height: int, step: int, encoding: str, data: bytes):
    """Кадр ``sensor_msgs/Image`` → массив ``height × width × каналы`` без хвостов строк; ``None`` — кадр не разобрать.

    ``step`` — байт на строку: Gazebo может дополнять строку, лишнее отбрасывается.
    """
    import numpy

    channels = CHANNELS.get(encoding)
    if channels is None or width <= 0 or height <= 0 or step < width * channels:
        return None
    if len(data) < step * height:
        return None
    rows = numpy.frombuffer(data, dtype=numpy.uint8, count=step * height).reshape(height, step)
    return rows[:, : width * channels].reshape(height, width, channels)


def encode_jpeg(width: int, height: int, step: int, encoding: str, data: bytes, quality: int) -> Optional[bytes]:
    """JPEG кадра; ``None`` — кодировка кадра незнакома или кадр короче заявленного."""
    import cv2

    pixels = frame_rows(width, height, step, encoding, data)
    if pixels is None:
        return None
    # cv2.imencode ждёт порядок BGR (или один канал).
    if encoding == "rgb8":
        pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    elif encoding == "rgba8":
        pixels = cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
    elif encoding == "bgra8":
        pixels = cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
    elif encoding == "mono8":
        pixels = pixels.reshape(height, width)
    done, encoded = cv2.imencode(".jpg", pixels, [int(cv2.IMWRITE_JPEG_QUALITY), checked_quality(quality)])
    return encoded.tobytes() if done else None


def encode_depth(width: int, height: int, step: int, encoding: str, data: bytes) -> Optional[bytes]:
    """PNG глубины в миллиметрах, 16 бит, как у OAK-D: пусто, ближе и дальше пределов сенсора — ноль.

    Gazebo отдаёт метры ``32FC1`` вдоль оси камеры и бесконечность там, где ничего нет. ``None`` — кадр не разобрать.
    """
    import cv2
    import numpy

    if encoding != "32FC1" or width <= 0 or height <= 0 or step < width * 4 or len(data) < step * height:
        return None
    metres = numpy.frombuffer(data, dtype=numpy.float32, count=step * height // 4).reshape(height, step // 4)[:, :width]
    seen = numpy.isfinite(metres) & (metres > 0)
    millimetres = numpy.zeros((height, width), dtype=numpy.uint16)
    millimetres[seen] = numpy.minimum(numpy.rint(metres[seen] * 1000.0), DEPTH_MAX_MM)
    done, encoded = cv2.imencode(".png", millimetres, [int(cv2.IMWRITE_PNG_COMPRESSION), 1])
    return encoded.tobytes() if done else None


def main(argv: Optional[list] = None) -> int:
    parser = argparse.ArgumentParser(description="JPEG-поток камеры сима для мостика шлема (HIL)")
    parser.add_argument("--hz", type=float, default=DEFAULT_HZ, help="наибольшая частота кадров по sim-времени, Гц")
    parser.add_argument("--quality", type=int, default=DEFAULT_QUALITY, help="качество JPEG, 1–100")
    arguments = parser.parse_args(argv)
    period = period_ns(arguments.hz)
    quality = checked_quality(arguments.quality)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image

    from rob_box_sim.ros_exit import shutdown_rclpy

    rclpy.init()
    node = rclpy.create_node("camera_stream", namespace="/sim")
    # Тот же профиль, что у подписки консоли (quest_node._CAMERA_QOS): надёжно, без истории, один кадр.
    reliable = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    publisher = node.create_publisher(CompressedImage, OUT_TOPIC, reliable)
    depth_publisher = node.create_publisher(CompressedImage, OUT_DEPTH_TOPIC, reliable)
    state = {"last": None, "in": 0, "out": 0, "bytes": 0, "unknown": None, "depth": 0}

    def on_image(message: Image) -> None:
        state["in"] += 1
        if publisher.get_subscription_count() == 0:
            return
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if not should_publish(stamp, state["last"], period):
            return
        jpeg = encode_jpeg(message.width, message.height, message.step, message.encoding, bytes(message.data), quality)
        if jpeg is None:
            if state["unknown"] != message.encoding:
                state["unknown"] = message.encoding
                node.get_logger().warning(
                    f"кадр {message.width}x{message.height} в кодировке {message.encoding!r} не сжимаю: "
                    f"умею {sorted(CHANNELS)}"
                )
            return
        state["last"] = stamp
        compressed = CompressedImage()
        compressed.header = message.header
        compressed.format = "jpeg"
        compressed.data = jpeg
        publisher.publish(compressed)
        state["out"] += 1
        state["bytes"] += len(jpeg)

    def on_depth(message: Image) -> None:
        """Глубина идёт с частотой своего сенсора: прореживать нечего."""
        if depth_publisher.get_subscription_count() == 0:
            return
        png = encode_depth(message.width, message.height, message.step, message.encoding, bytes(message.data))
        if png is None:
            return
        compressed = CompressedImage()
        compressed.header = message.header
        compressed.format = "16UC1; png"
        compressed.data = png
        depth_publisher.publish(compressed)
        state["depth"] += 1

    latest = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
    node.create_subscription(Image, RAW_TOPIC, on_image, latest)
    node.create_subscription(Image, RAW_DEPTH_TOPIC, on_depth, latest)

    def report() -> None:
        node.get_logger().info(
            f"поток камеры: кадров сима {state['in']}, отдано {state['out']} ({state['bytes'] // 1024} КиБ) за 10 с; "
            f"зрителей {publisher.get_subscription_count()}, не чаще {arguments.hz:g} Гц sim, JPEG {quality}; "
            f"глубины отдано {state['depth']}"
        )
        state["in"] = state["out"] = state["bytes"] = state["depth"] = 0

    node.create_timer(10.0, report)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    sys.exit(main())

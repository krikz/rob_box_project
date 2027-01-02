#!/usr/bin/env python3
"""Кормушка AprilTag потолочной камеры: прореживание + перевод в mono8.

usb_cam отдаёт ``/ceiling_camera/image_raw`` в ``yuv422_yuy2`` 640×480 15 к/с
(замер 04.11.2026). apriltag_node берёт кадр через
``cv_bridge::toCvShare(img, "mono8")``. cv_bridge 4.1.0 (Lyrical) ``yuv422_yuy2`` в
``mono8`` переводит сам (проба в контейнере ``ceiling-camera``, 21.12.2026), но кормушка
нужна и так: прореживание и выпрямление ниже. Яркость Y в YUYV лежит в каждом втором
байте — перевод здесь стоит одного среза numpy.

Нода же прореживает поток: детектору хватит ``rate_hz`` (по умолчанию 5 Гц),
а 15 к/с на Vision Pi — лишняя нагрузка.

И выпрямляет кадр (#5896): apriltag_node берёт из camera_info только fx, fy,
cx, cy (projection_matrix) и дисторсию не учитывает, а у настоящей камеры она
заметная — калибровка 11.12.2026 даёт k1 = −0,41, углы кадра сдвинуты на
13–20 px, и поза метки у края кадра врёт. Кормушка снимает дисторсию
``cv2.remap`` по той же калибровке (:class:`Rectifier`, матрица K та же) и
отдаёт camera_info с нулевой дисторсией. Дисторсии нет (сим, #5877) — кадр
идёт как есть. Выключить — параметр ``rectify: false``.

Широкая линза (#7492) калибруется моделью ``equidistant`` (``cv2.fisheye``). С той же K
от её угла осталась бы середина, поэтому выпрямленный кадр строится по
``projection_matrix`` из калибровки: там фокус короче (``ceiling_calib.py``).

Выход (одно пространство имён, image_transport ищет camera_info рядом с
картинкой):

* ``/ceiling_camera/apriltag/image``       — sensor_msgs/Image, mono8;
* ``/ceiling_camera/apriltag/camera_info`` — тот же camera_info с меткой
  времени кадра (CameraSubscriber в apriltag_node сводит их по stamp).

Потребитель обоих — apriltag_node ``ceiling_apriltag``
(docker/vision/config/ceiling-camera/launch/ceiling_apriltag.launch.py).
"""

from __future__ import annotations

import sys
from typing import List, Optional, Sequence, Tuple

import numpy as np

#: Кодировки, которые умеем перевести в mono8. Ключ — ``Image.encoding``,
#: значение — (байт на пиксель, смещение байта яркости внутри пары пикселей).
#: YUYV (yuv422_yuy2): Y0 U Y1 V — яркость в чётных байтах.
#: UYVY (yuv422):      U Y0 V Y1 — яркость в нечётных байтах.
_YUV422_LUMA_OFFSET = {"yuv422_yuy2": 0, "yuyv": 0, "yuv422": 1, "uyvy": 1}


class UnsupportedEncoding(ValueError):
    """Кадр в кодировке, которую кормушка не переводит в mono8."""


def to_mono8(encoding: str, data: bytes, width: int, height: int, step: int) -> np.ndarray:
    """Кадр ``sensor_msgs/Image`` → массив ``uint8`` формы ``(height, width)``.

    ``step`` — длина строки в байтах (может быть больше ``width × bpp``).
    """
    buf = np.frombuffer(data, dtype=np.uint8)
    if buf.size < step * height:
        raise ValueError(f"кадр короче заявленного: {buf.size} < {step}×{height}")
    rows = buf[: step * height].reshape(height, step)
    enc = encoding.lower()
    if enc == "mono8":
        return np.ascontiguousarray(rows[:, :width])
    if enc in _YUV422_LUMA_OFFSET:
        off = _YUV422_LUMA_OFFSET[enc]
        return np.ascontiguousarray(rows[:, off : off + 2 * width : 2])
    if enc in ("rgb8", "bgr8"):
        px = rows[:, : 3 * width].reshape(height, width, 3).astype(np.uint16)
        r, b = (px[..., 0], px[..., 2]) if enc == "rgb8" else (px[..., 2], px[..., 0])
        # BT.601, как cv::cvtColor(RGB2GRAY): 0.299 R + 0.587 G + 0.114 B.
        y = (r * 77 + px[..., 1] * 150 + b * 29 + 128) >> 8
        return y.astype(np.uint8)
    raise UnsupportedEncoding(f"кодировка {encoding!r} не поддерживается")


class RateGate:
    """Пропускает не чаще ``rate_hz`` кадров в секунду по времени кадра."""

    def __init__(self, rate_hz: float) -> None:
        if rate_hz <= 0:
            raise ValueError("rate_hz должен быть > 0")
        self._period = 1.0 / rate_hz
        self._last: Optional[float] = None

    def admit(self, t: float) -> bool:
        # Время назад (перезапуск камеры, сим) — начинаем отсчёт заново.
        if self._last is None or t < self._last or t - self._last >= self._period * 0.999:
            self._last = t
            return True
        return False


def has_distortion(d: Sequence[float]) -> bool:
    """В коэффициентах дисторсии camera_info есть ненулевой (сим отдаёт нули)."""
    return any(abs(float(c)) > 1e-12 for c in (d or ()))


#: Модель широкой линзы в ``camera_info`` (``cv2.fisheye``); остальное - plumb_bob.
FISHEYE_MODEL = "equidistant"


def rectified_projection(k: Sequence[float], model: str = "plumb_bob", p: Sequence[float] = ()) -> List[float]:
    """projection_matrix выпрямленного кадра (:class:`Rectifier`).

    Обычная линза - [K | 0], K та же, что у калибровки. Широкая - P из калибровки: фокус в ней короче, чтобы
    прямой кадр сохранил угол. Нет её (нули) - K, кадр тогда уже, но верный.
    """
    if model == FISHEYE_MODEL and len(p) == 12 and float(p[0]) > 0.0:
        return [float(v) for v in p]
    k = [float(v) for v in k]
    return [k[0], k[1], k[2], 0.0, k[3], k[4], k[5], 0.0, k[6], k[7], k[8], 0.0]


class Rectifier:
    """Снимает дисторсию с кадра mono8 по camera_info: у кадра остаётся камера ``projection_matrix``, только без
    изгиба, и apriltag_node считает позу по прямым лучам. У обычной линзы (plumb_bob) это та же K калибровки, у
    широкой (``equidistant``) - P с фокусом короче (:func:`rectified_projection`).

    Карты строятся один раз на калибровку и размер кадра и живут до смены camera_info: на Vision Pi остаётся один
    ``cv2.remap`` на кадр (5 Гц). OpenCV грузится при первом кадре с дисторсией — в симе его не трогаем.
    """

    def __init__(self) -> None:
        self._key: Optional[Tuple] = None
        self._maps: Optional[Tuple[np.ndarray, np.ndarray]] = None

    def apply(
        self,
        mono: np.ndarray,
        k: Sequence[float],
        d: Sequence[float],
        model: str = "plumb_bob",
        p: Sequence[float] = (),
    ) -> np.ndarray:
        """Кадр без дисторсии (той же формы); дисторсии нет — тот же кадр."""
        if not has_distortion(d):
            return mono
        import cv2  # noqa: PLC0415 — нужен только настоящей камере

        height, width = mono.shape[:2]
        straight = rectified_projection(k, model, p)
        key = (tuple(float(v) for v in k), tuple(float(v) for v in d), model, tuple(straight), width, height)
        if key != self._key:
            matrix = np.array(key[0], dtype=np.float64).reshape(3, 3)
            target = np.array(straight, dtype=np.float64).reshape(3, 4)[:, :3]
            coeffs = np.array(key[1], dtype=np.float64)
            size = (width, height)
            if model == FISHEYE_MODEL:
                coeffs = coeffs.reshape(-1, 1)[:4]
                self._maps = cv2.fisheye.initUndistortRectifyMap(
                    matrix, coeffs, np.eye(3), target, size, cv2.CV_16SC2
                )
            else:
                self._maps = cv2.initUndistortRectifyMap(matrix, coeffs, None, target, size, cv2.CV_16SC2)
            self._key = key
        return cv2.remap(mono, self._maps[0], self._maps[1], cv2.INTER_LINEAR)


#: Причина отказа rcl, когда контекст уже закрыл обработчик SIGINT (``RCL_RET_ALREADY_SHUTDOWN``).
ALREADY_SHUT_DOWN = "rcl_shutdown already called"


def shutdown_rclpy(ros) -> None:
    """Закрыть контекст rclpy, если его ещё не закрыл обработчик SIGINT (остановка контейнера ceiling-camera).

    ``if rclpy.ok(): rclpy.shutdown()`` и ``try_shutdown`` гонку не закрывают: на ``ok()`` контекст жив, к
    ``shutdown()`` его закрыл поток обработчика (rmw_zenoh закрывает сессию не мгновенно) - журнал робота
    16-17.12.2026, последний раз
    01:13:10Z: ``RCLError: failed to shutdown: rcl_shutdown already called`` трассой на каждой остановке (тот же разбег,
    что у узлов голоса, #6050; пакета инструментов в образе нет). Отказ ровно с этой причиной - штатная остановка.
    """
    try:
        ros.try_shutdown()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if ALREADY_SHUT_DOWN not in str(exc):
            raise


def stop_node(node, ros) -> None:
    """Остановка узла: ``destroy_node`` и :func:`shutdown_rclpy`; второй SIGINT на закрытии - тоже штатная остановка.

    tini шлёт SIGINT всей группе процессов (``TINI_KILL_PROCESS_GROUP``, ceiling-camera в
    ``docker/vision/docker-compose.yaml``), а ``ros2 launch`` - ещё раз своим узлам: второй сигнал приходит, пока узел
    закрывается, и поднимает ``KeyboardInterrupt`` - журнал робота 17-18.12.2026, последний раз 04:42:39Z: трасса из
    ``try_shutdown`` и «process has died … exit code -2» на каждой остановке.
    """
    try:
        node.destroy_node()
        shutdown_rclpy(ros)
    except KeyboardInterrupt:
        pass


def main(argv: Optional[list] = None) -> int:  # pragma: no cover — нужен ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    # Выход — RELIABLE: apriltag_node подписан RELIABLE, а в DDS издатель BEST_EFFORT с таким подписчиком не
    # стыкуется (аудит после Lyrical 21.12, прогон 50912142237: «данные не идут»; rmw_zenoh несовместимость прощает,
    # детекции шли 4,8 Гц). RELIABLE-издатель годится и подписчикам BEST_EFFORT. Глубина 1: старый кадр детектору не
    # нужен, а у rmw_zenoh RELIABLE + KEEP_LAST — сброс при заторе, не ожидание.
    feed_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)

    class CeilingTagFeed(Node):
        def __init__(self) -> None:
            super().__init__("ceiling_tag_feed")
            rate = float(self.declare_parameter("rate_hz", 5.0).value)
            in_image = self.declare_parameter("input_image", "/ceiling_camera/image_raw").value
            in_info = self.declare_parameter("input_camera_info", "/ceiling_camera/camera_info").value
            out_ns = self.declare_parameter("output_ns", "/ceiling_camera/apriltag").value
            self._rectify = bool(self.declare_parameter("rectify", True).value)
            self._rectifier = Rectifier()
            self._gate = RateGate(rate)
            self._info: Optional[CameraInfo] = None
            self._warned: set = set()
            self._pub_img = self.create_publisher(Image, f"{out_ns}/image", feed_qos)
            self._pub_info = self.create_publisher(CameraInfo, f"{out_ns}/camera_info", feed_qos)
            self.create_subscription(CameraInfo, in_info, self._on_info, qos_profile_sensor_data)
            self.create_subscription(Image, in_image, self._on_image, qos_profile_sensor_data)
            self.get_logger().info(f"{in_image} → {out_ns}/image (mono8, ≤{rate:g} Гц)")

        def _warn_once(self, key: str, text: str) -> None:
            if key not in self._warned:
                self._warned.add(key)
                self.get_logger().warning(text)

        def _on_info(self, msg: CameraInfo) -> None:
            self._info = msg

        def _on_image(self, msg: Image) -> None:
            if self._info is None:
                self._warn_once("no_info", "нет camera_info — кадры не отдаю")
                return
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if not self._gate.admit(t):
                return
            try:
                mono = to_mono8(msg.encoding, bytes(msg.data), msg.width, msg.height, msg.step)
            except ValueError as exc:
                self._warn_once(f"enc:{msg.encoding}", f"кадр пропущен: {exc}")
                return
            info = self._info
            if (info.width, info.height) != (msg.width, msg.height):
                self._warn_once(
                    "size",
                    f"camera_info {info.width}×{info.height} ≠ кадр {msg.width}×{msg.height}: "
                    "поза тегов будет неверной, нужна калибровка "
                    "(docs/guides/ceiling-camera-calibration.md)",
                )
            info = self._straight(info, msg.header)
            if info is not self._info:
                source = self._info
                mono = self._rectifier.apply(mono, source.k, source.d, source.distortion_model, source.p)
            out = Image()
            out.header = msg.header
            out.height, out.width = mono.shape
            out.encoding = "mono8"
            out.is_bigendian = 0
            out.step = out.width
            out.data = mono.tobytes()
            info.header = msg.header
            self._pub_info.publish(info)
            self._pub_img.publish(out)

        def _straight(self, info: CameraInfo, header) -> CameraInfo:
            """camera_info кадра для детектора: с дисторсией и ``rectify`` — копия с нулевой дисторсией и камерой
            выпрямленного кадра в K и P (кадр выпрямит :class:`Rectifier`); без дисторсии или с ``rectify: false`` —
            та же, что от камеры."""
            if not (self._rectify and has_distortion(info.d)):
                return info
            if "rectify" not in self._warned:
                self._warned.add("rectify")
                self.get_logger().info(
                    f"выпрямляю кадр по калибровке: {info.distortion_model} D={list(info.d)} (#5896)"
                )
            out = CameraInfo()
            out.header = header
            out.height, out.width = info.height, info.width
            # Кадр теперь прямой: plumb_bob с нулями. Нули у equidistant значили бы не «прямой», а «рыбий глаз».
            out.distortion_model = "plumb_bob"
            out.d = [0.0] * 5
            out.p = rectified_projection(info.k, info.distortion_model, info.p)
            out.k, out.r = [out.p[i] for i in (0, 1, 2, 4, 5, 6, 8, 9, 10)], list(info.r)
            out.binning_x, out.binning_y, out.roi = info.binning_x, info.binning_y, info.roi
            return out

    rclpy.init(args=argv)
    node = CeilingTagFeed()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop_node(node, rclpy)
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main(sys.argv))

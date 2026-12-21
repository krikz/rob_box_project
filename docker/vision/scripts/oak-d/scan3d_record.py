#!/usr/bin/env python3
"""Взведённая 3D-съёмка OAK-D: `ros2 bag record` пишет, только пока робот движется (#5311).

Запускается в контейнере oak-d через ros_tool.sh — обычно его запускает scan3d.sh на хосте Vision:

    docker exec oak-d /ros_scripts/ros_tool.sh -t 1260 \
        python3 /scripts/scan3d_record.py --seconds 1200 --out /tmp/scan3d/<имя>

Что пишется (mcap, по куску на каждое движение, каталоги seg0, seg1, …): глубина `compressedDepth` (PNG 16 бит,
мм), цвет JPEG, оба `camera_info`, `/tf`, `/tf_static`, ICP-одометрия `/odom`, лидар `/scan` и колёсная одометрия.
Сжатая глубина — 245 КБ на кадр 1280×720 против 1,8 МБ сырой; запись — около 2,2 МБ/с (робот, 21.12.2026).

Когда пишется. seg0 — несколько секунд неподвижного кадра сразу после взвода. Дальше кусок начинается, когда
поехали колёса (|wz| > 0,03 рад/с или |vx| > 0,01 м/с по /diff_drive_controller/odom) или сдвинулась ICP-одометрия
(поворот больше 2,5° или сдвиг больше 2,5 см за 1,5 с: так ловится и робот, которого везут руками или пультом), и
кончается через --idle-end секунд покоя. Запуск `ros2 bag` занимает 1–2 с, начало движения покрывает кадр покоя.

Конец взвода: --seconds, файл <out>/stop или SIGINT/SIGTERM. Журнал — в stdout, строки с меткой времени UTC.
"""

from __future__ import annotations

import argparse
import collections
import math
import os
import signal
import subprocess
import sys
import time

TOPICS = (
    "/camera/camera/depth/image_rect_raw/compressedDepth",
    "/camera/camera/color/image_raw/compressed",
    "/camera/camera/color/camera_info",
    "/camera/camera/depth/camera_info",
    "/tf",
    "/tf_static",
    "/odom",
    "/scan",
    "/diff_drive_controller/odom",
)


class MotionGate:
    """Движется ли робот: по командной скорости колёс или по сдвигу ICP-одометрии за короткое окно."""

    def __init__(
        self,
        idle_end: float = 8.0,
        wheel_wz: float = 0.03,
        wheel_vx: float = 0.01,
        icp_window: float = 1.5,
        icp_turn_deg: float = 2.5,
        icp_move_m: float = 0.025,
    ) -> None:
        self.idle_end = idle_end
        self.wheel_wz = wheel_wz
        self.wheel_vx = wheel_vx
        self.icp_window = icp_window
        self.icp_turn = math.radians(icp_turn_deg)
        self.icp_move = icp_move_m
        self.last_motion: float | None = None
        self.reason = ""
        self._icp: collections.deque[tuple[float, float, float, float]] = (
            collections.deque()
        )

    def wheel(self, now: float, vx: float, wz: float) -> None:
        if abs(wz) > self.wheel_wz or abs(vx) > self.wheel_vx:
            self.last_motion = now
            self.reason = f"колёса vx={vx:.3f} wz={wz:.3f}"

    def icp(self, now: float, x: float, y: float, yaw: float) -> None:
        self._icp.append((now, x, y, yaw))
        while self._icp and now - self._icp[0][0] > self.icp_window:
            self._icp.popleft()
        if len(self._icp) < 3 or now - self._icp[0][0] < self.icp_window * 0.5:
            return
        _, x0, y0, yaw0 = self._icp[0]
        turned = abs(math.remainder(yaw - yaw0, 2 * math.pi))
        moved = math.hypot(x - x0, y - y0)
        if turned > self.icp_turn or moved > self.icp_move:
            self.last_motion = now
            self.reason = f"ICP {math.degrees(turned):.1f}° {moved:.3f} м"

    def moving(self, now: float) -> bool:
        return self.last_motion is not None and now - self.last_motion <= self.idle_end


class Armed:
    """Куски записи: неподвижный seg0 сразу, дальше кусок на каждое движение."""

    def __init__(
        self, gate: MotionGate, start, stop, static_seconds: float = 4.0
    ) -> None:
        self.gate = gate
        self._start = start
        self._stop = stop
        self.static_seconds = static_seconds
        self.segment = -1
        self.recording = False
        self._static_until: float | None = None

    def begin(self, now: float) -> None:
        self._open(now)
        self._static_until = now + self.static_seconds

    def step(self, now: float) -> None:
        moving = self.gate.moving(now)
        if not self.recording and moving:
            self._open(now)
            self._static_until = None
        elif (
            self.recording
            and not moving
            and (self._static_until is None or now >= self._static_until)
        ):
            self.close()

    def close(self) -> None:
        if self.recording:
            self._stop(self.segment)
            self.recording = False

    def _open(self, now: float) -> None:
        self.segment += 1
        self.recording = True
        self._start(self.segment)


def yaw_of(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def say(message: str) -> None:
    print(time.strftime("%H:%M:%SZ", time.gmtime()) + " " + message, flush=True)


def directory_mb(path: str) -> float:
    total = 0
    for root, _, names in os.walk(path):
        total += sum(os.path.getsize(os.path.join(root, name)) for name in names)
    return total / 1e6


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "--seconds", type=float, default=1200.0, help="сколько держать взвод"
    )
    parser.add_argument(
        "--out",
        required=True,
        help="каталог записи в контейнере, например /tmp/scan3d/<имя>",
    )
    parser.add_argument(
        "--static",
        type=float,
        default=4.0,
        help="секунд неподвижного кадра сразу после взвода",
    )
    parser.add_argument(
        "--idle-end", type=float, default=8.0, help="секунд покоя до конца куска"
    )
    args = parser.parse_args(argv)

    import rclpy  # noqa: PLC0415 - ROS нужен только живому запуску, тесты берут MotionGate и Armed
    from nav_msgs.msg import Odometry  # noqa: PLC0415
    from rclpy.signals import SignalHandlerOptions  # noqa: PLC0415

    os.makedirs(args.out, exist_ok=True)
    stop_file = os.path.join(args.out, "stop")
    stopping: list[int] = []
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stopping.append(signum))

    processes: dict[int, subprocess.Popen] = {}

    def start(segment: int) -> None:
        path = os.path.join(args.out, f"seg{segment}")
        log = open(
            os.path.join(args.out, f"seg{segment}.log"), "w"
        )  # noqa: SIM115 - живёт вместе с процессом
        processes[segment] = subprocess.Popen(
            ["ros2", "bag", "record", "-s", "mcap", "-o", path, "--topics", *TOPICS],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        say(f"seg{segment} начат ({gate.reason or 'неподвижный кадр'})")

    def stop(segment: int) -> None:
        process = processes.pop(segment)
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        size = directory_mb(os.path.join(args.out, f"seg{segment}"))
        say(f"seg{segment} кончен: код {process.returncode}, {size:.1f} МБ")

    gate = MotionGate(idle_end=args.idle_end)
    armed = Armed(gate, start, stop, static_seconds=args.static)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("scan3d_record")
    node.create_subscription(
        Odometry,
        "/diff_drive_controller/odom",
        lambda m: gate.wheel(
            time.monotonic(), m.twist.twist.linear.x, m.twist.twist.angular.z
        ),
        50,
    )

    def on_icp(message) -> None:
        if message.pose.covariance[0] >= 9999.0:
            return
        pose = message.pose.pose
        gate.icp(
            time.monotonic(), pose.position.x, pose.position.y, yaw_of(pose.orientation)
        )

    node.create_subscription(Odometry, "/odom", on_icp, 20)
    say(f"взведено на {args.seconds:.0f} с, запись в {args.out}")
    armed.begin(time.monotonic())
    deadline = time.monotonic() + args.seconds
    next_beat = time.monotonic() + 30.0
    reason = "срок"
    while time.monotonic() < deadline:
        if stopping:
            reason = "сигнал"
            break
        if os.path.exists(stop_file):
            reason = "файл stop"
            break
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        armed.step(now)
        if now >= next_beat:
            say(
                f"жду: кусков {armed.segment + 1}, пишу сейчас: {'да' if armed.recording else 'нет'}"
            )
            next_beat = now + 30.0
    armed.close()
    node.destroy_node()
    rclpy.try_shutdown()
    say(
        f"конец взвода ({reason}): кусков {armed.segment + 1}, всего {directory_mb(args.out):.1f} МБ"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

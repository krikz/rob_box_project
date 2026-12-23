#!/usr/bin/env python3
"""wheel_speed_probe — едут ли колёса с заданной скоростью: команда против тахометра VESC, робот на подставке (#6750).

Зачем. На медленном ходу скорость, которую VESC с датчиками Холла шлёт в статусе 1, ложно проваливается
(``docs/packages/vesc_nexus/VESC_MCCONF.md``). Из неё берутся и обратная связь регулятора, и ``/joint_states``,
поэтому по ним ошибки не видно: 22.12.2026 ПЗ на 0,05 м/с крутился на 14 % быстрее команды, а в среднем
``/joint_states`` показывал команду. Тахометр того же VESC считает шаги ротора и в провалах их не теряет —
настоящая скорость здесь по нему (статус 5 с шины CAN).

Что делает. Через вход twist_mux ``/cmd_vel_web`` (пульт и сторож главнее) каждая скорость ``--speeds`` вперёд и
назад по ``--duration`` секунд со стоянкой между ними. Ступень разбирается без разгона (``SKIP_START_S``) и хвоста:
команда, скорость по тахометру, скорость по ``/joint_states`` — на каждое колесо.

Только на подставке, колёса в воздухе: места скрипт не проверяет. Страховка — поза ICP: сдвинулась или пропала —
ноль и код 2. Перед запуском — слово на доске, крутятся все четыре колеса::

    docker exec rtabmap /ros_scripts/ros_tool.sh -t 120 python3 /scripts/wheel_speed_probe.py \\
        --save /tmp/wheel_speed_probe.json

Вокруг робота — свободно: ближе 0,4 м от корпуса сторож близости замедлит или остановит колёса, и ступени не будет.

Код 0 — каждое колесо в пределах ``--tolerance`` от команды, 1 — есть колесо за пределом или без кадров тахометра,
2 — не начато, прервано или ступень не состоялась. На полу скорость проверяет ``drive_calibration.py`` — по ICP.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import socket
import statistics
import struct
import sys
import time
from dataclasses import asdict, dataclass
from itertools import groupby
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from drive_calibration import (
    DATA_WAIT_S,
    DEFAULT_CMD_TOPIC,
    DEFAULT_CONFIG_DIR,
    DEFAULT_JOINTS_TOPIC,
    DEFAULT_ODOM_TOPIC,
    DRIVE_RATE_HZ,
    LOST_COVARIANCE,
    load_robot,
    yaw_from_quaternion,
)

PROCESS_NAME = "wheel_speed_probe"

#: Колесо -> (подпись, id VESC), как в ``rob_box_ros2_control.xacro``.
WHEELS: Dict[str, Tuple[str, int]] = {
    "left_front_wheel_joint": ("ЛП", 49),
    "right_front_wheel_joint": ("ПП", 94),
    "left_rear_wheel_joint": ("ЛЗ", 81),
    "right_rear_wheel_joint": ("ПЗ", 124),
}
#: Шагов тахометра на оборот колеса: 6 на электрический оборот × пары полюсов × редуктор (оттуда же).
STEPS_PER_TURN = 6 * 15 * 2.87742

STATUS_5 = 27  # статус VESC: int32 шаги тахометра, int16 вольты × 10
CAN_FRAME = struct.Struct("=IB3x8s")
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_EFF_MASK = 0x1FFFFFFF

DEFAULT_SPEEDS = (0.05, 0.10, 0.20)  # м/с
MAX_SPEED = 0.5
DEFAULT_DURATION_S = 8.0
MIN_DURATION_S = 3.0
DEFAULT_SETTLE_S = 1.5
DEFAULT_TOLERANCE = 0.05
#: Разгон в начале ступени и хвост команды в конце в счёт не идут, с.
SKIP_START_S = 1.0
SKIP_END_S = 0.2
#: Меньше кадров тахометра в ступени (их 5 в секунду) — скорости нет.
MIN_TACHO_SAMPLES = 5
#: Все колёса ниже этой доли команды — до них дошла не вся команда, о самих колёсах ступень не говорит.
STAGE_SHARE = 0.8

#: Поза ICP ушла дальше этого от старта — робот не на подставке.
MAX_SHIFT_M = 0.03
MAX_TURN_RAD = math.radians(3.0)
#: Поза ICP старше этого — страховке не на что опереться.
MAX_POSE_AGE_S = 0.5

Series = List[Tuple[float, float]]
Pose = Tuple[float, float, float, float]  # время приёма, x, y, курс


def say(message: str) -> None:
    print(f"[{PROCESS_NAME}] {message}", file=sys.stderr, flush=True)


# ── План ─────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Stage:
    """Ступень: команда всем колёсам, м/с, и её время от начала прогона, с."""

    speed: float
    begin: float
    end: float


def build_plan(speeds: Sequence[float], duration: float, settle: float) -> List[Stage]:
    """Каждая скорость вперёд и назад, перед каждой ступенью и в конце — стоянка ``settle``."""
    stages: List[Stage] = []
    moment = settle
    for speed in (sign * speed for speed in speeds for sign in (1.0, -1.0)):
        stages.append(Stage(speed, moment, moment + duration))
        moment += duration + settle
    return stages


def command_at(plan: Sequence[Stage], elapsed: float, settle: float) -> Optional[float]:
    """Скорость на этот момент прогона; ``None`` — план кончился."""
    for stage in plan:
        if stage.begin <= elapsed < stage.end:
            return stage.speed
    return 0.0 if elapsed < plan[-1].end + settle else None


def stand_verdict(origin: Pose, last: Pose, now: float) -> str:
    """Пусто — крутить можно; иначе почему стоп: робот сдвинулся или свежей позы нет."""
    age = now - last[0]
    if not age <= MAX_POSE_AGE_S:
        return f"поза ICP старше {MAX_POSE_AGE_S:g} с ({age:.1f} с): не видно, что робот на подставке"
    shift = math.hypot(last[1] - origin[1], last[2] - origin[2])
    turn = abs(math.remainder(last[3] - origin[3], 2.0 * math.pi))
    if not (shift <= MAX_SHIFT_M and turn <= MAX_TURN_RAD):
        return f"робот сдвинулся на {shift:.3f} м и {math.degrees(turn):.1f}° по ICP: он не на подставке"
    return ""


# ── Шина CAN ─────────────────────────────────────────────────────────────────


def open_bus(interface: str) -> socket.socket:
    """Сокет без ожидания, ядро отдаёт ему только статус 5.

    В маске нет бита ошибок (0x20000000): с ним ядро считает фильтр фильтром кадров ошибок, и данных не будет.
    """
    bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    rule = struct.pack("=II", CAN_EFF_FLAG | (STATUS_5 << 8), CAN_EFF_FLAG | CAN_RTR_FLAG | (CAN_EFF_MASK & ~0xFF))
    bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, rule)
    bus.bind((interface,))
    bus.setblocking(False)
    return bus


def drain_tacho(bus: socket.socket, now: float, tacho: Dict[int, Series]) -> None:
    """Все накопившиеся кадры статуса 5 — в ряды ``{id VESC: [(время, шаги)]}``."""
    while True:
        try:
            ident, length, data = CAN_FRAME.unpack(bus.recv(CAN_FRAME.size))
        except BlockingIOError:
            return
        ident &= CAN_EFF_MASK
        if ident >> 8 == STATUS_5 and length >= 4:
            tacho.setdefault(ident & 0xFF, []).append((now, float(struct.unpack_from(">i", data)[0])))


# ── Разбор ───────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class WheelResult:
    """Колесо на ступени, м/с: команда, настоящая скорость по тахометру, скорость из ``/joint_states``."""

    wheel: str
    command: float
    tacho: Optional[float]
    reported: Optional[float]

    @property
    def error(self) -> Optional[float]:
        """На какую долю команды колесо быстрее (+) или медленнее (−)."""
        return None if self.tacho is None else self.tacho / self.command - 1.0


def slope(samples: Series) -> Optional[float]:
    """Наклон ряда методом наименьших квадратов, единиц в секунду: шаги целые, по двум крайним замерам было бы грубо."""
    if len(samples) < MIN_TACHO_SAMPLES:
        return None
    mean_t = statistics.fmean(t for t, _ in samples)
    mean_y = statistics.fmean(y for _, y in samples)
    spread = sum((t - mean_t) ** 2 for t, _ in samples)
    if spread <= 0.0:
        return None
    return sum((t - mean_t) * (y - mean_y) for t, y in samples) / spread


def judge(
    stage: Stage, started: float, tacho: Dict[int, Series], joints: Dict[str, Series], wheel_radius: float
) -> List[WheelResult]:
    """Все колёса на одной ступени: окно без разгона и хвоста."""
    begin, end = started + stage.begin + SKIP_START_S, started + stage.end - SKIP_END_S

    def window(series: Series) -> Series:
        return [(t, value) for t, value in series if begin <= t <= end]

    results = []
    for wheel, (_, can_id) in WHEELS.items():
        steps = slope(window(tacho.get(can_id, [])))
        rates = [value for _, value in window(joints.get(wheel, []))]
        results.append(
            WheelResult(
                wheel,
                stage.speed,
                None if steps is None else steps / STEPS_PER_TURN * 2.0 * math.pi * wheel_radius,
                statistics.fmean(rates) * wheel_radius if rates else None,
            )
        )
    return results


def not_driven(stage: Sequence[WheelResult]) -> bool:
    """Команда до колёс не дошла: отстали все разом, и видят это и тахометр, и ``/joint_states``.

    Неисправность у каждого колеса своя, а ``/joint_states`` регулятор держит на команде — пока она приходит.
    """
    speeds = [speed for result in stage for speed in (result.tacho, result.reported) if speed is not None]
    return bool(speeds) and all(speed / stage[0].command < STAGE_SHARE for speed in speeds)


def format_report(results: Sequence[WheelResult], tolerance: float) -> Tuple[str, int]:
    """Таблица, вывод и код выхода: 0 — все в пределах ``tolerance``, 1 — есть колесо вне, 2 — ступень сорвана."""
    lines = ["команда, м/с | колесо | по тахометру | к команде | /joint_states"]
    bad, skipped = [], []
    for command, wheels in groupby(results, key=lambda result: result.command):
        stage = list(wheels)
        driven = not not_driven(stage)
        if not driven:
            skipped.append(f"{command:+.2f}")
        for result in stage:
            label = WHEELS[result.wheel][0]
            reported = "нет" if result.reported is None else f"{result.reported:+.4f}"
            if result.error is None:
                lines.append(f"{command:+12.3f} | {label:<6} | {'нет':>12} | {'—':>9} | {reported}")
                bad.append(f"{label} на {command:+.2f} — нет кадров тахометра")
                continue
            lines.append(f"{command:+12.3f} | {label:<6} | {result.tacho:+12.4f} | {result.error:+8.1%} | {reported}")
            if driven and abs(result.error) > tolerance:
                bad.append(f"{label} на {command:+.2f} — {result.error:+.1%}")
    if bad:
        lines.append(f"за пределом ±{tolerance:.0%} от команды: " + "; ".join(bad))
    if skipped:
        lines.append(
            f"не состоялись ступени {', '.join(skipped)}: команда до колёс не дошла — её перекрыл сторож близости "
            "или пульт. Освободи место вокруг робота на 0,4 м и повтори"
        )
    if not bad and not skipped:
        lines.append(f"все колёса в пределах ±{tolerance:.0%} от команды")
    return "\n".join(lines), 1 if bad else 2 if skipped else 0


# ── ROS ──────────────────────────────────────────────────────────────────────


def run(arguments: argparse.Namespace) -> int:
    """Прогон плана и разбор."""
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState

    robot = load_robot(arguments.config_dir)
    for note in robot.notes:
        say(note)
    stopping: List[int] = []
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stopping.append(signum))
    node = rclpy.create_node(PROCESS_NAME)
    tacho: Dict[int, Series] = {}
    joints: Dict[str, Series] = {}
    poses: List[Pose] = []

    def on_joints(message: JointState) -> None:
        now = time.monotonic()
        for name, velocity in zip(message.name, message.velocity):
            if name in WHEELS:
                joints.setdefault(name, []).append((now, velocity))

    def on_icp(message: Odometry) -> None:
        if not message.pose.covariance[0] < LOST_COVARIANCE:  # потерянная одометрия (и NaN) — не поза
            return
        position, turn = message.pose.pose.position, message.pose.pose.orientation
        poses.append((time.monotonic(), position.x, position.y, yaw_from_quaternion(turn.x, turn.y, turn.z, turn.w)))
        del poses[:-5]

    node.create_subscription(JointState, arguments.joints_topic, on_joints, 100)
    node.create_subscription(Odometry, arguments.odom_topic, on_icp, 20)
    publisher = node.create_publisher(Twist, arguments.cmd_topic, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def send(speed: float) -> None:
        message = Twist()
        message.linear.x = speed
        publisher.publish(message)

    plan = build_plan(arguments.speeds, arguments.duration, arguments.settle)
    refused, started = "", 0.0
    bus = open_bus(arguments.can)
    try:
        wait_until = time.monotonic() + DATA_WAIT_S
        while not stopping and time.monotonic() < wait_until and not (poses and joints and tacho):
            executor.spin_once(timeout_sec=0.05)
            drain_tacho(bus, time.monotonic(), tacho)
        missing = [
            name
            for name, data in (
                (arguments.odom_topic, poses),
                (arguments.joints_topic, joints),
                (f"статуса 5 на {arguments.can}", tacho),
            )
            if not data
        ]
        if missing:
            refused = f"не начинаю: за {DATA_WAIT_S:g} с нет " + ", ".join(missing)
        else:
            say(f"{len(plan)} ступеней, {plan[-1].end + arguments.settle:.0f} с, вход {arguments.cmd_topic}")
            origin, started = poses[-1], time.monotonic()
            next_tick = started
        while not stopping and not refused:
            executor.spin_once(timeout_sec=0.01)
            now = time.monotonic()
            drain_tacho(bus, now, tacho)
            if now < next_tick:
                continue
            next_tick = now + 1.0 / DRIVE_RATE_HZ
            refused = stand_verdict(origin, poses[-1], now)
            command = command_at(plan, now - started, arguments.settle)
            if refused or command is None:
                break
            send(command)
    finally:
        for _ in range(10):
            send(0.0)
            time.sleep(0.02)
        bus.close()
        node.destroy_node()
        rclpy.shutdown()

    if refused or stopping:
        say(refused or "прервано сигналом")
        return 2
    results = [result for stage in plan for result in judge(stage, started, tacho, joints, robot.wheel_radius)]
    text, code = format_report(results, arguments.tolerance)
    print(text, flush=True)
    if arguments.save:
        Path(arguments.save).write_text(
            json.dumps(
                {
                    "plan": [asdict(stage) for stage in plan],
                    "started": started,
                    "results": [{**asdict(result), "error": result.error} for result in results],
                    "tacho": tacho,
                    "joints": joints,
                }
            ),
            encoding="utf-8",
        )
        say(f"запись: {arguments.save}")
    return code


def _speeds(text: str) -> Tuple[float, ...]:
    values = tuple(float(item) for item in text.split(","))
    if not all(0.0 < value <= MAX_SPEED for value in values):
        raise argparse.ArgumentTypeError(f"скорости — больше 0 и не выше {MAX_SPEED:g} м/с")
    return values


def _duration(text: str) -> float:
    value = float(text)
    if not value >= MIN_DURATION_S:
        raise argparse.ArgumentTypeError(f"ступень — не короче {MIN_DURATION_S:g} с")
    return value


def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--speeds", type=_speeds, default=DEFAULT_SPEEDS, help="м/с через запятую")
    parser.add_argument("--duration", type=_duration, default=DEFAULT_DURATION_S, help="длительность ступени, с")
    parser.add_argument("--settle", type=float, default=DEFAULT_SETTLE_S, help="стоянка между ступенями, с")
    parser.add_argument("--tolerance", type=float, default=DEFAULT_TOLERANCE, help="допуск к команде, доля")
    parser.add_argument("--can", default="can0", help="интерфейс CAN")
    parser.add_argument("--cmd-topic", default=DEFAULT_CMD_TOPIC)
    parser.add_argument("--joints-topic", default=DEFAULT_JOINTS_TOPIC)
    parser.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC, help="лидарная одометрия: страховка")
    parser.add_argument("--config-dir", default=DEFAULT_CONFIG_DIR, help="откуда радиус колеса")
    parser.add_argument("--save", default="", help="файл JSON: ступени, разбор, сырые ряды")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    arguments = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        return run(arguments)
    except OSError as error:  # шина CAN не открылась или упала на ходу: ноль колёсам уже ушёл
        say(f"прервано: {error}")
        return 2


if __name__ == "__main__":
    sys.exit(main())

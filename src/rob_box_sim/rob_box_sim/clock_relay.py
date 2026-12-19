"""HIL: прореженный /clock для робота (эпик #4371, план docs/research/2026-11-04-hil-robot-on-gazebo-data.md §8.5 п.6).

Gazebo Fortress публикует /clock на каждом шаге физики (max_step_size 1 мс → 1 кГц; замер
§8.5: 999.985 Гц). В HIL каждая sim-нода Main Pi (~10 шт.) получает 1000 сообщений/с и
обрабатывает их (/clock → TimeSource → таймеры). Первый живой прогон: load average Main Pi
30 при 4 ядрах.

Решение: мост пишет сырой 1 кГц в ``/sim/clock_raw`` (на роботе подписчиков нет), а этот
узел отдаёт в ``/clock`` не чаще одного сообщения на
``period`` СИМ-времени (по умолчанию 10 мс = 100 Гц). Физика и RTF не меняются —
Gazebo об узле не знает. Прореживание по sim-времени, а не по wall: при RTF 0.5 робот
получит 50 Гц wall (те же 100 Гц sim), время в /clock не искажается.

Решение «публиковать или нет» — чистая функция :func:`should_publish` (ADR-0148),
тест tests/unit/sim/test_sim_clock_relay.py. Узел — тонкая rclpy-обёртка :func:`main`.

«Замок HIL» для мостика (ADR-0178 §4, Э2; контракт с консолью — доска 18.12 00:45Z/01:01Z): узел живёт ровно пока
HIL включён, поэтому он же раз в :data:`STATE_PERIOD_S` шлёт ``/hil/state`` (``std_msgs/String``, volatile)::

    {"v": 1, "on": true, "world": "building_recess", "since": 1797550000.0, "rtf": 0.91}

``world`` — имя файла мира (короткое ASCII, как ждёт консоль), ``since`` — когда узел поднялся (unix, с), ``rtf`` —
сколько сим-секунд прошло за секунду стены за последние :data:`STATE_PERIOD_S` (нет сим-времени — поля нет). При
останове — одно ``{"v": 1, "on": false}``, если успеет; консоль и без него гасит «стенд» по молчанию дольше 6 с.

  python3 -m rob_box_sim.clock_relay --hz 100 --world /path/building_recess.sdf
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time

RAW_TOPIC = "/sim/clock_raw"
OUT_TOPIC = "/clock"
DEFAULT_HZ = 100.0

#: «Замок HIL» для мостика: тема, версия контракта, период, с.
STATE_TOPIC = "/hil/state"
STATE_VERSION = 1
STATE_PERIOD_S = 2.0
#: Короче этого окна стены RTF не считаем (мало данных), с.
RTF_MIN_WALL_S = 0.5
#: Имя мира, которое принимает консоль (``rob_box_quest.core.hil_state``).
_WORLD_RE = re.compile(r"[A-Za-z0-9_.\-]{1,48}")


def period_ns(hz: float) -> int:
    if not hz > 0:
        raise ValueError(f"hz должен быть > 0, получено {hz!r}")
    return int(round(1e9 / hz))


def should_publish(stamp_ns: int, last_ns: int | None, period: int) -> bool:
    """Отдавать ли отсчёт ``stamp_ns``.

    Первый отсчёт — всегда. Время назад (сброс сима) — всегда: иначе робот остался бы
    в «будущем», и /clock замолчал бы до перегона старого времени.
    """
    if last_ns is None or stamp_ns < last_ns:
        return True
    return stamp_ns - last_ns >= period


def world_label(path: str | None) -> str | None:
    """Имя мира для мостика: имя файла без расширения (``.../building_recess.sdf`` → ``building_recess``); не
    короткое ASCII-имя или пусто — ``None`` (поле ``world`` консоль тогда не показывает)."""
    if not path:
        return None
    name = os.path.splitext(os.path.basename(str(path).rstrip("/")))[0]
    return name if _WORLD_RE.fullmatch(name) else None


def rtf(first: tuple[float, float] | None, last: tuple[float, float] | None) -> float | None:
    """Сим-секунд за секунду стены между парами ``(стена, сим)``; окно короче :data:`RTF_MIN_WALL_S`, сим назад
    (сброс) или пар нет — ``None``."""
    if first is None or last is None:
        return None
    wall = last[0] - first[0]
    sim = last[1] - first[1]
    if wall < RTF_MIN_WALL_S or sim < 0:
        return None
    return sim / wall


def state_payload(world: str | None, since: float, rate: float | None, on: bool = True) -> str:
    """JSON ``/hil/state``. ``on=False`` — одно сообщение при останове: только версия и ``on``."""
    data: dict[str, object] = {"v": STATE_VERSION, "on": on}
    if on:
        if world:
            data["world"] = world
        data["since"] = round(float(since), 1)
        if rate is not None:
            data["rtf"] = round(rate, 2)
    return json.dumps(data, ensure_ascii=False)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Прореживание /clock Gazebo для HIL")
    ap.add_argument("--hz", type=float, default=DEFAULT_HZ, help="частота /clock по sim-времени, Гц")
    ap.add_argument("--world", default="", help="файл мира: его имя уходит в /hil/state")
    args = ap.parse_args(argv)
    period = period_ns(args.hz)
    world = world_label(args.world)
    since = time.time()

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    from rob_box_sim.ros_exit import publish_on_exit, shutdown_rclpy

    rclpy.init()
    # use_sim_time False: узел сам источник времени, на /clock подписываться ему нельзя.
    node = rclpy.create_node("clock_relay", namespace="/sim")
    pub = node.create_publisher(
        Clock, OUT_TOPIC,
        QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1),
    )
    state = {"last": None, "in": 0, "out": 0}
    hil_pub = node.create_publisher(
        String, STATE_TOPIC,
        QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=1,
        ),
    )
    #: Пары (стена, сим) для RTF: первая в окне и последняя.
    window: dict[str, tuple[float, float] | None] = {"first": None, "last": None}

    def on_clock(msg: Clock) -> None:
        stamp = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        state["in"] += 1
        pair = (time.monotonic(), stamp / 1e9)
        if window["first"] is None:
            window["first"] = pair
        window["last"] = pair
        if should_publish(stamp, state["last"], period):
            state["last"] = stamp
            state["out"] += 1
            pub.publish(msg)

    node.create_subscription(
        Clock, RAW_TOPIC, on_clock,
        QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10),
    )

    def report() -> None:
        node.get_logger().info(
            f"/clock relay: in={state['in']} out={state['out']} за 10 с (цель {args.hz:g} Гц sim)")
        state["in"] = state["out"] = 0

    node.create_timer(10.0, report)

    def publish_state() -> None:
        rate = rtf(window["first"], window["last"])
        window["first"] = window["last"]
        hil_pub.publish(String(data=state_payload(world, since, rate)))

    node.create_timer(STATE_PERIOD_S, publish_state)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Контекст уже закрыт - не беда: консоль погасит «стенд» по молчанию дольше 6 с.
        publish_on_exit(lambda: hil_pub.publish(String(data=state_payload(world, since, None, on=False))))
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    sys.exit(main())

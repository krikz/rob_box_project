"""Серия стыковок в симе (#6302, опыт 20.12.2026): старт → ``DockRobot`` → промах по правде Gazebo → ``UndockRobot``.

Мир ``polygon_dock``, ``docker/sim/compose.dock.yaml``. Промах считается от позы базы робота, стоящего на станции задом
(``apriltag_world.docked_base_pose(POLYGON_DOCK)`` — тест держит равенство с умолчанием ``DOCKED``).

    python3 dock_bench.py [--out /results] [--label метка]
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

from rob_box_sim.ros_exit import shutdown_rclpy

DOCKED = (-1.0164, 1.0, 0.0)
STARTS = (
    (1.2, -1.8, 0.0),
    (0.8, 2.0, -math.pi / 2),
    (1.5, 0.8, math.pi),
    (-0.6, -2.0, math.pi / 2),
    (0.3, 0.0, 0.0),
)
FIELDS = ("label", "run", "start_x", "start_y", "start_yaw_deg", "nav_status", "docked", "error_code", "retries",
          "time_s", "err_xy_m", "err_yaw_deg", "undocked", "undock_moved_m")
#: Съезд, сдвинувший базу по правде меньше этого, — пустой успех: сервер счёл робота «не на станции»
#: (``isDocked()`` по своей оценке, промах больше ``docking_threshold``) и съезд не выполнял (проба Шкипера 20.12).
UNDOCK_MOVED_MIN_M = 0.10


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def miss(truth: tuple[float, float, float], docked: tuple[float, float, float] = DOCKED) -> tuple[float, float]:
    """Промах по месту (м) и по курсу (градусы) позы правды против позы стыковки."""
    return math.hypot(truth[0] - docked[0], truth[1] - docked[1]), math.degrees(wrap(truth[2] - docked[2]))


def summary(rows: list[dict]) -> str:
    ok = [r for r in rows if r["docked"]]
    if not ok:
        return f"docked 0/{len(rows)}"
    errs = sorted(r["err_xy_m"] for r in ok)
    yaws = sorted(abs(r["err_yaw_deg"]) for r in ok)
    times = sorted(r["time_s"] for r in ok)
    mid = len(ok) // 2
    text = (f"docked {len(ok)}/{len(rows)}; err_xy median {errs[mid]:.3f} max {errs[-1]:.3f} m; "
            f"|yaw| median {yaws[mid]:.1f} max {yaws[-1]:.1f}°; time median {times[mid]:.1f} s")
    verdicts = [undock_verdict(r) for r in rows if "undock_moved_m" in r]
    if verdicts:
        text += (f"; undock moved {verdicts.count('moved')}/{len(verdicts)}"
                 f" (hollow {verdicts.count('hollow')}, failed {verdicts.count('failed')})")
    return text


def undock_verdict(row: dict) -> str:
    """Съезд по правде: ``moved`` — сервер ответил успехом и база ушла не меньше ``UNDOCK_MOVED_MIN_M``;
    ``hollow`` — успех без хода (сервер счёл робота «не на станции»); ``failed`` — сервер ответил отказом."""
    if not row.get("undocked"):
        return "failed"
    moved = row.get("undock_moved_m")
    return "moved" if moved is not None and moved >= UNDOCK_MOVED_MIN_M else "hollow"


def main(argv: list[str] | None = None) -> int:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node

    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("/results"))
    ap.add_argument("--label", default="dock")
    ap.add_argument("--dock-id", default="home")
    a = ap.parse_args(argv)

    class Bench(Node):
        def __init__(self) -> None:
            super().__init__("dock_bench")
            self.truth = None
            self.create_subscription(Odometry, "/sim/ground_truth/odom", self.on_truth, 10)
            self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
            self.dock = ActionClient(self, DockRobot, "/dock_robot")
            self.undock = ActionClient(self, UndockRobot, "/undock_robot")

        def on_truth(self, msg: Odometry) -> None:
            p = msg.pose.pose
            self.truth = (p.position.x, p.position.y, 2.0 * math.atan2(p.orientation.z, p.orientation.w))

        def run(self, client, goal, timeout: float):
            send = client.send_goal_async(goal)
            end = time.time() + 15
            while not send.done() and time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
            handle = send.result() if send.done() else None
            if not handle or not handle.accepted:
                return None
            res = handle.get_result_async()
            end = time.time() + timeout
            while not res.done() and time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
            return res.result() if res.done() else None

    rclpy.init()
    try:
        node = Bench()
        for client in (node.nav, node.dock, node.undock):
            if not client.wait_for_server(timeout_sec=60):
                print("нет сервера действия", client._action_name, file=sys.stderr)
                return 2
        rows = []
        for i, (x, y, yaw) in enumerate(STARTS, 1):
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            nav = node.run(node.nav, goal, 150)
            t0 = time.time()
            dg = DockRobot.Goal()
            dg.use_dock_id, dg.dock_id, dg.navigate_to_staging_pose = True, a.dock_id, True
            dres = node.run(node.dock, dg, 240)
            elapsed = time.time() - t0
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
            err_xy, err_yaw = miss(node.truth)
            r = dres.result if dres else None
            before_undock = node.truth
            ug = UndockRobot.Goal()
            ug.dock_type = "simple_charging_dock"
            ures = node.run(node.undock, ug, 60)
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
            undock_moved = math.hypot(node.truth[0] - before_undock[0], node.truth[1] - before_undock[1])
            row = {
                "label": a.label, "run": i, "start_x": x, "start_y": y, "start_yaw_deg": round(math.degrees(yaw)),
                "nav_status": nav.status if nav else None, "docked": bool(r and r.success),
                "error_code": r.error_code if r else None, "retries": r.num_retries if r else None,
                "time_s": round(elapsed, 1), "err_xy_m": round(err_xy, 3), "err_yaw_deg": round(err_yaw, 1),
                "undocked": bool(ures and ures.result.success), "undock_moved_m": round(undock_moved, 3),
            }
            rows.append(row)
            print("RUN", row, flush=True)
        a.out.mkdir(parents=True, exist_ok=True)
        with open(a.out / f"dock_{a.label}.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=FIELDS)
            w.writeheader()
            w.writerows(rows)
        print("SUMMARY", summary(rows), flush=True)
    finally:
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    sys.exit(main())

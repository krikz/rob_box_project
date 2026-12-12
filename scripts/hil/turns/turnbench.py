#!/usr/bin/env python3
"""turnbench — один прогон сценария разворота в HIL (#4377 / #4475).

Написан в окне HIL 09.11.2026 (docs/research/2026-11-05-nav2-hil-tuning.md §10) и до 08.12.2026 жил только
на песочнице. Запускает его scripts/hil/turns/run_turn.sh в контейнере gazebo песочницы (окружение zenoh
робота там уже есть):
  docker exec rob-box-hil-gazebo /ros_scripts/ros_tool.sh -m peer /entrypoint.sh python3 /tmp/turnbench.py \
      --world dead_end --spawn 0 0 0 --tasks 's:3.1416@60' --out /tmp/tb/run1

Система map rtabmap = поза спавна (rtabmap mapping стартует с пустой базой в спавне),
поэтому цель задаётся в системе мира и пересчитывается: g_map = spawn^-1 * g_world.

Пишет:
  result.json   — статус, время, восстановления, ошибка, зазор, призраки costmap
  frames.npz    — каждый кадр /local_costmap/costmap_raw + T_world_odom + истинная поза
  scans.csv     — по каждому /scan: штамп, приход, последний TF odom->base, w истинная
  track.csv     — истинная поза, TF odom->base_footprint, TF map->base_footprint, 10 Гц
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from rob_box_sim.geometry2d import Pose2D, clearance
from rob_box_sim.world_sdf import load_world_boxes

LETHAL = 254
GHOST_M = 0.075  # центр летальной клетки дальше этого от поверхности любой стены — «призрак»
NEAR_M = 1.0  # «вблизи робота»


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def box_dist(boxes, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Расстояние от точек до ближайшей коробки мира (0 внутри)."""
    best = np.full(xs.shape, np.inf)
    for b in boxes:
        c, s = math.cos(-b.yaw), math.sin(-b.yaw)
        dx, dy = xs - b.cx, ys - b.cy
        lx, ly = c * dx - s * dy, s * dx + c * dy
        ex = np.maximum(np.abs(lx) - b.sx / 2, 0.0)
        ey = np.maximum(np.abs(ly) - b.sy / 2, 0.0)
        best = np.minimum(best, np.hypot(ex, ey))
    return best


class Bench:
    def __init__(self, nav, boxes, spawn: Pose2D):
        from geometry_msgs.msg import Twist
        from nav2_msgs.msg import Costmap
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from tf2_ros import Buffer, TransformListener

        self.nav = nav
        self.boxes = boxes
        self.spawn = spawn
        self.tf = Buffer(cache_time=Duration(seconds=60))
        self._tfl = TransformListener(self.tf, nav, spin_thread=False)
        self.truth_t: list[float] = []
        self.truth: list[tuple[float, float, float, float]] = []  # x y yaw w
        self.frames: list[dict] = []
        self.scans: list[tuple] = []
        self.cmds: list[tuple] = []
        self.track: list[tuple] = []
        self.recording = False
        nav.create_subscription(Odometry, "/sim/ground_truth/odom", self._on_truth, 50)
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        nav.create_subscription(Costmap, "/local_costmap/costmap_raw", self._on_costmap, qos)
        nav.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        nav.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
        self.estop_t: list[float] = []
        nav.create_subscription(Twist, "/cmd_vel_emergency", lambda m: self.estop_t.append(self.now()), 20)
        self._last_track = 0.0

    def now(self) -> float:
        return self.nav.get_clock().now().nanoseconds / 1e9

    # --- истина ---
    def _on_truth(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose
        # ground truth Gazebo: поза модели в мире
        self.truth_t.append(t)
        self.truth.append((p.position.x, p.position.y, yaw_of(p.orientation), msg.twist.twist.angular.z))
        if self.recording and t - self._last_track >= 0.1:
            self._last_track = t
            od = self.lookup("odom", "base_footprint", None)
            mp = self.lookup("map", "base_footprint", None)
            ip = self.lookup("icp_odom", "base_footprint", None)
            self.track.append(
                (t, *self.truth[-1], *(od or (math.nan,) * 3), *(mp or (math.nan,) * 3), *(ip or (math.nan,) * 3))
            )

    def truth_at(self, t: float):
        if not self.truth_t:
            return None
        i = bisect.bisect_left(self.truth_t, t)
        i = min(max(i, 0), len(self.truth_t) - 1)
        if abs(self.truth_t[i] - t) > 0.2:
            return None
        return self.truth[i]

    def lookup(self, parent: str, child: str, stamp):
        try:
            tr = self.tf.lookup_transform(parent, child, Time() if stamp is None else stamp)
        except Exception:  # noqa: BLE001
            return None
        t = tr.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def _on_cmd(self, msg):
        if self.recording:
            self.cmds.append((self.now(), msg.linear.x, msg.angular.z))

    def _on_scan(self, msg):
        if not self.recording:
            return
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        arr = self.now()
        try:
            latest = self.tf.lookup_transform("odom", "base_footprint", Time())
            tf_t = latest.header.stamp.sec + latest.header.stamp.nanosec * 1e-9
        except Exception:  # noqa: BLE001
            tf_t = math.nan
        tr = self.truth_at(st)
        self.scans.append((st, arr, tf_t, tr[3] if tr else math.nan))

    # --- costmap ---
    def _on_costmap(self, msg):
        st = msg.header.stamp
        t = st.sec + st.nanosec * 1e-9
        md = msg.metadata
        frame = msg.header.frame_id or "odom"
        od = self.lookup(frame, "base_footprint", Time(seconds=st.sec, nanoseconds=st.nanosec))
        stamp_ok = od is not None
        if od is None:
            od = self.lookup(frame, "base_footprint", None)
        tr = self.truth_at(t)
        if od is None or tr is None:
            return
        data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(md.size_y, md.size_x)
        res = md.resolution
        ox, oy = md.origin.position.x, md.origin.position.y
        # T_world_odom = truth ∘ inv(odom_base)
        T_wb = Pose2D(tr[0], tr[1], tr[2])
        T_ob = Pose2D(*od)
        T_wo = T_wb.compose(T_ob.inverse())
        iy, ix = np.nonzero(data == LETHAL)
        cx = ox + (ix + 0.5) * res
        cy = oy + (iy + 0.5) * res
        c, s = math.cos(T_wo.yaw), math.sin(T_wo.yaw)
        wx = T_wo.x + c * cx - s * cy
        wy = T_wo.y + s * cx + c * cy
        d_wall = box_dist(self.boxes, wx, wy) if len(wx) else np.zeros(0)
        # расстояние от центра робота (по оценке costmap, odom) до летальных клеток
        r_est = np.hypot(cx - T_ob.x, cy - T_ob.y)
        ghost = d_wall > GHOST_M
        near = r_est < NEAR_M
        # ближайшая реальная стена от истинного центра
        real = float(box_dist(self.boxes, np.array([tr[0]]), np.array([tr[1]]))[0])
        fr = {
            "t": t,
            "rec": self.recording,
            "stamp_tf": stamp_ok,
            "truth": tr,
            "odom": od,
            "T_wo": (T_wo.x, T_wo.y, T_wo.yaw),
            "n_lethal": int(len(wx)),
            "n_ghost": int(ghost.sum()),
            "n_ghost_near": int((ghost & near).sum()),
            "ghost_dmax": float(d_wall[ghost].max()) if ghost.any() else 0.0,
            "nearest_lethal": float(r_est.min()) if len(r_est) else math.inf,
            "nearest_ghost": float(r_est[ghost].min()) if ghost.any() else math.inf,
            "nearest_real_wall": real,
            "ghost_xy_world": [
                (round(float(a), 3), round(float(b), 3)) for a, b in zip(wx[ghost & near], wy[ghost & near])
            ][:40],
            "data": data.copy(),
            "origin": (ox, oy, res),
        }
        self.frames.append(fr)

    def costmap_frames_since(self, t0: float):
        return [f for f in self.frames if f["t"] >= t0]


def spin_for(nav, s: float):
    end = time.monotonic() + s
    while time.monotonic() < end:
        rclpy.spin_once(nav, timeout_sec=0.05)


def pose_stamped(nav, g: Pose2D):
    from geometry_msgs.msg import PoseStamped

    ps = PoseStamped()
    ps.header.frame_id = "map"
    ps.header.stamp = nav.get_clock().now().to_msg()
    ps.pose.position.x = g.x
    ps.pose.position.y = g.y
    ps.pose.orientation.z = math.sin(g.yaw / 2)
    ps.pose.orientation.w = math.cos(g.yaw / 2)
    return ps


def summarize_frames(frames):
    if not frames:
        return {}
    ng = [f["n_ghost_near"] for f in frames]
    return {
        "frames": len(frames),
        "frames_with_ghost_near": int(sum(1 for v in ng if v > 0)),
        "ghost_near_max": int(max(ng)),
        "ghost_total_max": int(max(f["n_ghost"] for f in frames)),
        "ghost_dmax": round(max(f["ghost_dmax"] for f in frames), 3),
        "nearest_ghost_min": round(min(f["nearest_ghost"] for f in frames), 3),
        "lethal_closer_than_wall_frames": int(
            sum(1 for f in frames if f["nearest_lethal"] < f["nearest_real_wall"] - 0.05)
        ),
        "stamp_tf_missing": int(sum(1 for f in frames if not f["stamp_tf"])),
    }


def parse_tasks(spec: str):
    """'g:x,y,yaw@timeout;s:angle@timeout;...' — цели в системе мира и Spin."""
    out = []
    for part in [p for p in spec.split(";") if p.strip()]:
        kind, rest = part.strip().split(":", 1)
        to = None
        if "@" in rest:
            rest, to = rest.split("@")
            to = float(to)
        out.append((kind, [float(v) for v in rest.split(",")], to))
    return out


def run_task(nav, b, spawn, boxes, kind, vals, timeout):
    from nav2_simple_commander.robot_navigator import TaskResult

    t_start = b.now()
    truth0 = b.truth[-1]
    odom0 = b.lookup("odom", "base_footprint", None)
    before = b.frames[-1] if b.frames else None
    b.recording = True
    res = {"truth_start": [round(v, 3) for v in truth0[:3]]}
    recoveries = 0
    if kind == "s":
        res["kind"] = "spin"
        res["spin"] = vals[0]
        ok = nav.spin(spin_dist=vals[0], time_allowance=int(timeout))
        status = "REJECTED" if not ok else "RUNNING"
        while ok and not nav.isTaskComplete():
            if b.now() - t_start > timeout + 10:
                nav.cancelTask()
                status = "TIMEOUT"
                break
    else:
        res["kind"] = "goal"
        gw = Pose2D(*vals)
        gm = spawn.inverse().compose(gw)
        res["goal_world"] = vals
        res["goal_map"] = [round(gm.x, 3), round(gm.y, 3), round(gm.yaw, 3)]
        ok = nav.goToPose(pose_stamped(nav, gm))
        status = "REJECTED" if not ok else "RUNNING"
        while ok and not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb is not None:
                recoveries = max(recoveries, int(fb.number_of_recoveries))
            if b.now() - t_start > timeout:
                nav.cancelTask()
                status = "TIMEOUT"
                spin_for(nav, 1.0)
                break
    if status == "RUNNING":
        r = nav.getResult()
        status = {TaskResult.SUCCEEDED: "SUCCEEDED", TaskResult.CANCELED: "CANCELED", TaskResult.FAILED: "FAILED"}.get(
            r, f"UNKNOWN({r})"
        )
    t_end = b.now()
    spin_for(nav, 1.5)  # кадр costmap «после»
    b.recording = False
    after = b.frames[-1] if b.frames else None
    truth1 = b.truth[-1]
    odom1 = b.lookup("odom", "base_footprint", None)
    rec_frames = b.costmap_frames_since(t_start)
    i0 = bisect.bisect_left(b.truth_t, t_start)
    tr = b.truth[i0:]
    path = sum(math.hypot(tr[i + 1][0] - tr[i][0], tr[i + 1][1] - tr[i][1]) for i in range(len(tr) - 1))
    clr = min((clearance(Pose2D(x, y, yw), boxes) for (x, y, yw, _) in tr[::5]), default=math.inf)
    rot_truth = sum(abs(wrap(tr[i + 1][2] - tr[i][2])) for i in range(len(tr) - 1))
    ev = [t for t in b.estop_t if t_start <= t <= t_end + 1.5]
    stops = sum(1 for i, t in enumerate(ev) if i == 0 or t - ev[i - 1] > 0.5)
    res.update(
        {
            "guard_stops": stops,
            "status": status,
            "t_start": round(t_start, 2),
            "sim_s": round(t_end - t_start, 1),
            "recoveries": recoveries,
            "truth_end": [round(v, 3) for v in truth1[:3]],
            "path_m": round(path, 2),
            "rot_truth_rad": round(rot_truth, 2),
            "min_clearance_m": round(clr, 3),
        }
    )
    if kind != "s":
        gw = Pose2D(*vals)
        res["err_xy_m"] = round(math.hypot(truth1[0] - gw.x, truth1[1] - gw.y), 3)
        res["err_yaw_deg"] = round(math.degrees(wrap(truth1[2] - gw.yaw)), 1)
    if odom0 and odom1:
        d_odom = wrap(odom1[2] - odom0[2])
        d_truth = wrap(truth1[2] - truth0[2])
        res["odom_yaw_drift_deg"] = round(math.degrees(wrap(d_odom - d_truth)), 2)
    for name, fr in (("before", before), ("after", after)):
        if fr:
            res[f"costmap_{name}"] = {
                k: fr[k]
                for k in (
                    "t",
                    "n_lethal",
                    "n_ghost",
                    "n_ghost_near",
                    "nearest_lethal",
                    "nearest_ghost",
                    "nearest_real_wall",
                    "ghost_xy_world",
                )
            }
    res["costmap_run"] = summarize_frames(rec_frames)
    if rec_frames:
        two = np.array([f["T_wo"] for f in rec_frames])
        res["T_wo_drift"] = {
            "dx_m": round(float(np.ptp(two[:, 0])), 3),
            "dy_m": round(float(np.ptp(two[:, 1])), 3),
            "dyaw_deg": round(float(np.degrees(np.ptp(np.unwrap(two[:, 2])))), 2),
        }
    sc = [s for s in b.scans if s[0] >= t_start]
    if sc:
        sc = np.array(sc, dtype=float)
        lat = sc[:, 1] - sc[:, 0]
        tf_lag = sc[:, 0] - sc[:, 2]
        res["scan_timing"] = {
            "n": int(len(sc)),
            "arrival_minus_stamp_p50_ms": round(float(np.nanmedian(lat)) * 1e3, 1),
            "arrival_minus_stamp_p95_ms": round(float(np.nanpercentile(lat, 95)) * 1e3, 1),
            "stamp_minus_latest_tf_p50_ms": round(float(np.nanmedian(tf_lag)) * 1e3, 1),
            "stamp_minus_latest_tf_p95_ms": round(float(np.nanpercentile(tf_lag, 95)) * 1e3, 1),
        }
    return res


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--spawn", nargs=3, type=float, default=(0.0, 0.0, 0.0))
    ap.add_argument("--tasks", required=True, help="g:x,y,yaw@timeout;s:angle@timeout (мир)")
    ap.add_argument("--settle", type=float, default=6.0, help="ждать перед первой целью, с (wall)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--label", default="")
    args = ap.parse_args()

    from nav2_simple_commander.robot_navigator import BasicNavigator
    from rclpy.parameter import Parameter

    boxes = load_world_boxes(f"/sim_worlds/{args.world}.sdf")
    spawn = Pose2D(*args.spawn)
    rclpy.init()
    nav = BasicNavigator(node_name="shidi_turnbench")
    nav.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    b = Bench(nav, boxes, spawn)
    w0 = time.monotonic()
    nav.waitUntilNav2Active(navigator="bt_navigator", localizer="bt_navigator")
    dl = time.monotonic() + 120
    while time.monotonic() < dl:
        rclpy.spin_once(nav, timeout_sec=0.1)
        if b.truth and b.frames and b.lookup("map", "base_footprint", None) is not None:
            break
    spin_for(nav, args.settle)
    head = {
        "world": args.world,
        "label": args.label,
        "spawn": list(args.spawn),
        "ready_wall_s": round(time.monotonic() - w0, 1),
    }
    results = []
    args.out.mkdir(parents=True, exist_ok=True)
    for i, (kind, vals, to) in enumerate(parse_tasks(args.tasks)):
        r = run_task(nav, b, spawn, boxes, kind, vals, to or 150.0)
        r = {**head, "task": i, **r}
        results.append(r)
        print(
            "TURNBENCH "
            + json.dumps(
                {k: v for k, v in r.items() if k not in ("costmap_before", "costmap_after")},
                ensure_ascii=False,
                default=float,
            ),
            flush=True,
        )
        (args.out / "result.json").write_text(
            json.dumps(results, ensure_ascii=False, indent=1, default=float), encoding="utf-8"
        )
    same = bool(b.frames) and len({f["data"].shape for f in b.frames}) == 1
    np.savez_compressed(
        args.out / "frames.npz",
        t=np.array([f["t"] for f in b.frames]),
        rec=np.array([f["rec"] for f in b.frames]),
        truth=np.array([f["truth"] for f in b.frames]),
        odom=np.array([f["odom"] for f in b.frames]),
        T_wo=np.array([f["T_wo"] for f in b.frames]),
        origin=np.array([f["origin"] for f in b.frames]),
        n_ghost_near=np.array([f["n_ghost_near"] for f in b.frames]),
        data=np.array([f["data"] for f in b.frames]) if same else np.zeros(0),
    )
    for name, rows, hdr in (
        ("scans.csv", b.scans, ["stamp", "arrival", "latest_tf", "w_truth"]),
        ("track.csv", b.track, ["t", "x", "y", "yaw", "w", "ox", "oy", "oyaw", "mx", "my", "myaw", "ix", "iy", "iyaw"]),
        ("cmd.csv", b.cmds, ["t", "v", "w"]),
    ):
        with open(args.out / name, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(hdr)
            w.writerows(rows)
    nav.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

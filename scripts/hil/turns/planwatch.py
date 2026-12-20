#!/usr/bin/env python3
"""planwatch — слушатель плана, дерева поведения и глобального costmap на время одного прогона.

Диагностика стенда разворотов (#4377, #4475): подключается через ``TURNS_WATCH`` в ``run_turn.sh`` и
исполняется в контейнере gazebo рядом с ``turnbench.py``. Своих целей не шлёт, только слушает.

Строки stdout (sim — секунды симуляции):

  PLAN      n, длина, первая и последняя точка, опорные точки — каждое сообщение /plan; NEW — путь сменился
  PATHCOST  стоимость глобального costmap под остатком текущего пути: максимум, число точек на летальных
            (254), вписанных (253) и неизвестных (255) клетках, первая точка со стоимостью ≥ 253.
            Проверка пути Nav2 (IsPathValid в Humble, ValidatePath в Nav2 1.5) по умолчанию бракует путь только
            по 253 и 254 — точка в 5 см от такой клетки для неё годна
  BT        смены статуса узлов дерева; повторы «путь годен» узла проверки пути (IsPathValid в Humble,
            ValidatePath в Nav2 1.5) только считаются (valid_ticks)
  POSE      правда Gazebo и поза в map раз в 2 с
  SCAN      каждый /scan: ближайший возврат в секторе ±15° по ходу и его пеленг, число возвратов ближе 1.5 м
            в секторе ±30°. Ложная точка сима или настоящего лидара видна здесь раньше, чем в costmap
  CMD       каждая команда /cmd_vel, резко отличная от предыдущей (|Δw| ≥ 0.3 рад/с или смена знака v)
  EVAL      оценки DWB (/evaluation или /FollowPath/evaluation, только с ключом --eval): сколько образцов
            законно, кто и сколько отверг (критик бросил IllegalTrajectory — у образца одна оценка с
            raw_score = -1), лучший образец и лучший «вперёд» (vx ≥ 0.10). Сообщение тяжёлое (около мегабайта
            на такт, 20 Гц), его разбор в Python дольше такта, поэтому такты принимаются сырыми байтами в
            кольцо на EVAL_RING_S секунд, а печатается выборка раз в EVAL_PRINT_S
  TPLAN     (с ключом --eval) отрезок пути DWB /transformed_global_plan схлопнулся до TPLAN_SHORT точек и
            меньше либо вернулся к обычной длине: число точек, первая и последняя, расстояния от робота
  EVALDUMP  команда /cmd_vel сменила знак v с «вперёд» на «назад» — событие: кольцо сырых тактов до него и
            EVAL_AFTER_S после сохраняются целиком (не больше EVAL_EVENTS событий на прогон)
  EVALTICK  разбор каждого такта события — печатается по SIGTERM (run_turn.sh шлёт его в конце прогона и ждёт
            выхода): лучший образец, прямой образец (v наибольшая, w ближе всего к нулю) со всеми оценками —
            либо кто его отверг, либо на каком критике его оборвал short_circuit_trajectory_evaluation, —
            счёт образцов «вперёд» и отрезок пути DWB (/transformed_global_plan) в тот же момент.
            С каталогом TURNS_WATCH_OUT туда же ложатся eval_event_<k>.jsonl (все образцы каждого такта) и
            eval_event_<k>_costmaps.npz (кадры /local_costmap/costmap_raw вокруг события)
"""
import argparse
import collections
import hashlib
import json
import math
import os
import signal
import time

import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time

LETHAL = 254
INSCRIBED = 253
UNKNOWN = 255
#: Образец «вперёд»: линейная скорость не ниже этой, м/с.
FORWARD_V = 0.10
#: Кольцо сырых тактов /evaluation до события, с, и сколько тактов дописать после него.
EVAL_RING_S = 2.5
EVAL_AFTER_S = 1.0
#: Период печати выборочной строки EVAL, с.
EVAL_PRINT_S = 0.5
#: Отрезок пути DWB не длиннее этого числа точек — обрывок (обычный отрезок на 2 м вперёд и назад — 80–190 точек).
TPLAN_SHORT = 10
#: Событий на прогон и пауза между ними, с: кольцо события лежит в памяти до конца прогона.
EVAL_EVENTS = 2
EVAL_EVENT_GAP_S = 8.0
#: Узлы дерева, чьи тики идут каждый герц и сами по себе ничего не говорят.
QUIET_NODES = (
    "RateController",
    "NavigateWithReplanning",
    "Fallback",
    "ReactiveSequence",
    "Inverter",
    "GlobalUpdatedGoal",
    "GoalUpdated",
    "ComputePathToPose",
)
#: Узел дерева, который спрашивает у планировщика, годен ли путь: в Humble — условие IsPathValid, в Nav2 1.5 —
#: действие ValidatePath (тот же сервис is_path_valid). Его «SUCCESS» идёт каждый герц и только считается.
PATH_VALID_NODES = ("IsPathValid", "ValidatePath")


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_xy_yaw(pose):
    """Положение и курс позы траектории DWB — у двух версий Nav2 это разные сообщения.

    ``dwb_msgs/Trajectory2D.poses`` в Nav2 1.1.20 (Humble) — ``geometry_msgs/Pose2D`` с полями ``x``, ``y``,
    ``theta``; в Nav2 1.5 (Lyrical) — ``geometry_msgs/Pose`` с ``position`` и ``orientation``. У ``Pose`` нет ни
    ``x``, ни ``theta``: чтение по-старому бросало AttributeError в разборе события (#6302).
    """
    if hasattr(pose, "theta"):
        return pose.x, pose.y, pose.theta
    return pose.position.x, pose.position.y, yaw_of(pose.orientation)


class Watch(Node):
    def __init__(self, with_eval=False, out_dir=None):
        super().__init__("planwatch", namespace="/sim")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        from geometry_msgs.msg import Twist
        from nav2_msgs.msg import BehaviorTreeLog, Costmap
        from nav_msgs.msg import Odometry, Path
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from tf2_ros import Buffer, TransformListener

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.truth = None
        self.path = []
        self.grid = None
        self.last_pose_print = 0.0
        self.last_hash = None
        self.valid_ticks = 0
        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.create_subscription(BehaviorTreeLog, "/behavior_tree_log", self.on_bt, 50)
        self.create_subscription(Odometry, "/sim/ground_truth/odom", self.on_truth, 20)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Costmap, "/global_costmap/costmap_raw", self.on_costmap, qos)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)
        self.last_cmd = (0.0, 0.0)
        self.out_dir = out_dir
        self.eval_type = None
        self.eval_ticks = 0
        self.eval_ring = collections.deque(maxlen=120)
        self.eval_latest = None
        self.eval_next_print = 0.0
        self.eval_open = None
        self.eval_events = []
        self.plan_ring = collections.deque(maxlen=80)
        self.tplan_count = 0
        self.costmap_ring = collections.deque(maxlen=6)
        if with_eval:
            from dwb_msgs.msg import LocalPlanEvaluation

            self.eval_type = LocalPlanEvaluation
            # Сырые байты: разбор сообщения в Python (860 образцов с позами и оценками) дольше такта 50 мс,
            # при обычной подписке глубиной 1 до слушателя доходила треть тактов — и не тот, что нужен.
            raw_qos = QoSProfile(
                depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE
            )
            # Имя топика зависит от сборки Nav2: у робота 08.12.2026 издатель controller_server — /evaluation,
            # в описании DWB (publisher.cpp) — /<имя плагина>/evaluation. Слушаем оба, издаёт один.
            for topic in ("/evaluation", "/FollowPath/evaluation"):
                self.create_subscription(LocalPlanEvaluation, topic, self.on_eval_raw, raw_qos, raw=True)
            self.create_subscription(Path, "/transformed_global_plan", self.on_transformed_plan, 20)
            self.create_subscription(Costmap, "/local_costmap/costmap_raw", self.on_local_costmap, qos)

    def sim(self):
        return self.get_clock().now().nanoseconds / 1e9

    def pose_in(self, frame):
        try:
            tr = self.tf.lookup_transform(frame, "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return None
        t = tr.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def pose_in_map(self):
        return self.pose_in("map")

    def on_costmap(self, msg):
        md = msg.metadata
        data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(md.size_y, md.size_x)
        self.grid = (data, md.origin.position.x, md.origin.position.y, md.resolution)

    def path_cost(self, tag):
        if not self.path or self.grid is None:
            return
        data, ox, oy, res = self.grid
        pose = self.pose_in_map()
        start = 0
        if pose is not None:
            start = min(
                range(len(self.path)), key=lambda i: math.hypot(self.path[i][0] - pose[0], self.path[i][1] - pose[1])
            )
        costs = []
        first_bad = None
        for x, y in self.path[start:]:
            ix, iy = int((x - ox) / res), int((y - oy) / res)
            if 0 <= ix < data.shape[1] and 0 <= iy < data.shape[0]:
                cost = int(data[iy, ix])
            else:
                cost = -1
            costs.append(cost)
            if first_bad is None and cost in (LETHAL, INSCRIBED):
                first_bad = (round(x, 2), round(y, 2), cost)
        known = [c for c in costs if 0 <= c < INSCRIBED]
        off = (
            ""
            if pose is None
            else f" off_path={math.hypot(self.path[start][0] - pose[0], self.path[start][1] - pose[1]):.2f}"
        )
        print(
            f"PATHCOST sim={self.sim():.2f} {tag} ahead={len(costs)} max_known={max(known) if known else -1} "
            f"n254={costs.count(LETHAL)} n253={costs.count(INSCRIBED)} n255={costs.count(UNKNOWN)} first_bad={first_bad}{off}",
            flush=True,
        )

    def on_scan(self, msg):
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        front = valid & (np.abs(angles) <= math.radians(15))
        wide = valid & (np.abs(angles) <= math.radians(30)) & (ranges < 1.5)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if front.any():
            index = int(np.argmin(np.where(front, ranges, np.inf)))
            nearest = f"front_min={ranges[index]:.2f}@{math.degrees(angles[index]):+.0f}°"
        else:
            nearest = "front_min=—"
        print(
            f"SCAN sim={self.sim():.2f} stamp={stamp:.2f} {nearest} n_lt1.5_30°={int(wide.sum())} n={int(valid.sum())}",
            flush=True,
        )

    @staticmethod
    def _illegal(sample):
        return len(sample.scores) == 1 and sample.scores[0].raw_score == -1.0

    @staticmethod
    def _scores(sample):
        return " ".join(f"{s.name}={s.raw_score * s.scale:.1f}" for s in sample.scores)

    def _sample_text(self, sample, critics):
        head = f"v={sample.traj.velocity.x:+.3f},w={sample.traj.velocity.theta:+.3f}"
        if self._illegal(sample):
            return f"({head} ОТВЕРГ {sample.scores[0].name})"
        cut = " …оборван" if len(sample.scores) < critics else ""
        return f"({head},total={sample.total:.1f}; {self._scores(sample)}{cut})"

    def summarize(self, msg):
        """Счёт образцов одного такта: законные и отвергнутые по критикам, лучший, прямой, лучший «вперёд».

        Прямой — v наибольшая, w ближе всего к нулю. У образца, оборванного short_circuit_trajectory_evaluation,
        оценок меньше, чем критиков: его сумма уже превысила лучшую на последнем из записанных критиков.
        """
        rejected, forward_rejected, forward_cut = {}, {}, {}
        legal = forward_legal = 0
        best_forward = straight = None
        critics = max((len(sample.scores) for sample in msg.twists), default=0)
        for sample in msg.twists:
            velocity = sample.traj.velocity
            forward = velocity.x >= FORWARD_V
            rank = (velocity.x, -abs(velocity.theta))
            if straight is None or rank > (straight.traj.velocity.x, -abs(straight.traj.velocity.theta)):
                straight = sample
            if self._illegal(sample):
                name = sample.scores[0].name
                rejected[name] = rejected.get(name, 0) + 1
                if forward:
                    forward_rejected[name] = forward_rejected.get(name, 0) + 1
                continue
            legal += 1
            if not forward:
                continue
            forward_legal += 1
            if len(sample.scores) < critics:
                name = sample.scores[-1].name
                forward_cut[name] = forward_cut.get(name, 0) + 1
            if best_forward is None or sample.total < best_forward.total:
                best_forward = sample
        best = msg.twists[msg.best_index] if 0 <= msg.best_index < len(msg.twists) else None
        return {
            "critics": critics,
            "legal": legal,
            "rejected": rejected,
            "best": best,
            "straight": straight,
            "best_forward": best_forward,
            "forward_legal": forward_legal,
            "forward_rejected": forward_rejected,
            "forward_cut": forward_cut,
        }

    def on_eval_raw(self, raw):
        self.eval_ticks += 1
        entry = (self.eval_ticks, self.sim(), bytes(raw))
        self.eval_latest = entry
        self.eval_ring.append(entry)
        while self.eval_ring and entry[1] - self.eval_ring[0][1] > EVAL_RING_S:
            self.eval_ring.popleft()
        if self.eval_open is not None:
            self.eval_open["ticks"].append(entry)

    def on_transformed_plan(self, msg):
        frame = msg.header.frame_id
        record = {
            "received": round(self.sim(), 3),
            "stamp": round(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 3),
            "frame": frame,
            "pose": self.pose_in(frame) if frame else None,
            "points": [(round(p.pose.position.x, 3), round(p.pose.position.y, 3)) for p in msg.poses],
        }
        self.plan_ring.append(record)
        if self.eval_open is not None:
            self.eval_open["plans"].append(record)
        # Отрезок пути DWB схлопнулся (или вернулся): transformGlobalPlan отдал критикам обрывок.
        count = len(record["points"])
        collapsed = 0 < count <= TPLAN_SHORT and self.tplan_count > TPLAN_SHORT
        restored = count > TPLAN_SHORT and 0 < self.tplan_count <= TPLAN_SHORT
        if collapsed or restored:
            print(
                f"TPLAN sim={record['received']:.2f} n={count} (было {self.tplan_count}) {self._plan_text(record)}",
                flush=True,
            )
        self.tplan_count = count

    def on_local_costmap(self, msg):
        md = msg.metadata
        frame = {
            "received": self.sim(),
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "origin": (md.origin.position.x, md.origin.position.y),
            "resolution": md.resolution,
            "data": np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(md.size_y, md.size_x).copy(),
        }
        self.costmap_ring.append(frame)
        if self.eval_open is not None:
            self.eval_open["costmaps"].append(frame)

    def step(self):
        """Между тактами исполнителя: закрыть событие, чьё «после» истекло, и напечатать выборочный такт оценок."""
        if self.eval_type is None:
            return
        now = self.sim()
        if self.eval_open is not None:
            # Пока событие дописывает такты, разбором исполнитель не занимаем.
            if now - self.eval_open["t"] > EVAL_AFTER_S:
                self.eval_open = None
            return
        if self.eval_latest is None or now < self.eval_next_print:
            return
        tick, received, raw = self.eval_latest
        self.eval_latest = None
        self.eval_next_print = now + EVAL_PRINT_S
        msg = deserialize_message(raw, self.eval_type)
        info = self.summarize(msg)
        best = info["best"]
        best_is_forward = best is not None and best.traj.velocity.x >= FORWARD_V
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        line = f"EVAL sim={received:.2f} stamp={stamp:.2f} tick={tick} n={len(msg.twists)} legal={info['legal']} rejected={info['rejected']}"
        if best is not None:
            line += f" best=(v={best.traj.velocity.x:+.3f},w={best.traj.velocity.theta:+.3f},total={best.total:.1f}"
            # Разбор по критикам — только там, где есть что разбирать: лучший образец не «вперёд» или кого-то отвергли.
            if not best_is_forward or info["rejected"]:
                line += f"; {self._scores(best)}"
            line += ")"
        line += f" forward_legal={info['forward_legal']} forward_rejected={info['forward_rejected']}"
        if info["best_forward"] is not None and not best_is_forward:
            line += f" best_forward={self._sample_text(info['best_forward'], info['critics'])}"
        print(line, flush=True)

    def open_eval_event(self, v, w):
        now = self.sim()
        if len(self.eval_events) >= EVAL_EVENTS:
            return
        if self.eval_events and now - self.eval_events[-1]["t"] < EVAL_EVENT_GAP_S:
            return
        event = {
            "index": len(self.eval_events) + 1,
            "t": now,
            "cmd": (v, w),
            "previous": self.last_cmd,
            "ticks": list(self.eval_ring),
            "plans": list(self.plan_ring),
            "costmaps": list(self.costmap_ring),
        }
        self.eval_events.append(event)
        self.eval_open = event
        print(
            f"EVALDUMP sim={now:.2f} ev={event['index']} команда v={v:+.4f} w={w:+.4f} (было v={self.last_cmd[0]:+.4f} "
            f"w={self.last_cmd[1]:+.4f}): тактов в кольце {len(event['ticks'])}, разбор — в конце прогона",
            flush=True,
        )

    @staticmethod
    def _plan_text(plan):
        points = plan["points"]
        text = f"tplan=(n={len(points)} first=({points[0][0]:.2f},{points[0][1]:.2f}) last=({points[-1][0]:.2f},{points[-1][1]:.2f})"
        pose = plan["pose"]
        if pose is not None:
            first = math.hypot(points[0][0] - pose[0], points[0][1] - pose[1])
            last = math.hypot(points[-1][0] - pose[0], points[-1][1] - pose[1])
            text += f" d_first={first:.2f} d_last={last:.2f}"
        return text + ")"

    def _tick_record(self, index, tick, received, stamp, msg):
        full = max(msg.twists, key=lambda sample: len(sample.scores), default=None)
        samples = []
        for sample in msg.twists:
            velocity = sample.traj.velocity
            end = pose_xy_yaw(sample.traj.poses[-1]) if sample.traj.poses else None
            samples.append(
                [
                    round(velocity.x, 4),
                    round(velocity.theta, 4),
                    round(sample.total, 3),
                    len(sample.traj.poses),
                    None if end is None else [round(end[0], 3), round(end[1], 3), round(end[2], 4)],
                    (
                        sample.scores[0].name
                        if self._illegal(sample)
                        else [round(score.raw_score, 4) for score in sample.scores]
                    ),
                ]
            )
        start = pose_xy_yaw(msg.twists[0].traj.poses[0]) if msg.twists and msg.twists[0].traj.poses else None
        return {
            "ev": index,
            "tick": tick,
            "received": round(received, 3),
            "stamp": round(stamp, 3),
            "frame": msg.header.frame_id,
            "best_index": msg.best_index,
            "pose": None if start is None else [round(start[0], 4), round(start[1], 4), round(start[2], 4)],
            "critics": [] if full is None else [score.name for score in full.scores],
            "scales": [] if full is None else [score.scale for score in full.scores],
            "samples": samples,
        }

    def finish(self):
        """Разбор событий в конце прогона: каждый такт кольца — строкой EVALTICK и записью в jsonl."""
        for event in self.eval_events:
            index = event["index"]
            records = []
            for tick, received, raw in event["ticks"]:
                msg = deserialize_message(raw, self.eval_type)
                info = self.summarize(msg)
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                line = (
                    f"EVALTICK ev={index} dt={stamp - event['t']:+.3f} stamp={stamp:.3f} tick={tick} n={len(msg.twists)} "
                    f"legal={info['legal']} rejected={info['rejected']}"
                )
                if info["best"] is not None:
                    line += f" best={self._sample_text(info['best'], info['critics'])}"
                if info["straight"] is not None:
                    line += f" straight={self._sample_text(info['straight'], info['critics'])}"
                line += f" forward: legal={info['forward_legal']} rejected={info['forward_rejected']} cut={info['forward_cut']}"
                plan = min(event["plans"], key=lambda record: abs(record["received"] - received), default=None)
                if plan is not None and plan["points"]:
                    line += " " + self._plan_text(plan)
                print(line, flush=True)
                records.append(self._tick_record(index, tick, received, stamp, msg))
            if not self.out_dir:
                continue
            head = {"event": {key: event[key] for key in ("index", "t", "cmd", "previous")}, "plans": event["plans"]}
            base = os.path.join(self.out_dir, f"eval_event_{index}")
            with open(base + ".jsonl", "w", encoding="utf-8") as handle:
                for record in [head] + records:
                    handle.write(json.dumps(record, ensure_ascii=False) + "\n")
            frames = event["costmaps"]
            if frames:
                np.savez_compressed(
                    base + "_costmaps.npz",
                    received=np.array([frame["received"] for frame in frames]),
                    stamp=np.array([frame["stamp"] for frame in frames]),
                    origin=np.array([frame["origin"] for frame in frames]),
                    resolution=np.array([frame["resolution"] for frame in frames]),
                    data=np.stack([frame["data"] for frame in frames]),
                )
            print(
                f"EVALDUMP ev={index} записан: {base}.jsonl ({len(records)} тактов), кадров costmap {len(frames)}",
                flush=True,
            )

    def on_cmd(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if abs(w - self.last_cmd[1]) >= 0.3 or (v * self.last_cmd[0] < 0 and abs(v - self.last_cmd[0]) > 0.03):
            print(
                f"CMD sim={self.sim():.2f} v={v:+.3f} w={w:+.3f} (было v={self.last_cmd[0]:+.3f} w={self.last_cmd[1]:+.3f})",
                flush=True,
            )
        # Событие для оценок DWB: команда «назад» сразу после хода вперёд.
        if self.eval_type is not None and v < -1e-4 and self.last_cmd[0] >= 0.05:
            self.open_eval_event(v, w)
        self.last_cmd = (v, w)

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))
        now = self.sim()
        if now - self.last_pose_print >= 2.0:
            self.last_pose_print = now
            pose = self.pose_in_map()
            in_map = "—" if pose is None else f"({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):.0f})"
            print(
                f"POSE sim={now:.2f} truth=({self.truth[0]:.2f},{self.truth[1]:.2f},{math.degrees(self.truth[2]):.0f}) "
                f"map={in_map} valid_ticks={self.valid_ticks}",
                flush=True,
            )
            self.path_cost("tick")

    def on_plan(self, msg):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not points:
            print(f"PLAN sim={self.sim():.2f} n=0", flush=True)
            return
        self.path = points
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
        step = max(1, len(points) // 40)
        digest = hashlib.md5(",".join(f"{x:.2f}:{y:.2f}" for x, y in points[::step]).encode()).hexdigest()[:8]
        marks = " ".join(f"({x:.2f},{y:.2f})" for x, y in points[:: max(1, len(points) // 12)])
        changed = "" if digest == self.last_hash else " NEW"
        self.last_hash = digest
        print(
            f"PLAN sim={self.sim():.2f} frame={msg.header.frame_id} n={len(points)} len={length:.2f} "
            f"first=({points[0][0]:.2f},{points[0][1]:.2f}) last=({points[-1][0]:.2f},{points[-1][1]:.2f}) "
            f"hash={digest}{changed} pts={marks}",
            flush=True,
        )
        self.path_cost("plan")

    def on_bt(self, msg):
        for event in msg.event_log:
            name, prev, cur = event.node_name, event.previous_status, event.current_status
            if name in QUIET_NODES or cur == "IDLE":
                continue
            if name in PATH_VALID_NODES and cur == "SUCCESS":
                self.valid_ticks += 1
                continue
            print(f"BT sim={self.sim():.2f} node={name} {prev}→{cur}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("seconds", type=float, nargs="?", default=240.0, help="сколько слушать, с")
    parser.add_argument("--eval", action="store_true", help="слушать оценки DWB (/evaluation)")
    parser.add_argument(
        "--out",
        default=os.environ.get("TURNS_WATCH_OUT", ""),
        help="каталог для файлов событий --eval (по умолчанию TURNS_WATCH_OUT; пусто — только строки в stdout)",
    )
    arguments = parser.parse_args()
    # Сигналы берём сами: по SIGTERM слушатель должен не оборваться, а разобрать собранные события.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda *_: stop.append(True))
    node = Watch(with_eval=arguments.eval, out_dir=arguments.out)
    end = time.monotonic() + arguments.seconds
    try:
        while time.monotonic() < end and not stop:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.step()
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

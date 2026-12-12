#!/usr/bin/env python3
"""Synthetic world for the controller image check (#5551).

Runs inside the nav2 image next to the real controller_server. It is the
robot and the room: TF, /odom, /scan, a body that integrates cmd_vel_nav, the
lifecycle transitions and one FollowPath goal. It records what the controller
did and compares the outcome with the expectation of the scene.
"""

import argparse
import json
import math
import os
import sys
import time

import numpy
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenarios  # noqa: E402

STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
}


class World(Node):
    def __init__(self, scenario):
        super().__init__("synthetic_world")
        self.scenario = scenario
        self.body = scenarios.Body(scenario["plant"])
        self.command = (0.0, 0.0)
        self.command_time = None
        self.goal_time = None
        self.last_physics = time.monotonic()
        self.pose_stamp = self.get_clock().now().to_msg()
        self.near_lethal = None
        self.lethal_total = None
        self.costmap_count = 0
        self.physics_times = []
        self.commands = []
        self.timeline = []

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.odom_publisher = self.create_publisher(Odometry, "/odom", 10)
        self.scan_publisher = self.create_publisher(
            LaserScan, "/scan", qos_profile_sensor_data
        )
        self.create_subscription(Twist, "/cmd_vel_nav", self.on_command, 10)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self.on_costmap, latched
        )
        self.change_state = self.create_client(
            ChangeState, "/controller_server/change_state"
        )
        self.follow_path = ActionClient(self, FollowPath, "follow_path")
        self.publish_static_frames()
        self.create_timer(1.0 / 20.0, self.on_physics)
        self.create_timer(1.0 / 10.0, self.on_scan)

    def publish_static_frames(self):
        stamp = self.get_clock().now().to_msg()
        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = stamp
        map_to_odom.header.frame_id = "map"
        map_to_odom.child_frame_id = "odom"
        map_to_odom.transform.rotation.w = 1.0
        base_to_laser = TransformStamped()
        base_to_laser.header.stamp = stamp
        base_to_laser.header.frame_id = "base_footprint"
        base_to_laser.child_frame_id = "laser"
        base_to_laser.transform.translation.z = 0.2
        base_to_laser.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform([map_to_odom, base_to_laser])

    def on_command(self, message):
        moment = time.monotonic()
        self.command = (message.linear.x, message.angular.z)
        self.command_time = moment
        self.commands.append((moment, message.linear.x, message.angular.z))

    def on_costmap(self, message):
        info = message.info
        grid = numpy.array(message.data, dtype=numpy.int16).reshape(
            info.height, info.width
        )
        rows, columns = numpy.nonzero(grid == 100)
        centres_x = info.origin.position.x + (columns + 0.5) * info.resolution
        centres_y = info.origin.position.y + (rows + 0.5) * info.resolution
        self.near_lethal = scenarios.near_body_count(
            centres_x, centres_y, self.body.x, self.body.y, self.body.yaw
        )
        self.lethal_total = int(rows.size)
        self.costmap_count += 1

    def on_physics(self):
        moment = time.monotonic()
        dt = min(moment - self.last_physics, 0.2)
        self.last_physics = moment
        self.physics_times.append(moment)
        command_age = None if self.command_time is None else moment - self.command_time
        self.body.step(dt, self.command, command_age, self.goal_time is not None)
        stamp = self.get_clock().now().to_msg()
        self.pose_stamp = stamp
        half = self.body.yaw / 2.0

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_footprint"
        transform.transform.translation.x = self.body.x
        transform.transform.translation.y = self.body.y
        transform.transform.rotation.z = math.sin(half)
        transform.transform.rotation.w = math.cos(half)
        self.tf_broadcaster.sendTransform(transform)

        # The frame the stuck check reads: stuck_progress_frame in nav2_params.yaml.
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = "icp_odom"
        odometry.child_frame_id = "base_footprint"
        odometry.pose.pose.position.x = self.body.x
        odometry.pose.pose.position.y = self.body.y
        odometry.pose.pose.orientation.z = math.sin(half)
        odometry.pose.pose.orientation.w = math.cos(half)
        odometry.pose.covariance[0] = 0.001
        odometry.pose.covariance[7] = 0.001
        odometry.pose.covariance[35] = 0.001
        odometry.twist.twist.linear.x = self.body.v
        odometry.twist.twist.angular.z = self.body.w
        self.odom_publisher.publish(odometry)

    def on_scan(self):
        ranges = scenarios.cast_rays(
            self.scenario["walls"], self.body.x, self.body.y, self.body.yaw
        )
        scan = LaserScan()
        scan.header.stamp = self.pose_stamp
        scan.header.frame_id = "laser"
        scan.angle_min = -math.pi
        scan.angle_increment = 2.0 * math.pi / 360.0
        scan.angle_max = scan.angle_min + 359 * scan.angle_increment
        scan.scan_time = 0.1
        scan.range_min = 0.05
        scan.range_max = 12.0
        scan.ranges = ranges.astype(numpy.float32).tolist()
        self.scan_publisher.publish(scan)
        moment = time.monotonic()
        command_age = (
            None if self.command_time is None else round(moment - self.command_time, 3)
        )
        self.timeline.append(
            {
                "t": (
                    None
                    if self.goal_time is None
                    else round(moment - self.goal_time, 3)
                ),
                "x": round(self.body.x, 4),
                "y": round(self.body.y, 4),
                "yaw": round(self.body.yaw, 4),
                "v": round(self.body.v, 4),
                "w": round(self.body.w, 4),
                "cmd_v": round(self.command[0], 4),
                "cmd_w": round(self.command[1], 4),
                "cmd_age": command_age,
                "near_lethal": self.near_lethal,
            }
        )

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_until(self, predicate, timeout_s):
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=0.02)
        return predicate()

    def transition(self, transition_id, label):
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state.call_async(request)
        started = time.monotonic()
        if not self.spin_until(future.done, 180.0):
            raise RuntimeError(f"{label}: no answer in 180 s")
        if not future.result().success:
            raise RuntimeError(f"{label}: the controller refused the transition")
        return round(time.monotonic() - started, 1)

    def build_path(self):
        goal_x, goal_y, goal_yaw = self.scenario["goal"]
        length = math.hypot(goal_x, goal_y)
        steps = max(2, int(math.ceil(length / 0.025)))
        heading = math.atan2(goal_y, goal_x)
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for index in range(steps + 1):
            fraction = index / steps
            yaw = goal_yaw if index == steps else heading
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = goal_x * fraction
            pose.pose.position.y = goal_y * fraction
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)
        return path


def summarize(world, scenario_name, startup, outcome):
    goal_time = world.goal_time
    result_time = outcome["result_time"]
    after_goal = [
        row for row in world.timeline if row["t"] is not None and row["t"] >= 0.0
    ]
    moving = [row["t"] for row in after_goal if row["v"] != 0.0 or row["w"] != 0.0]
    commands = [
        (moment - goal_time, v, w)
        for moment, v, w in world.commands
        if moment >= goal_time
    ]
    gaps = [later[0] - earlier[0] for earlier, later in zip(commands, commands[1:])]
    physics = [moment for moment in world.physics_times if moment >= goal_time]
    physics_gaps = [later - earlier for earlier, later in zip(physics, physics[1:])]
    elapsed = None if result_time is None else result_time - goal_time
    tail = (
        []
        if elapsed is None
        else [entry for entry in commands if entry[0] >= elapsed - 5.0]
    )
    yaws = [row["yaw"] for row in after_goal]
    return {
        "scenario": scenario_name,
        "image": os.environ.get("CHECK_IMAGE", ""),
        "plant": world.scenario["plant"],
        "goal": world.scenario["goal"],
        "startup": startup,
        "status": outcome["status"],
        "seconds_to_result": None if elapsed is None else round(elapsed, 2),
        "final_pose": [
            round(world.body.x, 4),
            round(world.body.y, 4),
            round(world.body.yaw, 4),
        ],
        "yaw_min": min(yaws) if yaws else None,
        "yaw_max": max(yaws) if yaws else None,
        "last_body_motion_s": max(moving) if moving else None,
        "commands_after_goal": len(commands),
        "command_rate_hz": (
            None if not elapsed or not commands else round(len(commands) / elapsed, 1)
        ),
        "command_gap_max_s": round(max(gaps), 3) if gaps else None,
        "odom_gap_max_s": round(max(physics_gaps), 3) if physics_gaps else None,
        "last_5s_abs_turn_commands": sorted({round(abs(w), 4) for _, _, w in tail}),
        "last_5s_abs_drive_max": round(
            max((abs(v) for _, v, _ in tail), default=0.0), 4
        ),
        "near_lethal_at_goal": outcome["near_lethal_at_goal"],
        "near_lethal_at_result": world.near_lethal,
        "lethal_total_at_result": world.lethal_total,
        "costmap_messages": world.costmap_count,
    }


def run(scenario_name, out_directory, controller_log):
    scenario = scenarios.SCENARIOS[scenario_name]
    rclpy.init()
    world = World(scenario)
    startup = {}
    started = time.monotonic()
    if not world.spin_until(world.change_state.service_is_ready, 240.0):
        raise RuntimeError("controller_server did not appear in 240 s")
    startup["service_s"] = round(time.monotonic() - started, 1)
    startup["configure_s"] = world.transition(
        Transition.TRANSITION_CONFIGURE, "configure"
    )
    startup["activate_s"] = world.transition(Transition.TRANSITION_ACTIVATE, "activate")

    # The goal goes out when the costmap shows what the scene promises.
    wall_expected = scenario["expect"]["failure"] == "turn_in_place"

    def costmap_ready():
        if world.costmap_count < 2:
            return False
        return not wall_expected or (world.near_lethal or 0) >= 2

    startup["costmap_ready"] = world.spin_until(costmap_ready, 60.0)
    world.spin_for(2.0)
    if not world.spin_until(world.follow_path.server_is_ready, 60.0):
        raise RuntimeError("follow_path action server is not ready")

    # As the tree sends it: controller_id FollowPath, the goal checker by default.
    goal = FollowPath.Goal()
    goal.path = world.build_path()
    goal.controller_id = "FollowPath"
    goal.goal_checker_id = ""
    outcome = {
        "status": "REJECTED",
        "result_time": None,
        "near_lethal_at_goal": world.near_lethal,
    }
    world.goal_time = time.monotonic()
    send_future = world.follow_path.send_goal_async(goal)
    if not world.spin_until(send_future.done, 30.0):
        raise RuntimeError("the goal was not answered in 30 s")
    handle = send_future.result()
    if handle.accepted:
        result_future = handle.get_result_async()
        remaining = scenario["observe_s"] - (time.monotonic() - world.goal_time)
        if world.spin_until(result_future.done, remaining):
            outcome["result_time"] = time.monotonic()
            status = result_future.result().status
            outcome["status"] = STATUS_NAMES.get(status, str(status))
        else:
            outcome["status"] = "STILL_RUNNING"
            cancel_future = handle.cancel_goal_async()
            world.spin_until(cancel_future.done, 10.0)
    world.spin_for(1.0)

    summary = summarize(world, scenario_name, startup, outcome)
    with open(controller_log, encoding="utf-8", errors="replace") as stream:
        log_text = stream.read()
    reasons = scenarios.verdict(
        scenario_name, summary["status"], summary["seconds_to_result"], log_text
    )
    summary["verdict"] = "FAIL" if reasons else "PASS"
    summary["reasons"] = reasons
    with open(
        os.path.join(out_directory, "summary.json"), "w", encoding="utf-8"
    ) as stream:
        json.dump(summary, stream, indent=2)
    with open(
        os.path.join(out_directory, "timeline.jsonl"), "w", encoding="utf-8"
    ) as stream:
        for row in world.timeline:
            stream.write(json.dumps(row) + "\n")
    with open(
        os.path.join(out_directory, "commands.jsonl"), "w", encoding="utf-8"
    ) as stream:
        for moment, v, w in world.commands:
            row = [round(moment - world.goal_time, 3), round(v, 4), round(w, 4)]
            stream.write(json.dumps(row) + "\n")
    seconds = summary["seconds_to_result"]
    took = "no result" if seconds is None else f"{seconds:.2f} s"
    line = f"{summary['verdict']} {scenario_name}: {summary['status']} after {took}"
    if reasons:
        line += " -- " + "; ".join(reasons)
    print(line, flush=True)
    world.destroy_node()
    rclpy.shutdown()
    return 1 if reasons else 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--list", action="store_true", help="print the scene names")
    parser.add_argument("--scenario", choices=sorted(scenarios.SCENARIOS))
    parser.add_argument("--out")
    parser.add_argument("--controller-log")
    arguments = parser.parse_args()
    if arguments.list:
        print(" ".join(scenarios.SCENARIOS))
        return 0
    if not (arguments.scenario and arguments.out and arguments.controller_log):
        parser.error("--scenario, --out and --controller-log are required")
    return run(arguments.scenario, arguments.out, arguments.controller_log)


if __name__ == "__main__":
    sys.exit(main())

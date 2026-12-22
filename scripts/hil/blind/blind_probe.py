"""Пробник ступени 12 раздела 4.5 (сторож «вслепую», #6614/#6456) для scripts/hil/blind/run_blind_step.sh.

Пишет приходы /scan, /cmd_vel_emergency, выхода twist_mux и одометрии колёс с временем стены Main Pi — по ним
blind_verdict.py считает «стоп через N с после последнего кадра», «нули сторожа 20 Гц» и «назад едет».

    /ros_scripts/ros_tool.sh -t <сек> python3 /tmp/blind_probe.py <сек> /tmp/blind_probe.log

Запуск — в контейнере twist-mux Main Pi. Только подписки, ничего не публикует.
Формат строки: «<время стены, с> <вид> <поля>»:
    scan  <stamp заголовка (время сима)>
    emerg <linear.x> <angular.z>          /cmd_vel_emergency
    mux   <linear.x> <angular.z>          /diff_drive_controller/cmd_vel_unstamped (выход twist_mux)
    odom  <twist.linear.x> <twist.angular.z> <pose.position.x>   /diff_drive_controller/odom
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SCAN_TOPIC = "/scan"
EMERGENCY_TOPIC = "/cmd_vel_emergency"
MUX_OUTPUT_TOPIC = "/diff_drive_controller/cmd_vel_unstamped"
ODOM_TOPIC = "/diff_drive_controller/odom"


def main() -> None:
    duration = float(sys.argv[1])
    out = open(sys.argv[2], "w", encoding="utf-8")

    def write(kind: str, fields: str) -> None:
        out.write(f"{time.time():.3f} {kind} {fields}\n")
        out.flush()

    rclpy.init()
    node = Node("hil_blind_probe")
    node.create_subscription(
        LaserScan, SCAN_TOPIC,
        lambda m: write("scan", f"{m.header.stamp.sec}.{m.header.stamp.nanosec:09d}"),
        qos_profile_sensor_data,
    )
    node.create_subscription(
        Twist, EMERGENCY_TOPIC,
        lambda m: write("emerg", f"{m.linear.x:+.3f} {m.angular.z:+.3f}"), 10,
    )
    node.create_subscription(
        Twist, MUX_OUTPUT_TOPIC,
        lambda m: write("mux", f"{m.linear.x:+.3f} {m.angular.z:+.3f}"), 10,
    )
    node.create_subscription(
        Odometry, ODOM_TOPIC,
        lambda m: write(
            "odom",
            f"{m.twist.twist.linear.x:+.3f} {m.twist.twist.angular.z:+.3f} {m.pose.pose.position.x:+.3f}",
        ),
        qos_profile_sensor_data,
    )
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    out.close()


if __name__ == "__main__":
    main()

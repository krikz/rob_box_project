#!/usr/bin/env python3
"""Где робот и какая у него карта - строками JSON в stdout. Запускает ``wifi_survey.py`` в контейнере с ROS 2.

Каждая строка - одно из двух::

    {"t": 1798600000.1, "pose": [x, y, yaw]}      место в кадре карты, раз в секунду
    {"t": 1798600000.1, "map": {...}}             карта: размеры, клетка, начало и клетки (zlib + base64)

Место берётся из ``/rtabmap/localization_pose``, а не из ``/tf``: слушатель TF в Python занимает почти половину ядра
(``map_pose.py``), а здесь нужна одна точка в секунду. Закрылся stdin (хост-программа умерла) - выходит и этот.
"""

from __future__ import annotations

import base64
import json
import math
import os
import sys
import threading
import time
import zlib

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

#: Карта растёт на ходу: чаще этого её не пересылаем.
MAP_EVERY_S = 20.0


def say(payload: dict) -> None:
    """Одна строка наружу; читателя нет - выходим."""
    try:
        sys.stdout.write(json.dumps({"t": time.time(), **payload}, separators=(",", ":")) + "\n")
        sys.stdout.flush()
    except (BrokenPipeError, ValueError):
        os._exit(0)


def yaw_of(orientation) -> float:
    """Курс из кватерниона, радианы."""
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y**2 + orientation.z**2),
    )


class PoseStream(Node):
    """Две подписки: место и карта."""

    def __init__(self) -> None:
        super().__init__("survey_pose_stream")
        self._map_sent = 0.0
        self._map_sum = None
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
        )
        self.create_subscription(PoseWithCovarianceStamped, "/rtabmap/localization_pose", self._pose, 10)
        self.create_subscription(OccupancyGrid, "/rtabmap/map", self._map, latched)

    def _pose(self, message: PoseWithCovarianceStamped) -> None:
        pose = message.pose.pose
        say({"pose": [round(pose.position.x, 3), round(pose.position.y, 3), round(yaw_of(pose.orientation), 3)]})

    def _map(self, message: OccupancyGrid) -> None:
        now = time.monotonic()
        if now - self._map_sent < MAP_EVERY_S and self._map_sum is not None:
            return
        cells = bytes(value & 0xFF for value in message.data)
        checksum = zlib.crc32(cells)
        if checksum == self._map_sum:
            return
        self._map_sent, self._map_sum = now, checksum
        info = message.info
        say(
            {
                "map": {
                    "width": info.width,
                    "height": info.height,
                    "resolution": info.resolution,
                    "origin": [info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation)],
                    "cells": base64.b64encode(zlib.compress(cells)).decode("ascii"),
                }
            }
        )


def leave_with_host() -> None:
    """Хост закрыл stdin - работа кончена: ``docker exec`` сам процесс в контейнере не гасит."""
    while sys.stdin.read(1):
        pass
    os._exit(0)


def main() -> None:
    threading.Thread(target=leave_with_host, daemon=True).start()
    rclpy.init()
    node = PoseStream()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

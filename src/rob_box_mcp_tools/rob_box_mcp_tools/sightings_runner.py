"""Журнал встреч без ROS: поза робота, кадры лиц, встречи и запись (узел - :mod:`rob_box_mcp_tools.face_sightings_node`).

Время встречи - время прихода кадра на часах платы (не штамп кадра): на стенде HIL штампы - время сима, а давность и
«то же время дня» мест считаются по настоящим часам.
"""

from __future__ import annotations

import math
import sqlite3
import time
from typing import Any, Callable, Iterable, Optional, Tuple

from rob_box_mcp_tools.core.sightings import CAMERA_HFOV_DEG, Sample, Visit, VisitTracker, person_point

#: Поза робота старше этого, с, - встреча без позы (точка только из глубины).
POSE_MAX_AGE_S = 3.0
FACE_CLASS = "face"
FRONT_SOURCES: Tuple[str, ...] = ("oak_d",)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class LazyStore:
    """Хранилище открывается при первой записи: узел создаётся и там, где базы реестра нет (CI, #5665)."""

    def __init__(self, factory: Callable[[], Any], log: Callable[[str, str], None], of_what: str = "встреч") -> None:
        self.factory = factory
        self.log = log
        self.of_what = of_what
        self.store: Any = None
        self.failed = False

    def _open(self) -> Any:
        if self.store is None and not self.failed:
            try:
                self.store = self.factory()
            except (OSError, sqlite3.Error) as error:
                self.failed = True
                self.log("warning", f"📍 база журнала {self.of_what} не открылась, не веду его: {error}")
        return self.store

    def active_map_id(self) -> Optional[str]:
        store = self._open()
        return None if store is None else store.active_map_id()

    def add(self, map_id: str, row: dict) -> None:
        store = self._open()
        if store is not None:
            store.add(map_id, row)


class SightingsRunner:
    """Всё, что делает узел, без ROS. ``store`` - :class:`SightingsStore` или :class:`LazyStore`."""

    def __init__(self, store: Any, log: Callable[[str, str], None], clock: Callable[[], float] = time.time,
                 tracker: Optional[VisitTracker] = None, pose_max_age_s: float = POSE_MAX_AGE_S,
                 hfov_deg: float = CAMERA_HFOV_DEG, sources: Iterable[str] = FRONT_SOURCES) -> None:
        self.store = store
        self.log = log
        self.clock = clock
        self.tracker = tracker or VisitTracker()
        self.pose_max_age_s = float(pose_max_age_s)
        self.hfov_deg = float(hfov_deg)
        self.sources = tuple(sources)
        self.pose: Optional[Tuple[float, float, float]] = None
        self.pose_t: float = -1.0
        self.no_map_warned = False
        self.written = 0

    def on_pose(self, x: float, y: float, yaw: float) -> None:
        self.pose = (float(x), float(y), float(yaw))
        self.pose_t = self.clock()

    def robot_pose(self, now: float) -> Optional[Tuple[float, float, float]]:
        if self.pose is None or now - self.pose_t > self.pose_max_age_s:
            return None
        return self.pose

    def on_face(self, source: str, candidate_id: str, similarity: float, bbox_cx_px: float, bbox_w_px: float,
                image_width: int, map_point: Optional[Tuple[float, float]]) -> None:
        """Кадр лица. Не наша камера или лицо без записи галереи - мимо."""
        if source not in self.sources or not candidate_id:
            return
        now = self.clock()
        robot = self.robot_pose(now)
        point, kind = person_point(robot, map_point, bbox_cx_px, image_width, bbox_w_px, hfov_deg=self.hfov_deg)
        sample = Sample(t=now, person_id=candidate_id, robot=robot, person=point, source=kind,
                        face_px=float(bbox_w_px), similarity=float(similarity))
        for visit in self.tracker.feed(sample):
            self.write(visit)

    def tick(self) -> None:
        for visit in self.tracker.tick(self.clock()):
            self.write(visit)

    def flush(self) -> None:
        for visit in self.tracker.flush():
            self.write(visit)

    def write(self, visit: Visit) -> None:
        try:
            self._write(visit)
        except sqlite3.Error as error:
            # База занята или не открылась: теряем одну встречу, а не узел со всеми открытыми.
            self.log("warning", f"📍 встречу не записал: {type(error).__name__}: {error}")

    def _write(self, visit: Visit) -> None:
        row = visit.summary()
        map_id = self.store.active_map_id()
        if not map_id:
            if not self.no_map_warned:
                self.log("warning", "📍 нет активной карты в реестре: встречи не записываю (место без карты бессмысленно)")
                self.no_map_warned = True
            return
        self.no_map_warned = False
        self.store.add(map_id, row)
        self.written += 1
        where = "место ?"
        if row["person_x"] is not None:
            where = f"место ({row['person_x']:.1f}, {row['person_y']:.1f}) [{row['person_source']}]"
        robot = "" if row["robot_x"] is None else f", робот ({row['robot_x']:.1f}, {row['robot_y']:.1f})"
        self.log(
            "info",
            f"📍 встреча {str(row['person_id'])[:8]}: {visit.duration_s:.0f} с, кадров {row['samples']}, {where}{robot}",
        )

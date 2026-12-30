"""Журнал встреч и «где искать человека» (слово владельца 17.12): ядро, хранилище, узел без ROS."""

import math
import sqlite3

import pytest

from rob_box_mcp_tools.core import sightings as sg
from rob_box_mcp_tools.sightings_runner import LazyStore, SightingsRunner, yaw_from_quaternion
from rob_box_mcp_tools.sightings_store import SightingsStore

PETR = "98518eae-1755-4abe-800f-6a0b33a0a6d3"
OLGA = "20ade82d-0310-4fd6-9668-4b40229f2a35"


def sample(t, person=PETR, robot=(0.0, 0.0, 0.0), point=(2.0, 0.0), source=sg.SOURCE_DEPTH, face_px=80.0, sim=0.9):
    return sg.Sample(t=t, person_id=person, robot=robot, person=point, source=source, face_px=face_px, similarity=sim)


# --- встречи ---------------------------------------------------------------------------------------------------------

def test_visit_closes_after_gap_and_keeps_samples():
    tracker = sg.VisitTracker(gap_s=10.0, max_s=120.0, min_samples=2)
    assert tracker.feed(sample(100.0)) == []
    assert tracker.feed(sample(105.0)) == []
    assert tracker.tick(112.0) == []  # пауза 7 с - ещё та же встреча
    (visit,) = tracker.tick(116.0)
    assert visit.person_id == PETR and len(visit.samples) == 2 and visit.duration_s == pytest.approx(5.0)
    assert tracker.open == {}


def test_long_pause_starts_new_visit():
    tracker = sg.VisitTracker(gap_s=10.0)
    tracker.feed(sample(0.0))
    tracker.feed(sample(1.0))
    (first,) = tracker.feed(sample(30.0))
    assert first.t_end == 1.0
    assert tracker.open[PETR].t_start == 30.0


def test_long_stay_is_split_by_max_duration():
    tracker = sg.VisitTracker(gap_s=10.0, max_s=60.0)
    closed = []
    for t in range(0, 130, 5):
        closed += tracker.feed(sample(float(t)))
    assert len(closed) == 2  # 0..55, 60..115; третья ещё открыта
    assert all(visit.duration_s < 60.0 for visit in closed)


def test_single_frame_is_not_a_visit():
    tracker = sg.VisitTracker(min_samples=2)
    tracker.feed(sample(0.0))
    assert tracker.tick(50.0) == []


def test_people_are_tracked_separately():
    tracker = sg.VisitTracker()
    for t in (0.0, 1.0, 2.0):
        tracker.feed(sample(t, PETR))
        tracker.feed(sample(t + 0.5, OLGA, point=(5.0, 5.0)))
    closed = tracker.tick(30.0)
    assert sorted(visit.person_id for visit in closed) == sorted([PETR, OLGA])


# --- точка человека --------------------------------------------------------------------------------------------------

def test_depth_point_is_taken_as_is():
    point, kind = sg.person_point((0.0, 0.0, 0.0), (3.25, -1.5), 640.0, 1280, 80.0)
    assert point == (3.25, -1.5) and kind == sg.SOURCE_DEPTH


def test_estimate_from_face_width_and_bearing():
    focal = 640.0 / math.tan(math.radians(sg.CAMERA_HFOV_DEG) / 2.0)
    point, kind = sg.person_point((1.0, 2.0, 0.0), None, 640.0, 1280, 80.0)
    assert kind == sg.SOURCE_ESTIMATE
    assert point == pytest.approx((1.0 + focal * 0.16 / 80.0, 2.0))
    right, _ = sg.person_point((0.0, 0.0, 0.0), None, 1100.0, 1280, 80.0)
    assert right[1] < 0.0, "лицо правее центра кадра - человек правее робота"
    turned, _ = sg.person_point((0.0, 0.0, math.pi / 2), None, 640.0, 1280, 80.0)
    assert turned[0] == pytest.approx(0.0, abs=1e-9) and turned[1] > 0.0


def test_estimate_needs_robot_pose_and_clamps_range():
    assert sg.person_point(None, None, 640.0, 1280, 80.0) == (None, "")
    near, _ = sg.person_point((0.0, 0.0, 0.0), None, 640.0, 1280, 2000.0)
    far, _ = sg.person_point((0.0, 0.0, 0.0), None, 640.0, 1280, 2.0)
    assert near[0] == pytest.approx(sg.ESTIMATE_RANGE_M[0]) and far[0] == pytest.approx(sg.ESTIMATE_RANGE_M[1])


def test_nan_depth_point_falls_back_to_estimate():
    point, kind = sg.person_point((0.0, 0.0, 0.0), (float("nan"), 1.0), 640.0, 1280, 80.0)
    assert kind == sg.SOURCE_ESTIMATE and point[0] > 0.0


# --- строка журнала --------------------------------------------------------------------------------------------------

def test_summary_medians_and_depth_preferred():
    visit = sg.Visit(PETR, 0.0, 0.0)
    visit.add(sample(0.0, robot=(1.0, 1.0, math.pi - 0.1), point=(2.0, 2.0), source=sg.SOURCE_ESTIMATE, face_px=60.0))
    visit.add(sample(1.0, robot=(1.2, 1.0, -math.pi + 0.1), point=(3.0, 3.0), source=sg.SOURCE_DEPTH, face_px=90.0))
    visit.add(sample(2.0, robot=(1.4, 1.0, math.pi), point=(3.2, 3.0), source=sg.SOURCE_DEPTH, face_px=70.0))
    row = visit.summary()
    assert row["samples"] == 3 and row["max_face_px"] == 90.0
    assert row["robot_x"] == pytest.approx(1.2) and abs(abs(row["robot_yaw"]) - math.pi) < 0.01
    assert row["person_source"] == sg.SOURCE_DEPTH and row["person_x"] == pytest.approx(3.1)


def test_summary_without_any_place():
    visit = sg.Visit(PETR, 0.0, 0.0)
    visit.add(sg.Sample(t=0.0, person_id=PETR, robot=None, person=None))
    row = visit.summary()
    assert row["robot_x"] is None and row["person_x"] is None and row["person_source"] == ""


# --- места -----------------------------------------------------------------------------------------------------------

NOW = 1_797_520_000.0


def row(t_end, x, y, robot=(0.0, 0.0, 0.0), duration=10.0):
    return {"t_start": t_end - duration, "t_end": t_end, "person_x": x, "person_y": y,
            "robot_x": robot[0], "robot_y": robot[1], "robot_yaw": robot[2]}


def test_places_cluster_and_probabilities_sum_to_one():
    rows = [row(NOW - 3600, 5.0, 5.0), row(NOW - 7200, 5.5, 5.2), row(NOW - 4000, 20.0, 1.0)]
    found = sg.places(rows, NOW)
    assert len(found) == 2
    assert sum(place.probability for place in found) == pytest.approx(1.0)
    assert found[0].visits == 2 and found[0].x == pytest.approx(5.25, abs=0.3)
    assert found[0].probability > found[1].probability


def test_recent_place_beats_old_frequent_one():
    old = [row(NOW - 86400 * 9 - i * 60, 1.0, 1.0) for i in range(3)]
    fresh = [row(NOW - 600, 10.0, 0.0)]
    found = sg.places(old + fresh, NOW)
    assert (found[0].x, found[0].y) == pytest.approx((10.0, 0.0))


def test_view_pose_is_latest_robot_pose_facing_place():
    rows = [row(NOW - 100, 4.0, 0.0, robot=(1.0, 0.0, 2.0)), row(NOW - 5000, 4.2, 0.1, robot=(0.0, 3.0, 0.0))]
    (place,) = sg.places(rows, NOW)
    vx, vy, vyaw = place.view
    assert (vx, vy) == (1.0, 0.0)
    assert vyaw == pytest.approx(math.atan2(place.y - vy, place.x - vx))
    assert place.last_seen == NOW - 100


def test_place_without_person_point_uses_robot_point_and_caps_count():
    rows = [{"t_start": NOW - 10, "t_end": NOW, "person_x": None, "person_y": None,
             "robot_x": 7.0, "robot_y": 7.0, "robot_yaw": 0.0}]
    rows += [row(NOW - 60, 3.0 * i, 0.0) for i in range(1, 9)]
    found = sg.places(rows, NOW, max_places=3)
    assert len(found) == 3
    assert sg.places([{"t_start": 0.0, "t_end": 1.0}], NOW) == []


def test_same_time_of_day_bonus():
    base = NOW - 3 * 86400  # три дня назад, тот же час
    other = NOW - 3 * 86400 - 6 * 3600  # три дня назад, на 6 часов раньше
    assert sg.visit_weight(row(base, 0, 0), NOW) > sg.visit_weight(row(other, 0, 0), NOW) * 1.4


# --- хранилище -------------------------------------------------------------------------------------------------------

def make_registry(path, active="map-a"):
    with sqlite3.connect(path) as conn:
        conn.execute("CREATE TABLE maps (id INTEGER PRIMARY KEY, map_id TEXT UNIQUE, name TEXT, created_at REAL, "
                     "is_active INTEGER DEFAULT 0)")
        conn.execute("INSERT INTO maps (map_id, name, created_at, is_active) VALUES ('map-old', 'старая', 1, 0)")
        conn.execute("INSERT INTO maps (map_id, name, created_at, is_active) VALUES (?, 'этаж', 2, 1)", (active,))


def test_store_writes_reads_by_prefix_and_keeps_limit(tmp_path):
    db = tmp_path / "registry.db"
    make_registry(db)
    store = SightingsStore(str(db), keep_per_person=3)
    assert store.active_map_id() == "map-a"
    for i in range(5):
        store.add("map-a", {"person_id": PETR, "t_start": i, "t_end": i + 1.0, "samples": 4, "person_x": 1.0,
                            "person_y": 2.0, "person_source": "depth"}, now=100.0 + i)
    store.add("map-a", {"person_id": OLGA, "t_start": 0, "t_end": 1.0, "samples": 2})
    store.add("map-old", {"person_id": PETR, "t_start": 0, "t_end": 1.0, "samples": 2})
    rows = store.visits("map-a", [PETR[:8]])
    assert [r["t_end"] for r in rows] == [5.0, 4.0, 3.0]
    assert store.count("map-a") == 4 and store.count() == 5
    assert store.visits("map-a", []) == []


def test_store_closes_the_file_after_every_call(tmp_path, monkeypatch):
    """30.12.2026: журнал не закрывал базу, за 15 часов узел упёрся в 1024 открытых файла и упал."""
    db = tmp_path / "registry.db"
    make_registry(db)
    opened = []
    real_connect = sqlite3.connect

    def connect(*args, **kwargs):
        opened.append(real_connect(*args, **kwargs))
        return opened[-1]

    monkeypatch.setattr(sqlite3, "connect", connect)
    store = SightingsStore(str(db))
    store.active_map_id()
    store.add("map-a", {"person_id": PETR, "t_start": 0, "t_end": 1.0, "samples": 2})
    store.visits("map-a", [PETR])
    store.count()
    store.forget([PETR])
    assert len(opened) == 6
    for connection in opened:
        with pytest.raises(sqlite3.ProgrammingError):
            connection.execute("SELECT 1")
    assert store.count("map-a") == 0, "записи закреплены, хотя файл каждый раз закрывали"


def test_store_without_registry_has_no_active_map(tmp_path):
    store = SightingsStore(str(tmp_path / "empty.db"))
    assert store.active_map_id() is None


# --- узел без ROS ----------------------------------------------------------------------------------------------------

class FakeStore:
    def __init__(self, map_id="map-a"):
        self.map_id = map_id
        self.rows = []

    def active_map_id(self):
        return self.map_id

    def add(self, map_id, row):
        self.rows.append((map_id, row))


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def runner(store=None):
    logs = []
    clock = Clock()
    run = SightingsRunner(store or FakeStore(), lambda level, line: logs.append((level, line)), clock=clock)
    return run, clock, logs


def test_runner_records_visit_with_robot_pose_and_estimate():
    run, clock, logs = runner()
    run.on_pose(1.0, 2.0, 0.0)
    for _ in range(3):
        run.on_face("oak_d", PETR, 0.82, 640.0, 80.0, 1280, None)
        clock.t += 1.0
    clock.t += 20.0
    run.tick()
    ((map_id, row_out),) = run.store.rows
    assert map_id == "map-a" and row_out["person_id"] == PETR and row_out["samples"] == 3
    assert row_out["robot_x"] == pytest.approx(1.0) and row_out["person_source"] == sg.SOURCE_ESTIMATE
    assert any("📍 встреча 98518eae" in line for _, line in logs)


def test_runner_stale_pose_keeps_depth_point_only():
    run, clock, _ = runner()
    run.on_pose(1.0, 2.0, 0.0)
    clock.t += 10.0  # поза устарела
    run.on_face("oak_d", PETR, 0.9, 640.0, 80.0, 1280, (4.0, 4.0))
    clock.t += 1.0
    run.on_face("oak_d", PETR, 0.9, 640.0, 80.0, 1280, (4.2, 4.0))
    run.flush()
    ((_, row_out),) = run.store.rows
    assert row_out["robot_x"] is None and row_out["person_source"] == sg.SOURCE_DEPTH


def test_runner_ignores_other_cameras_and_unknown_faces():
    run, clock, _ = runner()
    run.on_face("ceiling_camera", PETR, 0.9, 640.0, 80.0, 1280, None)
    run.on_face("oak_d", "", 0.9, 640.0, 80.0, 1280, None)
    clock.t += 30.0
    run.tick()
    run.flush()
    assert run.store.rows == [] and run.tracker.open == {}


def test_runner_survives_a_busy_database():
    class BusyStore(FakeStore):
        def add(self, map_id, row):
            raise sqlite3.OperationalError("database is locked")

    run, clock, logs = runner(BusyStore())
    for _ in range(2):
        run.on_face("oak_d", PETR, 0.9, 640.0, 80.0, 1280, (1.0, 1.0))
        clock.t += 1.0
    clock.t += 30.0
    run.tick()
    assert run.written == 0
    assert any(level == "warning" and "database is locked" in line for level, line in logs)


def test_runner_without_active_map_warns_once_and_skips():
    run, clock, logs = runner(FakeStore(map_id=None))
    for _ in range(2):
        for _ in range(2):
            run.on_face("oak_d", PETR, 0.9, 640.0, 80.0, 1280, (1.0, 1.0))
            clock.t += 1.0
        clock.t += 30.0
        run.tick()
    assert run.store.rows == []
    assert sum(1 for level, line in logs if level == "warning" and "нет активной карты" in line) == 1


def test_yaw_from_quaternion():
    assert yaw_from_quaternion(0.0, 0.0, math.sin(0.4), math.cos(0.4)) == pytest.approx(0.8)


def test_lazy_store_opens_on_first_use_and_survives_bad_path(tmp_path):
    logs = []
    opened = []

    def factory():
        opened.append(1)
        return SightingsStore(str(tmp_path / "missing_dir" / "x.db"))

    lazy = LazyStore(factory, lambda level, line: logs.append((level, line)))
    assert opened == []  # создание узла базу не трогает
    assert lazy.active_map_id() is None
    lazy.add("map-a", {"person_id": PETR, "t_start": 0, "t_end": 1.0, "samples": 2})
    assert len(opened) == 1 and any("не открылась" in line for _, line in logs)


def test_lazy_store_delegates(tmp_path):
    db = tmp_path / "registry.db"
    make_registry(db)
    lazy = LazyStore(lambda: SightingsStore(str(db)), lambda *a: None)
    assert lazy.active_map_id() == "map-a"
    lazy.add("map-a", {"person_id": PETR, "t_start": 0, "t_end": 1.0, "samples": 2})
    assert SightingsStore(str(db)).count("map-a") == 1

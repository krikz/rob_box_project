"""Докстанция в симе (#6302, опыт 20.12.2026): мир polygon_dock, мост метки, стенд стыковок, параметры и оверлей.

Сама стыковка — на песочнице (docker/sim/compose.dock.yaml), здесь — согласованность чисел и файлов.
"""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from rob_box_sim.world_sdf import boxes_from_sdf

from rob_box_sim import apriltag_world as aw
from rob_box_sim import dock_bench, dock_pose_relay

REPO = Path(__file__).resolve().parents[3]
WORLDS = REPO / "src" / "rob_box_sim" / "worlds"
PARAMS = REPO / "src" / "rob_box_sim" / "config" / "docking" / "docking_sim.yaml"
OVERLAY = REPO / "docker" / "sim" / "compose.dock.yaml"


def _docking() -> dict:
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["docking_server"]["ros__parameters"]


def test_committed_dock_world_equals_generator(tmp_path):
    (tmp_path / "polygon.sdf").write_text((WORLDS / "polygon.sdf").read_text(encoding="utf-8"), encoding="utf-8")
    for path in aw.write_tag_world(tmp_path, "polygon_dock"):
        committed = (WORLDS / path.relative_to(tmp_path)).read_bytes()
        if path.suffix == ".sdf":
            committed = committed.replace(b"\r\n", b"\n")
        assert committed == path.read_bytes(), f"перегенерируй: python3 -m rob_box_sim.apriltag_world {WORLDS}"


def test_dock_stands_on_floor_against_wall_under_its_tag():
    walls = boxes_from_sdf((WORLDS / "polygon.sdf").read_text(encoding="utf-8"))
    dock, tag = aw.POLYGON_DOCK, aw.POLYGON_DOCK_TAG
    back = (dock.x - math.cos(dock.yaw) * (dock.depth / 2 + 0.005), dock.y)
    assert any(abs(back[0] - b.cx) <= b.sx / 2 and abs(back[1] - b.cy) <= b.sy / 2 for b in walls), "за базой нет стены"
    assert tag.tag_id == 0 and tag.y == pytest.approx(dock.y) and tag.yaw == pytest.approx(dock.yaw)
    assert tag.z - aw.TAG_PLATE_M / 2 > dock.height, "метка не над базой"
    world = (WORLDS / "polygon_dock.sdf").read_text(encoding="utf-8")
    assert '<model name="charging_dock">' in world and "tag36h11_0" in world


def test_docked_pose_agrees_with_bench_params_and_detection_offset():
    docked = aw.docked_base_pose(aw.POLYGON_DOCK)
    assert docked == pytest.approx(dock_bench.DOCKED, abs=1e-4)
    p = _docking()
    x, y, yaw = p["home"]["pose"]
    assert (x, y) == pytest.approx(docked[:2], abs=1e-4)
    # Курс станции в базе — внутрь станции, робот на ней смотрит в комнату.
    assert math.cos(yaw - docked[2]) == pytest.approx(-1.0, abs=1e-4)
    tag_x = aw.POLYGON_DOCK_TAG.x
    dock_p = p["simple_charging_dock"]
    assert dock_p["external_detection_translation_x"] == pytest.approx(-(docked[0] - tag_x), abs=1e-3)


def test_docking_params_backward_on_lidar_odometry():
    p = _docking()
    dock_p = p["simple_charging_dock"]
    assert dock_p["dock_direction"] == "backward" and dock_p["rotate_to_dock"] is True
    assert dock_p["use_external_detection_pose"] is True
    # apriltag_ros: z метки к камере → pitch +pi/2 (образец nav2_bringup — -1.57 под другой детектор).
    assert dock_p["external_detection_rotation_pitch"] == pytest.approx(math.pi / 2, abs=1e-3)
    assert p["fixed_frame"] == "icp_odom", "колёсная одометрия плывёт на развороте (опыт 20.12: 32 см)"
    assert p["enable_stamped_cmd_vel"] is False, "twist_mux робота — на Twist"
    assert p["docks"] == ["home"]


def test_relay_picks_tag_transform_by_child_frame():
    assert dock_pose_relay.tag_frame(0) == "tag36h11:0"
    tfs = [SimpleNamespace(child_frame_id="odom"), SimpleNamespace(child_frame_id="tag36h11:0", n=1),
           SimpleNamespace(child_frame_id="tag36h11:21"), SimpleNamespace(child_frame_id="tag36h11:0", n=2)]
    assert dock_pose_relay.pick_transform(tfs, "tag36h11:0").n == 2
    assert dock_pose_relay.pick_transform(tfs[:1], "tag36h11:0") is None


def test_bench_miss_and_summary():
    err, yaw = dock_bench.miss((-0.9764, 1.03, math.radians(5.0)))
    assert err == pytest.approx(0.05, abs=1e-3) and yaw == pytest.approx(5.0)
    rows = [{"docked": True, "err_xy_m": 0.05, "err_yaw_deg": -4.0, "time_s": 24.0},
            {"docked": True, "err_xy_m": 0.07, "err_yaw_deg": 8.0, "time_s": 41.0},
            {"docked": False, "err_xy_m": 0.5, "err_yaw_deg": 0.0, "time_s": 90.0}]
    assert dock_bench.summary(rows).startswith("docked 2/3")
    assert dock_bench.summary([]) == "docked 0/0"


def test_overlay_mounts_existing_files_and_runs_server_with_lifecycle_manager():
    compose = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))
    services = compose["services"]
    assert {"docking", "dock-tag-pose", "dock-bench"} <= set(services)
    for name in ("docking", "dock-tag-pose", "dock-bench"):
        for volume in services[name]["volumes"]:
            src = volume.split(":", 1)[0]
            if src.startswith("${"):
                continue
            assert (OVERLAY.parent / src).resolve().exists(), f"{name}: нет {src}"
    cmd = " ".join(services["docking"]["command"])
    assert "opennav_docking" in cmd and "lifecycle_manager_docking" in cmd and "autostart:=true" in cmd
    assert services["dock-bench"]["profiles"] == ["dockbench"]

"""Докстанция в симе (#6302, опыт 20.12.2026): мир polygon_dock, стенд стыковок, параметры и оверлей.

Сама стыковка — на песочнице (docker/sim/compose.dock.yaml), здесь — согласованность чисел и файлов.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest
import yaml
from rob_box_sim.world_sdf import boxes_from_sdf

from rob_box_sim import apriltag_world as aw
from rob_box_sim import dock_bench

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


def test_tag_pose_is_the_robot_node_for_the_dock_tag():
    """Позу метки в симе даёт узел робота ``dock_tag_pose`` (#6597/#6610), а не копия: сим проверяет тот же код."""
    service = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))["services"]["dock-tag-pose"]
    command = service["command"]
    assert command[command.index("-m") + 1] == "rob_box_perception.dock_tag_pose_node"
    assert f"tag_id:={aw.POLYGON_DOCK_TAG.tag_id}" in command and "use_sim_time:=true" in command
    assert service["environment"]["PYTHONPATH"] == "/perception_src"
    assert "../../src/rob_box_perception:/perception_src:ro" in service["volumes"]
    node = REPO / "src" / "rob_box_perception" / "rob_box_perception" / "dock_tag_pose_node.py"
    assert node.exists()
    # Тема по умолчанию — та, что слушает SimpleChargingDock (use_external_detection_pose).
    assert "'output_topic', 'detected_dock_pose'" in node.read_text(encoding="utf-8")


def test_bench_miss_and_summary():
    err, yaw = dock_bench.miss((-0.9764, 1.03, math.radians(5.0)))
    assert err == pytest.approx(0.05, abs=1e-3) and yaw == pytest.approx(5.0)
    rows = [{"docked": True, "err_xy_m": 0.05, "err_yaw_deg": -4.0, "time_s": 24.0},
            {"docked": True, "err_xy_m": 0.07, "err_yaw_deg": 8.0, "time_s": 41.0},
            {"docked": False, "err_xy_m": 0.5, "err_yaw_deg": 0.0, "time_s": 90.0}]
    assert dock_bench.summary(rows).startswith("docked 2/3")
    assert "undock" not in dock_bench.summary(rows), "строки без замера съезда — без счёта съезда"
    assert dock_bench.summary([]) == "docked 0/0"


def test_undock_without_motion_is_a_hollow_success():
    """Проба Шкипера 20.12: после стыковки с промахом больше docking_threshold сервер пишет «Robot is not in the dock,
    no need to undock» и закрывает съезд успехом без хода. Стенд судит съезд по правде Gazebo."""
    moved = {"docked": True, "err_xy_m": 0.03, "err_yaw_deg": 1.0, "time_s": 25.0, "undocked": True,
             "undock_moved_m": 0.62}
    hollow = dict(moved, undock_moved_m=0.004)
    failed = dict(moved, undocked=False, undock_moved_m=0.0)
    assert [dock_bench.undock_verdict(r) for r in (moved, hollow, failed)] == ["moved", "hollow", "failed"]
    assert dock_bench.summary([moved, hollow, failed]).endswith("undock moved 1/3 (hollow 1, failed 1)")
    assert "undock_moved_m" in dock_bench.FIELDS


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


class _ComposeLoader(yaml.SafeLoader):
    """SafeLoader + теги слияния compose (``!override`` / ``!reset``), как в tests/unit/docker/test_sim_compose.py."""


def _compose_passthrough(loader, node):
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node)
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node)
    return loader.construct_scalar(node)


_ComposeLoader.add_constructor("!override", _compose_passthrough)
_ComposeLoader.add_constructor("!reset", _compose_passthrough)


def test_overlay_services_depend_only_on_services_of_their_profiles():
    """compose отказывает целиком, если включённый сервис ссылается на выключенный профилем: 20.12
    `--profile dockbench run dock-bench` падал на «dock-tag-pose depends on undefined service apriltag».

    Зависимость включена всегда, когда включён сервис: у неё нет профилей, или каждый профиль сервиса есть у неё."""
    base_text = (OVERLAY.parent / "compose.yaml").read_text(encoding="utf-8")
    base = yaml.load(base_text, Loader=_ComposeLoader)["services"]  # noqa: S506 — SafeLoader
    overlay_text = OVERLAY.read_text(encoding="utf-8")
    overlay = yaml.load(overlay_text, Loader=_ComposeLoader)["services"]  # noqa: S506 — SafeLoader
    services = {**base, **overlay}
    for name, service in overlay.items():
        own = set(service.get("profiles", []))
        for dependency in service.get("depends_on", []):
            theirs = set(services[dependency].get("profiles", []))
            assert not theirs or (own and own <= theirs), (
                f"{name} → {dependency}: {sorted(own)} против {sorted(theirs)}"
            )

"""Докстанция в симе (#6302, опыт 20.12.2026): мир polygon_dock, стенд стыковок, параметры и оверлей.

Сама стыковка — на песочнице (docker/sim/compose.dock.yaml), здесь — согласованность чисел и файлов.
"""

from __future__ import annotations

import json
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
CEILING_PARAMS = PARAMS.with_name("docking_sim_ceiling.yaml")
CEILING_CALIBRATION = REPO / "docker" / "vision" / "config" / "ceiling-camera" / "ceiling_camera.yaml"
OVERLAY = REPO / "docker" / "sim" / "compose.dock.yaml"


def _docking(params: Path = PARAMS) -> dict:
    return yaml.safe_load(params.read_text(encoding="utf-8"))["docking_server"]["ros__parameters"]


@pytest.mark.parametrize("name", ["polygon_dock", "polygon_dock_ceiling"])
def test_committed_dock_world_equals_generator(tmp_path, name):
    (tmp_path / "polygon.sdf").write_text((WORLDS / "polygon.sdf").read_text(encoding="utf-8"), encoding="utf-8")
    for path in aw.write_tag_world(tmp_path, name):
        committed = (WORLDS / path.relative_to(tmp_path)).read_bytes()
        if path.suffix in (".sdf", ".json"):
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
    names = ("docking", "dock-tag-pose", "ceiling-apriltag", "dock-ceiling-pose", "dock-bench")
    assert set(names) <= set(services)
    for name in names:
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


# ── станция по меткам на потолке (слово владельца 29.12.2026) ─────────────────
#: Потолочная камера над полом, м: base_link на 0,1086 и её 0,4615 над ним (rob_box.xacro).
CEILING_CAMERA_Z = 0.57
#: Насколько дальше заданного начала заезда вставал робот: Nav2 отдаёт цель с допуском (проба 29.12, до 0,23 м).
STAGING_OVERSHOOT_M = 0.25


def _seen_ahead_and_behind(tag_z: float) -> tuple[float, float]:
    """Сколько метров вперёд и назад от себя видит камера на высоте метки, чтобы плашка попала в кадр целиком.

    Верх кадра - вперёд; фокус и центр - из калибровки камеры робота.
    """
    camera = yaml.safe_load(CEILING_CALIBRATION.read_text(encoding="utf-8"))
    fy, cy = camera["projection_matrix"]["data"][5:7]
    metres_per_pixel = (tag_z - CEILING_CAMERA_Z) / fy
    half = aw.TAG_PLATE_M / 2
    return cy * metres_per_pixel - half, (camera["image_height"] - cy) * metres_per_pixel - half


def _dock_layout() -> dict:
    return json.loads((WORLDS / "polygon_dock_ceiling.dock_tags.json").read_text(encoding="utf-8"))


def test_first_ceiling_tag_hangs_over_the_camera_of_the_docked_robot():
    layout = _dock_layout()
    assert layout["frame"] == "dock" and layout["size"] == aw.TAG_BLACK_M
    first = layout["tags"]["100"]
    assert (first["x"], first["y"]) == pytest.approx(aw.CEILING_CAMERA_IN_BASE, abs=1e-3)
    assert all(tag["yaw"] == 0.0 for tag in layout["tags"].values()), "верх рисунка - вперёд, как у стоящего робота"
    # Мир и раскладка - про одно место: метка 100 в мире стоит там же, где её ждёт робот на станции.
    x, y, yaw = aw.docked_base_pose(aw.POLYGON_DOCK)
    tag = aw.POLYGON_DOCK_CEILING_TAGS[0]
    assert yaw == 0.0 and (tag.x - x, tag.y - y) == pytest.approx((first["x"], first["y"]), abs=1e-3)
    assert tag.pitch == pytest.approx(math.pi / 2), "лицом вниз"


def test_some_ceiling_tag_is_in_view_all_the_way_from_staging_to_the_dock():
    """Без метки в кадре сервер едет по последней позе, а в начале заезда отказывает (проба 29.12 с четырьмя метками)."""
    tags = [(tag["x"], tag["z"]) for tag in _dock_layout()["tags"].values()]
    staging = -_docking(CEILING_PARAMS)["simple_charging_dock"]["staging_x_offset"]
    steps = 200
    for i in range(steps + 1):
        robot = (staging + STAGING_OVERSHOOT_M) * i / steps
        camera = robot + aw.CEILING_CAMERA_IN_BASE[0]
        ahead, behind = _seen_ahead_and_behind(tags[0][1])
        assert any(-behind <= x - camera <= ahead for x, _z in tags), f"в {robot:.2f} м от места меток не видно"


def test_ceiling_params_back_up_straight_and_take_the_dock_pose_as_is():
    p = _docking(CEILING_PARAMS)
    dock_p = p["simple_charging_dock"]
    assert p["home"]["pose"] == _docking()["home"]["pose"]
    assert dock_p["dock_direction"] == "backward" and dock_p["rotate_to_dock"] is False
    assert math.cos(dock_p["staging_yaw_offset"]) == pytest.approx(-1.0, abs=1e-4), "в начало заезда - спиной к станции"
    offsets = {key: value for key, value in dock_p.items()
               if key.startswith(("external_detection_translation", "external_detection_rotation"))}
    assert len(offsets) == 5 and not any(offsets.values()), "узел отдаёт позу станции, а не метки"
    assert p["fixed_frame"] == "icp_odom" and p["enable_stamped_cmd_vel"] is False


def test_ceiling_pose_is_the_robot_node_with_the_layout_of_its_world():
    services = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))["services"]
    node, detector = services["dock-ceiling-pose"], services["ceiling-apriltag"]
    command = node["command"]
    assert command[command.index("-m") + 1] == "rob_box_perception.dock_ceiling_pose_node"
    layout = next(v for v in node["volumes"] if v.endswith(".json:/dock/dock_tags.json:ro"))
    assert layout.startswith("../../src/rob_box_sim/worlds/polygon_dock_ceiling.dock_tags.json:")
    assert "layout_file:=/dock/dock_tags.json" in command and "use_sim_time:=true" in command
    # Детектор - с теми же настройками, что в контейнере потолочной камеры робота.
    assert "/vision_config/apriltag/ceiling_apriltag.yaml" in detector["command"]
    assert "/tf:=/ceiling_camera/apriltag/tf" in detector["command"]
    assert node["profiles"] == detector["profiles"] == ["ceiling"]


def test_bench_splits_the_miss_along_and_across():
    docked = (1.0, 2.0, math.pi / 2)
    assert dock_bench.miss_axes((1.02, 2.05, 0.0), docked) == pytest.approx((0.05, -0.02))
    row = {"docked": True, "err_xy_m": 0.05, "err_yaw_deg": 1.0, "time_s": 24.0}
    rows = [dict(row, err_along_m=0.03, err_across_m=-0.002), dict(row, err_along_m=-0.01, err_across_m=0.001)]
    assert dock_bench.summary(rows).endswith("|across| median 0.002 max 0.002 m; along -0.010..0.030 m")
    assert {"err_along_m", "err_across_m", "approach_across_m"} <= set(dock_bench.FIELDS)

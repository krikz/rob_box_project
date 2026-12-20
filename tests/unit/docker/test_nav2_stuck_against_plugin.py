"""Признак «упёрся» плагином nav2_core::ProgressChecker вместо патча nav2_controller (#6302; #5003, #5512, #5551).

Плагин собирается в образе nav2 против apt Nav2 (docker/main/nav2/rob_box_nav2_plugins) и включается оверлеем
docker/main/config/nav2/progress_checker_stuck_against.yaml — вложенным в штатный CompositeProgressChecker рядом со
штатным SimpleProgressChecker. Поведение проверяет харнесс scripts/nav2/controller_image_check (8 сцен, нужен
образ); здесь — что части сходятся: имена, числа патча, оверлей, слой Dockerfile, тексты срыва.
"""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "docker" / "main" / "nav2"
PACKAGE = NAV2 / "rob_box_nav2_plugins"
HEADER = PACKAGE / "include" / "rob_box_nav2_plugins" / "stuck_against_progress_checker.hpp"
SOURCE = PACKAGE / "src" / "stuck_against_progress_checker.cpp"
PLUGINS_XML = PACKAGE / "progress_checker_plugins.xml"
CMAKE = PACKAGE / "CMakeLists.txt"
PACKAGE_XML = PACKAGE / "package.xml"
PATCH = NAV2 / "controller_stuck_against.patch"
DOCKERFILE = NAV2 / "Dockerfile"
OVERLAY = REPO / "docker" / "main" / "config" / "nav2" / "progress_checker_stuck_against.yaml"
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
CLASS = "rob_box_nav2_plugins::StuckAgainstProgressChecker"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _defaults() -> dict[str, float]:
    """Значения по умолчанию из StuckAgainstConfig в заголовке плагина."""
    header = HEADER.read_text(encoding="utf-8")
    start = header.index("struct StuckAgainstConfig")
    body = header[start : header.index("\n};", start)]
    return {name: float(value) for name, value in re.findall(r"(?:double|int) (\w+)\{(-?[\d.]+)\};", body)}


def _patch_constant(name: str) -> float:
    match = re.search(rf"static constexpr (?:double|int) {name} = ([^;]+);", PATCH.read_text(encoding="utf-8"))
    assert match, name
    return match.group(1).strip()


def test_class_is_exported_under_the_name_the_overlay_loads():
    source = SOURCE.read_text(encoding="utf-8")
    assert f"PLUGINLIB_EXPORT_CLASS({CLASS}, nav2_core::ProgressChecker)" in source
    plugins = PLUGINS_XML.read_text(encoding="utf-8")
    assert f'type="{CLASS}"' in plugins
    assert 'base_class_type="nav2_core::ProgressChecker"' in plugins
    library = re.search(r'<library path="([^"]+)">', plugins).group(1)
    cmake = CMAKE.read_text(encoding="utf-8")
    assert f"add_library({library} SHARED" in cmake
    assert "pluginlib_export_plugin_description_file(nav2_core progress_checker_plugins.xml)" in cmake
    assert "<name>rob_box_nav2_plugins</name>" in PACKAGE_XML.read_text(encoding="utf-8")


def test_defaults_are_the_numbers_of_the_patch():
    defaults = _defaults()
    pairs = {
        "x_max": "kXMax",
        "x_min": "kXMin",
        "y_max": "kYMax",
        "y_min": "kYMin",
        "block_gap": "kBlockGapM",
        "window": "kWindowS",
        "command_hold": "kCmdHoldS",
        "progress_radius": "kProgressRadiusM",
        "progress_yaw": "kProgressYawRad",
        "spin_window": "kSpinWindowS",
        "spin_min_cells": "kSpinMinCells",
    }
    for field, constant in pairs.items():
        assert defaults[field] == float(_patch_constant(constant)), field
    # Покой — половина порогов хода, как kRestRadiusM / kRestYawRad патча.
    assert _patch_constant("kRestRadiusM") == "kProgressRadiusM / 2"
    assert _patch_constant("kRestYawRad") == "kProgressYawRad / 2"
    assert defaults["rest_radius"] == defaults["progress_radius"] / 2
    assert defaults["rest_yaw"] == defaults["progress_yaw"] / 2
    # Порог команды — kCmdEps патча (локальная константа в двух функциях).
    assert "constexpr double kCmdEps = 0.03;" in PATCH.read_text(encoding="utf-8")
    assert defaults["command_epsilon"] == 0.03


def test_body_box_is_the_footprint_of_the_local_costmap():
    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    footprint = yaml.safe_load(params["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    xs = [point[0] for point in footprint]
    ys = [point[1] for point in footprint]
    defaults = _defaults()
    assert (defaults["x_max"], defaults["x_min"]) == (max(xs), min(xs))
    assert (defaults["y_max"], defaults["y_min"]) == (max(ys), min(ys))


def test_failure_texts_are_the_ones_logs_and_checks_read():
    source = SOURCE.read_text(encoding="utf-8")
    signatures = _load("nav2_patch_signatures_plugin", REPO / "scripts" / "hil" / "nav2_patch_signatures.py")
    scenarios = _load("controller_image_check_scenarios", REPO / "scripts" / "nav2" / "controller_image_check" / "scenarios.py")
    assert f'kStuckText[] = "{signatures.STUCK_FAST_PREFIX}"' in source
    assert f'kSpinText[] = "{scenarios.TURN_IN_PLACE_TEXT}"' in source
    assert scenarios.TURN_IN_PLACE_TEXT.startswith(signatures.STUCK_FAST_PREFIX)


def test_overlay_nests_the_plugin_next_to_the_stock_allowance():
    overlay = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))
    checker = overlay["controller_server"]["ros__parameters"]["progress_checker"]
    assert checker["plugin"] == "nav2_controller::CompositeProgressChecker"
    assert checker["progress_checker_plugins"] == ["simple", "stuck_against"]
    assert checker["stuck_against"]["plugin"] == CLASS
    simple = checker["simple"]
    assert simple["plugin"] == "nav2_controller::SimpleProgressChecker"
    # Штатный срок тот же, что у боевого progress_checker.
    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    combat = params["controller_server"]["ros__parameters"]["progress_checker"]
    assert simple["required_movement_radius"] == combat["required_movement_radius"]
    assert simple["movement_time_allowance"] == combat["movement_time_allowance"]
    # Сдвиг — по той же scan-одометрии, что у патча.
    assert checker["stuck_against"]["odom_frame"] == params["controller_server"]["ros__parameters"]["stuck_progress_frame"]
    # Список плагинов сервера не меняется: одно имя, другой тип.
    assert params["controller_server"]["ros__parameters"]["progress_checker_plugins"] == ["progress_checker"]


def test_dockerfile_builds_the_plugin_against_apt_nav2_and_checks_it():
    dockerfile = DOCKERFILE.read_text(encoding="utf-8")
    apt_layer = dockerfile[dockerfile.index("RUN apt-get update") : dockerfile.index("rm -rf /var/lib/apt/lists/*")]
    for package in ("build-essential", "cmake", "ros-${ROS_DISTRO}-ament-cmake"):
        assert package in apt_layer, package
    copy = dockerfile.index("COPY rob_box_nav2_plugins /tmp/rob-box-nav2-plugins/rob_box_nav2_plugins")
    assert dockerfile.index("ros-${ROS_DISTRO}-navigation2") < copy
    build = dockerfile[copy:]
    assert "-DCMAKE_INSTALL_PREFIX=/opt/ros/${ROS_DISTRO}" in build
    assert "cmake --install /tmp/rob-box-nav2-plugins/build" in build
    assert "ldd -r /opt/ros/${ROS_DISTRO}/lib/libstuck_against_progress_checker.so" in build
    assert "get_resources('nav2_core__pluginlib__plugin')" in build


def test_plugin_does_not_embed_python():
    # #5021: решение в C++ узла, без CPython в controller_server.
    for path in (HEADER, SOURCE, CMAKE):
        text = path.read_text(encoding="utf-8")
        assert "Python.h" not in text
        assert "python3" not in text.lower()

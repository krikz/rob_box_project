"""Exercise the production copy steps against stock and rebuilt Nav2 artifacts (#5226, #6302)."""

import os
import shutil
import subprocess
from pathlib import Path

import pytest

DOCKERFILE = Path(__file__).resolve().parents[3] / "docker/main/nav2/Dockerfile"

# What each package of the image replaces in /opt/ros/<distro>/lib.
ARTIFACTS = {
    "nav2_controller": ["nav2_controller/controller_server", "libcontroller_server_core.so"],
    "nav2_navfn_planner": ["libnav2_navfn_planner.so"],
    "nav2_behaviors": [
        "nav2_behaviors/behavior_server",
        "libbehavior_server_core.so",
        "libnav2_spin_behavior.so",
        "libnav2_wait_behavior.so",
        "libnav2_assisted_teleop_behavior.so",
        "libnav2_drive_on_heading_behavior.so",
        "libnav2_back_up_behavior.so",
    ],
    "nav2_costmap_2d": ["liblayers.so", "libnav2_costmap_2d_core.so", "libnav2_costmap_2d_client.so"],
    # Lyrical (#6302): nav2_util и lifecycle_manager не пересобираются — пульс bond в Nav2 1.5
    # задаётся параметром bond_heartbeat_period (#6353).
}
# NAV2_PATCH_SET (#6302): light rebuilds the two leaf packages and the costmap layer plugins, full all four.
REBUILT = {
    "light": {"nav2_controller", "nav2_navfn_planner", "nav2_costmap_2d"},
    "full": {"nav2_controller", "nav2_navfn_planner", "nav2_behaviors", "nav2_costmap_2d"},
}
# light builds nav2_costmap_2d for liblayers.so only (static layer bounds, #6302): its core and client stay apt.
STOCK_IN_LIGHT = {"libnav2_costmap_2d_core.so", "libnav2_costmap_2d_client.so"}


def _install_block() -> str:
    """Шаг подмены библиотек из Dockerfile: между метками ``: install-rebuilt-begin`` и ``…-end``."""
    text = DOCKERFILE.read_text(encoding="utf-8").replace("\\\n", " ")
    begin = text.index(": install-rebuilt-begin")
    end = text.index(": install-rebuilt-end", begin)
    block = text[begin + len(": install-rebuilt-begin") : end].strip()
    assert block.startswith("&&") and block.endswith("&&"), block[:80]
    block = block[2:-2].strip()
    return block.replace("/tmp/nav2-fix/install/", "colcon/").replace("/opt/ros/${ROS_DISTRO}/", "ros/")


def _shell() -> str:
    shell = shutil.which("sh")
    if not shell and os.name == "nt":
        # Git for Windows ships sh and cp even when only git.exe is on PATH.
        shell = str(Path(shutil.which("git")).resolve().parents[1] / "bin/sh.exe")
    return shell or "sh"


@pytest.mark.parametrize("patch_set", ["light", "full"])
def test_image_installs_rebuilt_nav2_servers_and_plugins(tmp_path: Path, patch_set: str):
    for package, paths in ARTIFACTS.items():
        for path in paths:
            stock = tmp_path / "ros/lib" / path
            stock.parent.mkdir(parents=True, exist_ok=True)
            stock.write_bytes(b"stock")
            if package not in REBUILT[patch_set]:
                continue  # colcon --packages-select did not build it: no install tree
            built = tmp_path / "build" / package / path
            installed = tmp_path / "colcon" / package / "lib" / path
            for file in (built, installed):
                file.parent.mkdir(parents=True, exist_ok=True)
            built.write_bytes(path.encode())
            if os.name == "nt":
                shutil.copyfile(built, installed)
            else:
                installed.symlink_to(built)  # colcon --symlink-install

    env = dict(os.environ, NAV2_PATCH_SET=patch_set)
    subprocess.run([_shell(), "-ec", _install_block()], cwd=tmp_path, check=True, env=env)

    shutil.rmtree(tmp_path / "build")
    wrong = []
    for package, paths in ARTIFACTS.items():
        for path in paths:
            expected_rebuilt = package in REBUILT[patch_set] and not (
                patch_set == "light" and path in STOCK_IN_LIGHT
            )
            target = tmp_path / "ros/lib" / path
            content = target.read_bytes() if target.is_file() else None
            expected = path.encode() if expected_rebuilt else b"stock"
            if content != expected:
                wrong.append(f"{path}: {content!r}, expected {expected!r}")
    assert not wrong, f"{patch_set}: missing, stale or replaced artifacts after removing the Nav2 build tree: {wrong}"


def test_light_is_the_default_and_an_unknown_set_fails_the_build():
    text = DOCKERFILE.read_text(encoding="utf-8")
    assert "ARG NAV2_PATCH_SET=light\n" in text
    assert 'echo "FAIL: NAV2_PATCH_SET=${NAV2_PATCH_SET}, expected light or full (#6302)"' in text
    # Проверка набора — до скачивания исходников.
    assert text.index("expected light or full") < text.index('curl -fsSL -o /tmp/nav2-fix/navigation2.tar.gz')

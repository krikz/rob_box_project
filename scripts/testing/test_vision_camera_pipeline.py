#!/usr/bin/env python3
"""Validate Vision Pi camera pipeline configuration."""

from pathlib import Path

import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[2]
VISION_COMPOSE = PROJECT_ROOT / "docker/vision/docker-compose.yaml"
OAK_D_CONFIG = PROJECT_ROOT / "docker/vision/config/oak-d/oak_d_config.yaml"


def main() -> int:
    compose = yaml.safe_load(VISION_COMPOSE.read_text())
    services = compose.get("services", {})
    assert "rtabmap-sync" not in services, "Legacy rtabmap-sync service should be removed"

    config = yaml.safe_load(OAK_D_CONFIG.read_text(encoding="utf-8"))
    ros_params = config["/camera/camera"]["ros__parameters"]
    color_params = ros_params["color"]
    depth_params = ros_params["depth"]

    # depthai_ros_driver 3.x (Lyrical, #6302): секции v3 — driver/pipeline_gen, ISP-параметров v2 нет;
    # размер цвета задаёт сам i_width × i_height. У глубины i_width × i_height — размер ОБРАБОТКИ стерео (им v3
    # просит кадры моно-камер): у OAK-D-LITE моно OV7251 — только 640×480. Выровненная к RGB глубина выходит
    # размером цвета (camera_info глубины 1280×720 на роботе, 20.12.2026 12:03Z).
    assert "camera" not in ros_params, "секция camera: — это v2; на v3 — driver: и pipeline_gen:"
    assert ros_params["driver"]["i_rs_compat"] is True
    assert ros_params["pipeline_gen"]["i_pipeline_type"] == "RGBD"
    assert depth_params["i_width"] == 640
    assert depth_params["i_height"] == 480
    assert depth_params["i_aligned"] is True
    assert depth_params["i_board_socket_id"] == 0
    assert color_params["i_width"] == 1280
    assert color_params["i_height"] == 720
    assert not {"i_resolution", "i_output_isp", "i_isp_num", "i_isp_den"} & set(color_params)
    # #5729: фокус зафиксирован — автофокус в темноте перенастраивается раз в ~105 с и ломает позу метки.
    assert color_params["r_set_man_focus"] is True
    assert 0 <= color_params["r_focus"] <= 255

    print("Vision camera pipeline configuration is valid.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
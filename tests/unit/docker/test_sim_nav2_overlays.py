"""Оверлеи сима для сравнения контроллеров и планировщиков (шаг 6) читаются Nav2 1.5.4 целиком (#6302).

Оверлеи ``src/rob_box_sim/config/nav2/controller_rpp.yaml``, ``controller_mppi.yaml`` и ``planner_smac.yaml`` были
написаны под Nav2 1.1. На 1.5.4 часть ключей плагины не объявляют — значение молча не действует, а MPPI с прежней
записью модели движения (``motion_model: DiffDrive``) не конфигурировался вовсе. Здесь — списки параметров, которые
плагины 1.5.4 объявляют на самом деле: замер ``configure`` + ``ros2 param list`` сервера с боевым ``nav2_params.yaml``
и оверлеем (ros-lyrical-nav2-* 1.5.4-1resolute.20261216, образ сима; способ — скрипт аудита Штурмана
``nav2_param_audit.sh``). Каждый ключ оверлея обязан быть в списке; новая версия Nav2 — повторить замер и обновить
списки (у MPPI список зависит от набора критиков: новый критик — новый замер).

Лимиты — как у DWB робота: сравниваем поведение, а не скорость (Штурман, C3, доска KEK 20.12.2026).
"""

from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SIM_NAV2 = ROOT / "src" / "rob_box_sim" / "config" / "nav2"
ROBOT_NAV2 = ROOT / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

#: RegulatedPurePursuitController 1.5.4, ``FollowPath.*``. ``desired_linear_vel`` 1.5.4 тоже объявляет, но как устаревший
#: (предупреждение «Use max_linear_vel instead») — в оверлей его не пускаем.
RPP_DECLARED = frozenset((
    "allow_obstacle_checking_beyond_goal", "allow_reversing", "approach_velocity_scaling_dist",
    "cancel_deceleration", "cost_scaling_dist", "cost_scaling_gain", "curvature_lookahead_dist",
    "inflation_cost_scaling_factor", "interpolate_curvature_after_goal", "lookahead_dist", "lookahead_time",
    "max_allowed_time_to_collision_up_to_carrot", "max_angular_accel", "max_angular_decel", "max_angular_vel",
    "max_linear_accel", "max_linear_decel", "max_linear_vel", "max_lookahead_dist", "min_angular_vel",
    "min_approach_linear_velocity", "min_distance_to_obstacle", "min_linear_vel", "min_lookahead_dist", "plugin",
    "regulated_linear_scaling_min_radius", "regulated_linear_scaling_min_speed", "rotate_to_heading_angular_vel",
    "rotate_to_heading_min_angle", "use_cancel_deceleration", "use_collision_detection",
    "use_cost_regulated_linear_velocity_scaling", "use_dynamic_window", "use_fixed_curvature_lookahead",
    "use_regulated_linear_velocity_scaling", "use_rotate_to_heading", "use_velocity_scaled_lookahead_dist",
))

#: MPPIController 1.5.4 с набором критиков оверлея, ``FollowPath.*``.
MPPI_DECLARED = frozenset((
    "ConstraintCritic.cost_power", "ConstraintCritic.cost_weight", "ConstraintCritic.enabled",
    "CostCritic.collision_cost", "CostCritic.consider_footprint", "CostCritic.cost_power", "CostCritic.cost_weight",
    "CostCritic.critical_cost", "CostCritic.enabled", "CostCritic.inflation_layer_name",
    "CostCritic.near_collision_cost", "CostCritic.near_goal_distance", "CostCritic.num_threads",
    "CostCritic.trajectory_point_step", "GoalAngleCritic.cost_power", "GoalAngleCritic.cost_weight",
    "GoalAngleCritic.enabled", "GoalAngleCritic.symmetric_yaw_tolerance", "GoalAngleCritic.threshold_to_consider",
    "GoalCritic.cost_power", "GoalCritic.cost_weight", "GoalCritic.enabled", "GoalCritic.threshold_to_consider",
    "PathAlignCritic.cost_power", "PathAlignCritic.cost_weight", "PathAlignCritic.enabled",
    "PathAlignCritic.max_path_occupancy_ratio", "PathAlignCritic.offset_from_furthest",
    "PathAlignCritic.threshold_to_consider", "PathAlignCritic.trajectory_point_step",
    "PathAlignCritic.use_path_orientations", "PathAngleCritic.cost_power", "PathAngleCritic.cost_weight",
    "PathAngleCritic.enabled", "PathAngleCritic.max_angle_to_furthest", "PathAngleCritic.mode",
    "PathAngleCritic.offset_from_furthest", "PathAngleCritic.threshold_to_consider", "PathFollowCritic.cost_power",
    "PathFollowCritic.cost_weight", "PathFollowCritic.enabled", "PathFollowCritic.offset_from_furthest",
    "PathFollowCritic.threshold_to_consider", "PreferForwardCritic.cost_power", "PreferForwardCritic.cost_weight",
    "PreferForwardCritic.enabled", "PreferForwardCritic.threshold_to_consider",
    "TrajectoryValidator.collision_lookahead_time", "TrajectoryValidator.consider_footprint",
    "TrajectoryValidator.plugin", "TrajectoryVisualizer.time_step", "TrajectoryVisualizer.trajectory_step", "ax_max",
    "ax_min", "ay_max", "ay_min", "az_max", "batch_size", "clamp_raw_controls", "critic_index_to_visualize",
    "critics", "diff_drive.plugin", "gamma", "iteration_count", "model_delay_vx", "model_delay_vy", "model_delay_wz",
    "model_dt", "motion_model", "open_loop", "plugin", "publish_optimal_trajectory", "regenerate_noises",
    "retry_attempt_limit", "sgf_order", "temperature", "time_steps", "visualize", "vx_max", "vx_min", "vx_std",
    "vy_max", "vy_std", "wz_max", "wz_std",
))

#: SmacPlanner2D 1.5.4, ``GridBased.*``.
SMAC_DECLARED = frozenset((
    "allow_unknown", "cost_travel_multiplier", "downsample_costmap", "downsampling_factor", "max_iterations",
    "max_on_approach_iterations", "max_planning_time", "plugin", "smoother.do_refinement", "smoother.max_iterations",
    "smoother.refinement_num", "smoother.tolerance", "smoother.w_data", "smoother.w_smooth",
    "terminal_checking_interval", "tolerance", "use_final_approach_orientation",
))


def _flat(prefix: str, node, out: list) -> list:
    if isinstance(node, dict):
        for key, value in node.items():
            _flat(f"{prefix}.{key}" if prefix else key, value, out)
    else:
        out.append(prefix)
    return out


def _section(name: str, server: str, plugin: str) -> dict:
    doc = yaml.safe_load((SIM_NAV2 / name).read_text(encoding="utf-8"))
    return doc.get(server, {}).get("ros__parameters", {}).get(plugin, {})


@pytest.mark.parametrize(
    "name, server, plugin, declared",
    [
        ("controller_rpp.yaml", "controller_server", "FollowPath", RPP_DECLARED),
        ("controller_mppi.yaml", "controller_server", "FollowPath", MPPI_DECLARED),
        ("planner_smac.yaml", "planner_server", "GridBased", SMAC_DECLARED),
    ],
)
def test_every_overlay_key_is_declared_by_the_nav2_1_5_plugin(name, server, plugin, declared) -> None:
    keys = _flat("", _section(name, server, plugin), [])
    dead = sorted(set(keys) - declared)
    assert not dead, f"{name}: плагин Nav2 1.5.4 этих ключей не объявляет — значения молча не действуют: {dead}"


def test_footprint_overlays_set_only_mppi_keys_that_exist() -> None:
    # Оверлей габарита идёт после контроллера (NAV2_PARAMS_OVERLAYS) и включает проверку по прямоугольнику у MPPI.
    for name in ("footprint_urdf.yaml", "footprint_radius.yaml"):
        keys = _flat("", _section(name, "controller_server", "FollowPath"), [])
        assert set(keys) <= MPPI_DECLARED, (name, keys)


def test_mppi_motion_model_names_a_plugin_block() -> None:
    mppi = _section("controller_mppi.yaml", "controller_server", "FollowPath")
    model = mppi["motion_model"]
    assert mppi[model]["plugin"] == "mppi::DiffDriveMotionModel"
    # Критики из списка — с параметрами из замера (без замера новый критик не добавлять).
    measured = {key.split(".")[0] for key in MPPI_DECLARED if key.endswith(".enabled")}
    assert set(mppi["critics"]) <= measured, set(mppi["critics"]) - measured
    assert "ObstaclesCritic" not in mppi and "forward_preference" not in mppi.get("PathAngleCritic", {})


def test_mppi_model_step_equals_the_controller_period() -> None:
    # Nav2 1.5: период controller_server больше model_dt — ControllerException на configure.
    robot = yaml.safe_load(ROBOT_NAV2.read_text(encoding="utf-8"))
    frequency = robot["controller_server"]["ros__parameters"]["controller_frequency"]
    mppi = _section("controller_mppi.yaml", "controller_server", "FollowPath")
    assert abs(mppi["model_dt"] - 1.0 / frequency) < 1e-9


def test_limits_match_the_robot_dwb() -> None:
    robot = yaml.safe_load(ROBOT_NAV2.read_text(encoding="utf-8"))
    dwb = robot["controller_server"]["ros__parameters"]["FollowPath"]
    rpp = _section("controller_rpp.yaml", "controller_server", "FollowPath")
    mppi = _section("controller_mppi.yaml", "controller_server", "FollowPath")
    assert (rpp["max_linear_vel"], rpp["min_linear_vel"]) == (dwb["max_vel_x"], dwb["min_vel_x"])
    assert (rpp["max_angular_vel"], rpp["min_angular_vel"]) == (dwb["max_vel_theta"], -dwb["max_vel_theta"])
    assert (rpp["max_linear_accel"], rpp["max_linear_decel"]) == (dwb["acc_lim_x"], dwb["decel_lim_x"])
    assert (rpp["max_angular_accel"], rpp["max_angular_decel"]) == (dwb["acc_lim_theta"], dwb["decel_lim_theta"])
    assert rpp["rotate_to_heading_angular_vel"] <= dwb["max_vel_theta"]
    assert (mppi["vx_max"], mppi["vx_min"], mppi["wz_max"]) == (dwb["max_vel_x"], dwb["min_vel_x"], dwb["max_vel_theta"])
    assert (mppi["ax_max"], mppi["ax_min"], mppi["az_max"]) == (dwb["acc_lim_x"], dwb["decel_lim_x"], dwb["acc_lim_theta"])

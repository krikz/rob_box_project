"""Библиотеки узлов BT, которые bt_navigator Nav2 1.5.4 (Lyrical) грузит сам (#6302).

Список — ``nav2_behavior_tree/plugins_list.hpp`` пакета ros-lyrical-nav2-behavior-tree 1.5.4-1resolute.20261216.
В ``plugin_lib_names`` (docker/main/config/nav2/nav2_params.yaml) остаются только свои библиотеки: повтор
библиотеки Nav2 роняет bt_navigator («ID [ComputePathToPose] already registered»).
"""

from __future__ import annotations

NAV2_DEFAULT_BT_PLUGINS = frozenset(
    {
        "check_pose_occupancy_action_bt_node",
        "check_stop_status_action_bt_node",
        "nav2_append_goal_pose_to_goals_action_bt_node",
        "nav2_are_error_codes_active_condition_bt_node",
        "nav2_are_poses_near_condition_bt_node",
        "nav2_assisted_teleop_action_bt_node",
        "nav2_assisted_teleop_cancel_bt_node",
        "nav2_back_up_action_bt_node",
        "nav2_back_up_cancel_bt_node",
        "nav2_clear_costmap_service_bt_node",
        "nav2_compute_and_track_route_bt_node",
        "nav2_compute_and_track_route_cancel_bt_node",
        "nav2_compute_path_through_poses_action_bt_node",
        "nav2_compute_path_to_pose_action_bt_node",
        "nav2_compute_route_bt_node",
        "nav2_concatenate_paths_action_bt_node",
        "nav2_controller_cancel_bt_node",
        "nav2_controller_selector_bt_node",
        "nav2_distance_controller_bt_node",
        "nav2_distance_traveled_condition_bt_node",
        "nav2_drive_on_heading_bt_node",
        "nav2_drive_on_heading_cancel_bt_node",
        "nav2_extract_route_nodes_as_goals_action_bt_node",
        "nav2_follow_path_action_bt_node",
        "nav2_get_current_pose_action_bt_node",
        "nav2_get_next_few_goals_action_bt_node",
        "nav2_get_pose_from_path_action_bt_node",
        "nav2_globally_updated_goal_condition_bt_node",
        "nav2_goal_checker_selector_bt_node",
        "nav2_goal_reached_condition_bt_node",
        "nav2_goal_updated_condition_bt_node",
        "nav2_goal_updated_controller_bt_node",
        "nav2_goal_updater_node_bt_node",
        "nav2_initial_pose_received_condition_bt_node",
        "nav2_is_battery_charging_condition_bt_node",
        "nav2_is_battery_low_condition_bt_node",
        "nav2_is_goal_nearby_condition_bt_node",
        "nav2_is_stuck_condition_bt_node",
        "nav2_is_within_path_tracking_bounds_condition_bt_node",
        "nav2_navigate_through_poses_action_bt_node",
        "nav2_navigate_to_pose_action_bt_node",
        "nav2_nonblocking_sequence_bt_node",
        "nav2_path_expiring_timer_condition_bt_node",
        "nav2_path_handler_selector_bt_node",
        "nav2_path_longer_on_approach_bt_node",
        "nav2_pause_resume_controller_bt_node",
        "nav2_persistent_sequence_bt_node",
        "nav2_pipeline_sequence_bt_node",
        "nav2_planner_selector_bt_node",
        "nav2_progress_checker_selector_bt_node",
        "nav2_rate_controller_bt_node",
        "nav2_recovery_node_bt_node",
        "nav2_reinitialize_global_localization_service_bt_node",
        "nav2_remove_in_collision_goals_action_bt_node",
        "nav2_remove_passed_goals_action_bt_node",
        "nav2_round_robin_node_bt_node",
        "nav2_single_trigger_bt_node",
        "nav2_smooth_path_action_bt_node",
        "nav2_smoother_selector_bt_node",
        "nav2_speed_controller_bt_node",
        "nav2_spin_action_bt_node",
        "nav2_spin_cancel_bt_node",
        "nav2_time_expired_condition_bt_node",
        "nav2_toggle_collision_monitor_service_bt_node",
        "nav2_transform_available_condition_bt_node",
        "nav2_truncate_path_action_bt_node",
        "nav2_truncate_path_local_action_bt_node",
        "nav2_wait_action_bt_node",
        "nav2_wait_cancel_bt_node",
        "nav2_would_a_controller_recovery_help_condition_bt_node",
        "nav2_would_a_planner_recovery_help_condition_bt_node",
        "nav2_would_a_route_recovery_help_condition_bt_node",
        "nav2_would_a_smoother_recovery_help_condition_bt_node",
        "opennav_follow_action_bt_node",
        "opennav_follow_cancel_bt_node",
        "validate_path_action_bt_node",
    }
)


def loaded_bt_plugins(bt_navigator_params: dict) -> frozenset:
    """Что bt_navigator загрузит: библиотеки Nav2 по умолчанию и свои из ``plugin_lib_names``."""
    own = set(bt_navigator_params.get("plugin_lib_names") or [])
    duplicated = own & NAV2_DEFAULT_BT_PLUGINS
    assert not duplicated, f"plugin_lib_names повторяет библиотеки Nav2 (bt_navigator не встанет): {sorted(duplicated)}"
    return NAV2_DEFAULT_BT_PLUGINS | own

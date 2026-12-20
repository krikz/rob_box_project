// Copyright 2026 rob_box_project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ROB_BOX_NAV2_PLUGINS__STUCK_AGAINST_PROGRESS_CHECKER_HPP_
#define ROB_BOX_NAV2_PLUGINS__STUCK_AGAINST_PROGRESS_CHECKER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/progress_checker.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rob_box_nav2_plugins
{

// Body box in base_footprint (x forward), the obstacle gap and the windows. Defaults are the numbers of
// docker/main/nav2/controller_stuck_against.patch (#5003, #5512, #5551); every one is a plugin parameter.
struct StuckAgainstConfig
{
  double x_max{0.3064};
  double x_min{-0.3036};
  double y_max{0.3025};
  double y_min{-0.3025};
  // The guard corridor stop (proximity stop_m): obstacle cells within this gap of the body count.
  double block_gap{0.20};
  // A command above this, linear or angular, is a command; the guard's moving epsilon.
  double command_epsilon{0.03};
  // How long a command has to be held, and the window in which it was held.
  double command_hold{0.3};
  double window{2.0};
  // Progress inside the window: displacement or heading span (#5512: a turn in place is progress).
  double progress_radius{0.08};
  double progress_yaw{0.2};
  // #5551: a turn in place that cannot happen — no drive command for this long, the base at rest.
  double spin_window{5.0};
  // At rest: half the progress thresholds.
  double rest_radius{0.04};
  double rest_yaw{0.1};
  // One obstacle cell is not a wall: the guard's min_points.
  int spin_min_cells{2};
};

struct StuckSample
{
  double t{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool held{false};
};

// The window keeps the longer of the two windows.
void appendStuckSample(std::vector<StuckSample> & samples, const StuckSample & sample, double keep_s);

// True when, within the last window_s, the base neither moved radius_m nor spanned more than yaw_rad.
bool motionStationary(
  const std::vector<StuckSample> & samples, double window_s, double radius_m, double yaw_rad);

// A point in base_footprint outside the body box and within block_gap of its outline.
bool nearBody(const StuckAgainstConfig & config, double local_x, double local_y);

// Lethal or inscribed cells in the strip of block_gap beyond the body edge on the course (sign of vx).
bool courseBlocked(
  const StuckAgainstConfig & config, const nav2_costmap_2d::Costmap2D & costmap,
  double course_vx, double robot_x, double robot_y, double robot_yaw);

// At least spin_min_cells lethal cells next to the body on any side: a turn in place cannot happen.
bool spinBlocked(
  const StuckAgainstConfig & config, const nav2_costmap_2d::Costmap2D & costmap,
  double robot_x, double robot_y, double robot_yaw);

/**
 * @class rob_box_nav2_plugins::StuckAgainstProgressChecker
 * @brief Reports no progress when the base stands pressed against an obstacle (#5003, #5512, #5551).
 *
 * Only the fast obstacle conditions of controller_stuck_against.patch, as a plugin of the stock
 * nav2_core::ProgressChecker interface: no rebuild of nav2_controller. Combine it with the stock
 * SimpleProgressChecker in the stock nav2_controller::CompositeProgressChecker — the composite reports no
 * progress when any nested checker does, so the stock allowance stays as it is.
 *
 * check() gets only the pose, so the plugin reads the rest itself on the controller_server node: the
 * controller's own command (cmd_vel, remapped with the node), the local costmap copy (costmap_raw) and,
 * when odom_frame is set, the odometry of that frame (the patch's stuck_progress_frame).
 */
class StuckAgainstProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const nav2::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;
  void reset() override;

protected:
  void onCommand(double vx, double wz);
  void onOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);
  bool odomStationary(double now_s, double window_s, double radius_m, double yaw_rad);
  bool stuck(const geometry_msgs::msg::PoseStamped & pose, double now_s, bool & spin);
  void resetLocked();

  StuckAgainstConfig config_;
  std::string plugin_name_;
  std::string odom_frame_;
  std::string base_frame_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("stuck_against_progress_checker")};

  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  nav2::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  nav2::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_stamped_sub_;
  nav2::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  std::mutex mutex_;
  double last_vx_{0.0};
  double last_wz_{0.0};
  bool have_command_{false};
  std::vector<StuckSample> samples_;
  std::vector<StuckSample> odom_samples_;
  double command_since_{-1.0};
  double last_course_{0.0};
  double last_course_time_{-1.0};
};

}  // namespace rob_box_nav2_plugins

#endif  // ROB_BOX_NAV2_PLUGINS__STUCK_AGAINST_PROGRESS_CHECKER_HPP_

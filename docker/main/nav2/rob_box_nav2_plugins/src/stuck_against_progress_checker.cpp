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

#include "rob_box_nav2_plugins/stuck_against_progress_checker.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_ros_common/validate_messages.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rob_box_nav2_plugins
{

namespace
{
constexpr double kTwoPi = 6.283185307179586;
constexpr char kStuckText[] = "Failed to make progress: stuck against obstacle";
constexpr char kSpinText[] = "Failed to make progress: stuck against obstacle, turn in place";
}  // namespace

void appendStuckSample(std::vector<StuckSample> & samples, const StuckSample & sample, double keep_s)
{
  samples.push_back(sample);
  const double cutoff = sample.t - keep_s;
  size_t anchor = 0;
  while (anchor + 1 < samples.size() && samples[anchor + 1].t <= cutoff) {
    ++anchor;
  }
  samples.erase(samples.begin(), samples.begin() + anchor);
}

bool motionStationary(
  const std::vector<StuckSample> & samples, double window_s, double radius_m, double yaw_rad)
{
  if (samples.empty() || samples.front().t > samples.back().t - window_s) {
    return false;
  }
  // The window starts at the last sample at or before its boundary.
  const double cutoff = samples.back().t - window_s;
  size_t anchor = 0;
  while (anchor + 1 < samples.size() && samples[anchor + 1].t <= cutoff) {
    ++anchor;
  }
  // #5512: a body that turns in place is not stuck. The turn is judged by its span inside the window,
  // not by the heading at the window start (HIL 12.12: the nose was led one way, then the other).
  const auto & start = samples[anchor];
  double turn_low = 0.0;
  double turn_high = 0.0;
  for (size_t index = anchor; index < samples.size(); ++index) {
    const StuckSample & sample = samples[index];
    if (std::hypot(sample.x - start.x, sample.y - start.y) > radius_m) {
      return false;
    }
    const double turn = std::remainder(sample.yaw - start.yaw, kTwoPi);
    turn_low = std::min(turn_low, turn);
    turn_high = std::max(turn_high, turn);
    if (turn_high - turn_low > yaw_rad) {
      return false;
    }
  }
  return true;
}

bool nearBody(const StuckAgainstConfig & config, double local_x, double local_y)
{
  // Points inside the body do not count, as scan points inside it do not for the guard.
  const double nearest_x = std::clamp(local_x, config.x_min, config.x_max);
  const double nearest_y = std::clamp(local_y, config.y_min, config.y_max);
  const double gap = std::hypot(local_x - nearest_x, local_y - nearest_y);
  return gap > 0.0 && gap <= config.block_gap;
}

bool courseBlocked(
  const StuckAgainstConfig & config, const nav2_costmap_2d::Costmap2D & costmap,
  double course_vx, double robot_x, double robot_y, double robot_yaw)
{
  // The strip beyond the body edge on the course, out to the guard corridor stop. Only lethal or inscribed
  // counts: inflation alone is not a wall. The costmap lives in odom, so a cell is on the course only after
  // its centre is turned back into the body frame (#5003, Gate 2 21.11). A zero course has no direction.
  if (std::abs(course_vx) <= config.command_epsilon) {
    return false;
  }
  const double resolution = costmap.getResolution();
  if (resolution <= 0.0) {
    return false;
  }
  const bool forward = course_vx > 0.0;
  const double edge = forward ? config.x_max : config.x_min;
  const double reach = forward ? edge + config.block_gap : edge - config.block_gap;
  const double cos_yaw = std::cos(robot_yaw);
  const double sin_yaw = std::sin(robot_yaw);
  const double step = resolution / 2.0;
  for (double bx = std::min(edge, reach); bx <= std::max(edge, reach) + 1e-9; bx += step) {
    for (double by = config.y_min; by <= config.y_max + 1e-9; by += step) {
      const double wx = robot_x + bx * cos_yaw - by * sin_yaw;
      const double wy = robot_y + bx * sin_yaw + by * cos_yaw;
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!costmap.worldToMap(wx, wy, mx, my)) {
        continue;
      }
      double cx = 0.0;
      double cy = 0.0;
      costmap.mapToWorld(mx, my, cx, cy);
      const double dx = cx - robot_x;
      const double dy = cy - robot_y;
      const double local_x = dx * cos_yaw + dy * sin_yaw;
      const double local_y = -dx * sin_yaw + dy * cos_yaw;
      if ((forward && local_x <= edge) || (!forward && local_x >= edge)) {
        continue;
      }
      if (std::abs(local_x - edge) > config.block_gap) {
        continue;
      }
      if (local_y < config.y_min || local_y > config.y_max) {
        continue;
      }
      if (costmap.getCost(mx, my) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        return true;
      }
    }
  }
  return false;
}

bool spinBlocked(
  const StuckAgainstConfig & config, const nav2_costmap_2d::Costmap2D & costmap,
  double robot_x, double robot_y, double robot_yaw)
{
  // #5551: a turn in place has no course; the corners sweep a circle, so an obstacle on any side is in the
  // way. Only LETHAL counts, a cell the lidar beam hit: inscribed inflation is always next to a corridor wall.
  const double resolution = costmap.getResolution();
  if (resolution <= 0.0) {
    return false;
  }
  const double origin_x = costmap.getOriginX();
  const double origin_y = costmap.getOriginY();
  const int size_x = static_cast<int>(costmap.getSizeInCellsX());
  const int size_y = static_cast<int>(costmap.getSizeInCellsY());
  const double half_length = std::max(-config.x_min, config.x_max);
  const double half_width = std::max(-config.y_min, config.y_max);
  const double reach = std::hypot(half_length, half_width) + config.block_gap;
  const int mx_low = std::max(0, static_cast<int>(std::floor((robot_x - reach - origin_x) / resolution)));
  const int mx_high = std::min(
    size_x - 1, static_cast<int>(std::floor((robot_x + reach - origin_x) / resolution)));
  const int my_low = std::max(0, static_cast<int>(std::floor((robot_y - reach - origin_y) / resolution)));
  const int my_high = std::min(
    size_y - 1, static_cast<int>(std::floor((robot_y + reach - origin_y) / resolution)));
  const double cos_yaw = std::cos(robot_yaw);
  const double sin_yaw = std::sin(robot_yaw);
  int cells = 0;
  for (int my = my_low; my <= my_high; ++my) {
    for (int mx = mx_low; mx <= mx_high; ++mx) {
      const unsigned char cost =
        costmap.getCost(static_cast<unsigned int>(mx), static_cast<unsigned int>(my));
      if (cost != nav2_costmap_2d::LETHAL_OBSTACLE) {
        continue;
      }
      const double dx = origin_x + (mx + 0.5) * resolution - robot_x;
      const double dy = origin_y + (my + 0.5) * resolution - robot_y;
      if (!nearBody(config, dx * cos_yaw + dy * sin_yaw, -dx * sin_yaw + dy * cos_yaw)) {
        continue;
      }
      if (++cells >= config.spin_min_cells) {
        return true;
      }
    }
  }
  return false;
}

void StuckAgainstProgressChecker::initialize(
  const nav2::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("StuckAgainstProgressChecker: the parent node is gone");
  }
  plugin_name_ = plugin_name;
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  const std::string prefix = plugin_name + ".";
  config_.x_max = node->declare_or_get_parameter(prefix + "x_max", config_.x_max);
  config_.x_min = node->declare_or_get_parameter(prefix + "x_min", config_.x_min);
  config_.y_max = node->declare_or_get_parameter(prefix + "y_max", config_.y_max);
  config_.y_min = node->declare_or_get_parameter(prefix + "y_min", config_.y_min);
  config_.block_gap = node->declare_or_get_parameter(prefix + "block_gap", config_.block_gap);
  config_.command_epsilon =
    node->declare_or_get_parameter(prefix + "command_epsilon", config_.command_epsilon);
  config_.command_hold = node->declare_or_get_parameter(prefix + "command_hold", config_.command_hold);
  config_.window = node->declare_or_get_parameter(prefix + "window", config_.window);
  config_.progress_radius =
    node->declare_or_get_parameter(prefix + "progress_radius", config_.progress_radius);
  config_.progress_yaw = node->declare_or_get_parameter(prefix + "progress_yaw", config_.progress_yaw);
  config_.spin_window = node->declare_or_get_parameter(prefix + "spin_window", config_.spin_window);
  config_.rest_radius = node->declare_or_get_parameter(prefix + "rest_radius", config_.rest_radius);
  config_.rest_yaw = node->declare_or_get_parameter(prefix + "rest_yaw", config_.rest_yaw);
  config_.spin_min_cells =
    node->declare_or_get_parameter(prefix + "spin_min_cells", config_.spin_min_cells);

  const std::string costmap_topic = node->declare_or_get_parameter(
    prefix + "costmap_topic", std::string("local_costmap/costmap_raw"));
  // The controller publishes on "cmd_vel"; a remap of the node (cmd_vel:=cmd_vel_nav) applies here too.
  const std::string command_topic =
    node->declare_or_get_parameter(prefix + "cmd_vel_topic", std::string("cmd_vel"));
  const std::string odom_topic =
    node->declare_or_get_parameter(prefix + "odom_topic", std::string("odom"));
  odom_frame_ = node->declare_or_get_parameter(prefix + "odom_frame", std::string(""));
  base_frame_ = node->declare_or_get_parameter(prefix + "base_frame", std::string("base_footprint"));
  // The same parameter and default as nav2_util::TwistPublisher, which the server creates after the plugins.
  const bool stamped = node->declare_or_get_parameter("enable_stamped_cmd_vel", true);

  // The template constructor: the WeakPtr one is declared in costmap_subscriber.hpp 1.5.4, but the library
  // of the image does not export it (undefined symbol at dlopen).
  costmap_sub_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, costmap_topic);
  if (stamped) {
    cmd_stamped_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      command_topic,
      [this](const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        onCommand(msg->twist.linear.x, msg->twist.angular.z);
      },
      rclcpp::SensorDataQoS());
  } else {
    cmd_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      command_topic,
      [this](const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        onCommand(msg->linear.x, msg->angular.z);
      },
      rclcpp::SensorDataQoS());
  }
  if (!odom_frame_.empty()) {
    odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic,
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdometry(msg);},
      rclcpp::SensorDataQoS());
  }
  const std::string displacement =
    odom_frame_.empty() ? std::string("the controller pose") : odom_topic + " in " + odom_frame_;
  RCLCPP_INFO(
    logger_, "%s: stuck against obstacle — costmap %s, command %s (%s), displacement from %s",
    plugin_name_.c_str(), costmap_topic.c_str(), command_topic.c_str(),
    stamped ? "TwistStamped" : "Twist", displacement.c_str());
}

void StuckAgainstProgressChecker::onCommand(double vx, double wz)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_vx_ = vx;
  last_wz_ = wz;
  have_command_ = true;
}

void StuckAgainstProgressChecker::onOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  // RTAB-Map may still broadcast its guess while tracking is lost: a bad message clears the window.
  std::lock_guard<std::mutex> lock(mutex_);
  const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
  const double age = clock_->now().seconds() - stamp;
  const auto & cov = msg->pose.covariance;
  if (msg->header.frame_id != odom_frame_ || msg->child_frame_id != base_frame_ ||
    !nav2::validateMsg(msg->header) || !nav2::validateMsg(msg->pose) ||
    stamp <= 0.0 || age < 0.0 || age > config_.command_hold ||
    cov[0] < 0.0 || cov[0] >= 9999.0 || cov[7] < 0.0 || cov[7] >= 9999.0)
  {
    odom_samples_.clear();
    return;
  }
  if (!odom_samples_.empty()) {
    const double dt = stamp - odom_samples_.back().t;
    if (dt == 0.0) {
      return;
    }
    if (dt < 0.0 || dt > config_.command_hold) {
      odom_samples_.clear();
    }
  }
  const auto & position = msg->pose.pose.position;
  appendStuckSample(
    odom_samples_,
    {stamp, position.x, position.y, tf2::getYaw(msg->pose.pose.orientation), false},
    std::max(config_.window, config_.spin_window));
}

bool StuckAgainstProgressChecker::odomStationary(
  double now_s, double window_s, double radius_m, double yaw_rad)
{
  if (odom_samples_.empty()) {
    return false;
  }
  const double age = now_s - odom_samples_.back().t;
  return age >= 0.0 && age <= config_.command_hold &&
         motionStationary(odom_samples_, window_s, radius_m, yaw_rad);
}

bool StuckAgainstProgressChecker::stuck(
  const geometry_msgs::msg::PoseStamped & pose, double now_s, bool & spin)
{
  spin = false;
  if (!have_command_) {
    return false;
  }
  // A gap longer than the command hold cannot establish a continuous observation.
  if (!samples_.empty()) {
    const double dt = now_s - samples_.back().t;
    if (dt == 0.0) {
      return false;
    }
    if (dt < 0.0 || dt > config_.command_hold) {
      resetLocked();
    }
  }
  const double eps = config_.command_epsilon;
  const bool commanded = std::abs(last_vx_) > eps || std::abs(last_wz_) > eps;
  if (commanded) {
    if (command_since_ < 0.0) {
      command_since_ = now_s;
    }
  } else {
    command_since_ = -1.0;
  }
  const bool held = commanded && command_since_ >= 0.0 && now_s - command_since_ >= config_.command_hold;
  const double x = pose.pose.position.x;
  const double y = pose.pose.position.y;
  const double yaw = tf2::getYaw(pose.pose.orientation);
  appendStuckSample(samples_, {now_s, x, y, yaw, held}, std::max(config_.window, config_.spin_window));
  if (std::abs(last_vx_) > eps) {
    last_course_ = last_vx_;
    last_course_time_ = now_s;
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap;
  try {
    costmap = costmap_sub_->getCostmap();
  } catch (const std::exception &) {
    return false;  // No costmap copy yet: no wall to be stuck against.
  }
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));

  // #5003/#5512: a drive command held in the window, no progress, the course strip blocked.
  const double cutoff = now_s - config_.window;
  if (samples_.front().t <= cutoff && last_course_time_ >= cutoff) {
    const bool any_held = std::any_of(
      samples_.begin(), samples_.end(), [cutoff](const StuckSample & sample) {
        return sample.held && sample.t >= cutoff;
      });
    const bool stationary = any_held && (odom_frame_.empty() ?
      motionStationary(samples_, config_.window, config_.progress_radius, config_.progress_yaw) :
      odomStationary(now_s, config_.window, config_.progress_radius, config_.progress_yaw));
    if (stationary && courseBlocked(config_, *costmap, last_course_, x, y, yaw)) {
      return true;
    }
  }
  // #5551: no drive command for the spin window, the base at rest, obstacle cells next to the body. Inside the
  // goal window DWB gives only the smallest turn samples or nothing (under the command epsilon), so the check
  // above stays silent and FollowPath would stand until the stock allowance.
  const double spin_cutoff = now_s - config_.spin_window;
  if (samples_.front().t > spin_cutoff || last_course_time_ >= spin_cutoff) {
    return false;
  }
  const bool at_rest = odom_frame_.empty() ?
    motionStationary(samples_, config_.spin_window, config_.rest_radius, config_.rest_yaw) :
    odomStationary(now_s, config_.spin_window, config_.rest_radius, config_.rest_yaw);
  if (!at_rest || !spinBlocked(config_, *costmap, x, y, yaw)) {
    return false;
  }
  spin = true;
  return true;
}

bool StuckAgainstProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  std::lock_guard<std::mutex> lock(mutex_);
  bool spin = false;
  if (!stuck(current_pose, clock_->now().seconds(), spin)) {
    return true;
  }
  // The same text as controller_stuck_against.patch: logs and scripts/hil/nav2_patch_signatures.py read it.
  RCLCPP_ERROR(logger_, "%s", spin ? kSpinText : kStuckText);
  return false;
}

void StuckAgainstProgressChecker::resetLocked()
{
  samples_.clear();
  odom_samples_.clear();
  command_since_ = -1.0;
  last_course_ = 0.0;
  last_course_time_ = -1.0;
}

void StuckAgainstProgressChecker::reset()
{
  // A new FollowPath goal: the command of the previous one does not count.
  std::lock_guard<std::mutex> lock(mutex_);
  have_command_ = false;
  resetLocked();
}

}  // namespace rob_box_nav2_plugins

PLUGINLIB_EXPORT_CLASS(rob_box_nav2_plugins::StuckAgainstProgressChecker, nav2_core::ProgressChecker)

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// Only ROS transport, clock and the costmap are adapted. The observation callback,
// command window and source selection below come from the patched ControllerServer.
struct Stamp { int sec; unsigned nanosec; };
struct Header { std::string frame_id; Stamp stamp; };
struct Point { double x{}, y{}, z{}; };
struct Quaternion { double x{}, y{}, z{}, w{1}; };
struct Pose { Point position; Quaternion orientation; };
struct CovariantPose { Pose pose; std::array<double, 36> covariance{}; };
namespace nav_msgs::msg {
struct Odometry {
  using ConstSharedPtr = std::shared_ptr<const Odometry>;
  Header header;
  std::string child_frame_id;
  CovariantPose pose;
};
}
namespace geometry_msgs::msg { struct PoseStamped { Pose pose; }; }
namespace tf2 {
// Planar yaw of the message quaternion, as tf2::getYaw gives it for a yaw-only rotation.
double getYaw(const Quaternion & q) {
  return std::atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z));
}
}
namespace nav2 {
// Nav2 1.5 (#6302): validateMsg lives in nav2_ros_common, namespace nav2.
// Inputs to this test have valid ROS message shapes. Tracking loss uses RTAB's covariance flag.
bool validateMsg(const Header &) { return true; }
bool validateMsg(const CovariantPose &) { return true; }
}
namespace nav2_costmap_2d {
// The local costmap as the turn-in-place scan reads it: 6 m, 0.05 m cells, origin at -3 m.
const unsigned char LETHAL_OBSTACLE = 254;
const unsigned char INSCRIBED_INFLATED_OBSTACLE = 253;
struct Costmap2D {
  using mutex_t = std::recursive_mutex;
  mutex_t mutex;
  unsigned size{120};
  std::vector<unsigned char> cells = std::vector<unsigned char>(120 * 120, 0);
  mutex_t * getMutex() { return &mutex; }
  double getResolution() const { return .05; }
  double getOriginX() const { return -3.; }
  double getOriginY() const { return -3.; }
  unsigned getSizeInCellsX() const { return size; }
  unsigned getSizeInCellsY() const { return size; }
  unsigned char getCost(unsigned mx, unsigned my) const { return cells[my * size + mx]; }
  void mark(double x, double y, unsigned char cost) {
    cells[unsigned(std::floor((y + 3.) / .05)) * size + unsigned(std::floor((x + 3.) / .05))] = cost;
  }
};
}
struct ControllerServer {
  struct StuckSample { double t, x, y, yaw; bool held; };
  struct Clock { double t; double seconds() const { return t; } };
  struct Costmap {
    nav2_costmap_2d::Costmap2D grid;
    std::string getBaseFrameID() const { return "base_footprint"; }
    nav2_costmap_2d::Costmap2D * getCostmap() { return &grid; }
  };
  struct Twist { Point linear, angular; };
  Costmap map;
  Costmap *costmap_ros_{&map};
  std::string stuck_progress_frame_{"icp_odom"};
  std::mutex stuck_odom_mutex_;
  std::vector<StuckSample> stuck_samples_, stuck_odom_samples_;
  double time{}, stuck_cmd_since_{-1}, stuck_last_course_{}, stuck_last_course_time_{-1};
  Twist last_cmd_vel_;
  bool have_last_cmd_{true};
  Clock now() const { return {time}; }
  bool stuckAgainstCourseBlocked(double vx, double x, double y, double) const {
    // Wall in wheel odom. The ICP frame has a different origin.
    return vx > 0.03 && x < 1. && y == 0.;
  }
  #include "motion_declarations.inc"
  void stuckAgainstReset();
  // #5551: the scan of obstacle cells next to the body is the patched one, over the costmap above.
  bool stuckAgainstSpinBlocked(double robot_x, double robot_y, double robot_yaw) const;
  bool stuckAgainstObstacle(const geometry_msgs::msg::PoseStamped &);
};
#include "motion_methods.inc"

int main() {
  for (double icp_distance : {0., .184913}) {
    ControllerServer controller;
    controller.last_cmd_vel_.linear.x = .123;
    for (int tick = 0; tick <= 82; ++tick) {
      const int millis = 300000 + tick * 50;
      controller.time = millis / 1000.;
      if (tick % 2 == 0) {
        auto odom = std::make_shared<nav_msgs::msg::Odometry>();
        odom->header = {"icp_odom", {millis / 1000, unsigned(millis % 1000) * 1000000}};
        odom->child_frame_id = "base_footprint";
        odom->pose.pose.position.x = 9. + icp_distance * tick / 40.;
        if (tick == 42) {
          odom->pose.covariance[0] = 9999.;
          controller.stuckAgainstOdom(odom);
          odom->pose.covariance[0] = 0.;
        }
        controller.stuckAgainstOdom(odom);
      }
      geometry_msgs::msg::PoseStamped wheel;
      wheel.pose.position.x = .031809 * tick / 40.;
      const bool stuck = controller.stuckAgainstObstacle(wheel);
      const bool full_window = tick == 40 || tick == 41 || tick == 82;
      assert(stuck == (icp_distance == 0. && full_window));
    }
  }
  // #5512: the centre stands still and the body turns in place. A turn is motion: 0.6 rad/s
  // (the final approach, DWB RotateToGoal) is never stuck; a swing of +-0.08 rad still is, and
  // a turn there and back (+-0.15 rad, the heading returns to where it was) is a turn.
  for (double turn_rad_s : {.6, -.6, .17, 0.}) {
    for (double swing_rad : {0., .08, .15}) {
      if (turn_rad_s != 0. && swing_rad != 0.) {
        continue;
      }
      ControllerServer controller;
      controller.last_cmd_vel_.linear.x = .123;
      bool ever_stuck = false;
      for (int tick = 0; tick <= 82; ++tick) {
        const int millis = 300000 + tick * 50;
        const double seconds = tick * .05;
        controller.time = millis / 1000.;
        const double yaw = turn_rad_s * seconds + swing_rad * std::sin(3.141592653589793 * seconds);
        if (tick % 2 == 0) {
          auto odom = std::make_shared<nav_msgs::msg::Odometry>();
          odom->header = {"icp_odom", {millis / 1000, unsigned(millis % 1000) * 1000000}};
          odom->child_frame_id = "base_footprint";
          odom->pose.pose.position.x = 9.;
          odom->pose.pose.orientation.z = std::sin(yaw / 2.);
          odom->pose.pose.orientation.w = std::cos(yaw / 2.);
          controller.stuckAgainstOdom(odom);
        }
        geometry_msgs::msg::PoseStamped wheel;
        ever_stuck = controller.stuckAgainstObstacle(wheel) || ever_stuck;
      }
      assert(ever_stuck == (turn_rad_s == 0. && swing_rad < .1));
    }
  }
  // #5551: a turn in place that cannot happen. DWB gives its smallest turn sample (0.015 rad/s,
  // under the command epsilon) and no drive command; the body stands next to a wall. The failure
  // comes when the long window is full, 5 s, and names itself. A body that creeps at 0.03 rad/s
  // (0.15 rad in the window) is turning; one that drifts 0.05 rad in the window is at rest.
  // No obstacle next to the body: no failure. A drive command inside the window hands the case
  // to the course check; a tracking loss starts the window again.
  const unsigned char lethal = nav2_costmap_2d::LETHAL_OBSTACLE;
  struct SpinCase { double creep_rad_s; bool wall; int drive_tick; int lost_tick; int first_stuck; };
  for (const SpinCase & spin : {
      SpinCase{0., true, -1, -1, 100}, SpinCase{.01, true, -1, -1, 100},
      SpinCase{.03, true, -1, -1, -1}, SpinCase{0., false, -1, -1, -1},
      SpinCase{0., true, 40, -1, 141}, SpinCase{0., true, -1, 30, 132}})
  {
    ControllerServer controller;
    if (spin.wall) {
      // Three cells of a wall 0.10 m ahead of the nose; the body stands at (0, 2) of the costmap frame.
      for (double y : {1.9, 2., 2.1}) {
        controller.map.grid.mark(.3064 + .10, y, lethal);
      }
    }
    int first_stuck = -1;
    for (int tick = 0; tick <= 180; ++tick) {
      const int millis = 300000 + tick * 50;
      controller.time = millis / 1000.;
      controller.last_cmd_vel_.linear.x = tick == spin.drive_tick ? .123 : 0.;
      controller.last_cmd_vel_.angular.z = .015;
      if (tick % 2 == 0) {
        const double yaw = spin.creep_rad_s * tick * .05;
        auto odom = std::make_shared<nav_msgs::msg::Odometry>();
        odom->header = {"icp_odom", {millis / 1000, unsigned(millis % 1000) * 1000000}};
        odom->child_frame_id = "base_footprint";
        odom->pose.pose.position.x = 9.;
        odom->pose.pose.orientation.z = std::sin(yaw / 2.);
        odom->pose.pose.orientation.w = std::cos(yaw / 2.);
        if (tick == spin.lost_tick) {
          odom->pose.covariance[0] = 9999.;
        }
        controller.stuckAgainstOdom(odom);
      }
      geometry_msgs::msg::PoseStamped wheel;
      // Away from the wall of the course mock: only the turn-in-place check can fail here.
      wheel.pose.position.y = 2.;
      const bool stuck = controller.stuckAgainstObstacle(wheel);
      assert(stuck == controller.stuck_spin_);
      if (stuck && first_stuck < 0) {
        first_stuck = tick;
      }
    }
    assert(first_stuck == spin.first_stuck);
  }
  // The costmap scan. The local costmap lives in odom: the body stands there at an angle, and a
  // wall on any side counts. One cell is not a wall, inscribed inflation is not an obstacle, cells
  // inside the body and beyond the guard corridor stop do not count, and off the map nothing is read.
  {
    const double x = 1.2, y = -.8, yaw = 62. * 3.141592653589793 / 180.;
    const auto at = [&](ControllerServer & controller, double bx, double by, unsigned char cost) {
        controller.map.grid.mark(
          x + bx * std::cos(yaw) - by * std::sin(yaw), y + bx * std::sin(yaw) + by * std::cos(yaw), cost);
      };
    ControllerServer nose_and_side;
    assert(!nose_and_side.stuckAgainstSpinBlocked(x, y, yaw));
    at(nose_and_side, .3064 + .10, 0., lethal);
    assert(!nose_and_side.stuckAgainstSpinBlocked(x, y, yaw));
    at(nose_and_side, -.10, .3025 + .12, lethal);
    assert(nose_and_side.stuckAgainstSpinBlocked(x, y, yaw));
    assert(!nose_and_side.stuckAgainstSpinBlocked(0., 0., 0.));
    assert(!nose_and_side.stuckAgainstSpinBlocked(10., 10., 0.));
    ControllerServer behind;
    at(behind, -.3036 - .12, -.10, lethal);
    at(behind, -.3036 - .12, .10, lethal);
    assert(behind.stuckAgainstSpinBlocked(x, y, yaw));
    ControllerServer inflated;
    for (double by : {-.10, 0., .10}) {
      at(inflated, .3064 + .10, by, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    }
    assert(!inflated.stuckAgainstSpinBlocked(x, y, yaw));
    ControllerServer inside_and_far;
    at(inside_and_far, .05, .05, lethal);
    at(inside_and_far, -.10, -.10, lethal);
    at(inside_and_far, .3064 + .30, 0., lethal);
    at(inside_and_far, 0., .3025 + .30, lethal);
    assert(!inside_and_far.stuckAgainstSpinBlocked(x, y, yaw));
    ControllerServer at_the_edge;
    at_the_edge.map.grid.mark(2.95, .10, lethal);
    at_the_edge.map.grid.mark(2.95, -.10, lethal);
    assert(at_the_edge.stuckAgainstSpinBlocked(2.95 - .3064 - .10, 0., 0.));
  }
  // The distance rule of the costmap scan: outside the body, within the guard corridor stop.
  assert(ControllerServer::stuckNearBody(.3064 + .10, 0.));
  assert(ControllerServer::stuckNearBody(0., -.3025 - .19));
  assert(ControllerServer::stuckNearBody(-.3036 - .05, .2));
  assert(ControllerServer::stuckNearBody(.3064 + .14, .3025 + .14));
  assert(!ControllerServer::stuckNearBody(.3064 + .15, .3025 + .15));
  assert(!ControllerServer::stuckNearBody(.3064 + .21, 0.));
  assert(!ControllerServer::stuckNearBody(.1, .1));
  assert(!ControllerServer::stuckNearBody(.3064, 0.));
}

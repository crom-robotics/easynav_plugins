// Copyright 2026 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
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

/// \file
/// \brief What the tests of the MPC controller share: a controller that shows its inside, an
/// owner of the robot limits, and the inputs of a cycle, left in the navigation state by the
/// nodes that write them.

#ifndef CONTROLLERS__EASYNAV_MPC_CONTROLLER__TESTS__MPC_FIXTURE_HPP_
#define CONTROLLERS__EASYNAV_MPC_CONTROLLER__TESTS__MPC_FIXTURE_HPP_

#include <cmath>
#include <cstdint>
#include <set>
#include <string>

#include "crom/crom.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/RobotLimits.hpp"
#include "easynav_mpc_controller/MPCController.hpp"
#include "easynav_system/GoalManager.hpp"

namespace mpc_test
{

class TestMpc : public easynav::MPCController
{
public:
  double xy_tolerance() const {return xy_goal_tolerance_;}
  double yaw_tolerance() const {return yaw_goal_tolerance_;}
  double min_height() const {return min_height_;}
  int horizon() const {return optimizer_.params().horizon_steps;}
  easynav::mpc::MotionModel model() const {return model_;}
  const easynav::RobotLimits & limits() const {return limits_;}
  double path_smoothing() const {return reference_.path_smoothing;}
  std::size_t obstacles() const {return obstacles_.size();}
  const crom::Out<crom::nav_msgs::msg::Path> & predicted() const {return *predicted_pub_;}
  const crom::Out<crom::nav_msgs::msg::Path> & reference() const {return *reference_pub_;}
  const crom::Out<crom::sensor_msgs::msg::PointCloud2> & obstacles_out() const
  {
    return *obstacles_pub_;
  }

  /// The navigation state it works on: its view of it is that of the controller node.
  void use(const easynav::NavState & state)
  {
    view_ = state.view("controller_node");
    reader_ = state.view("a_reader");
  }

  /// Its view of the navigation state.
  easynav::NavState & view() {return view_;}

  /// One update, in a real-time cycle of its component.
  void update()
  {
    easynav::testing::in_rt_cycles(
      get_component(), [&](crom::Cycle & cycle) {
        stamp_ = cycle.now();
        const auto commands = view_.changes("cmd_vel");
        view_.begin_cycle();
        internal_update_rt(cycle, view_);
        gave_ = view_.changes("cmd_vel") != commands;
      });
  }

  /// Whether the last update() left a command.
  bool gave() const {return gave_;}
  /// The command in the navigation state, as another node reads it now.
  crom::geometry_msgs::msg::TwistStamped last_command() const
  {
    reader_.begin_cycle();
    return reader_.get<crom::geometry_msgs::msg::TwistStamped>("cmd_vel");
  }

  /// The time of the cycle of the last update().
  crom::Time stamp() const {return stamp_;}

private:
  crom::Time stamp_;
  bool gave_ {false};
  easynav::NavState view_ {easynav::NavState().view("controller_node")};
  mutable easynav::NavState reader_ {view_.view("a_reader")};
};

/// The owner of the robot limits: what the controller node is for its plugins.
class LimitsOwner : public easynav::RobotLimitsProvider
{
public:
  easynav::RobotLimits get_robot_limits() const override {return limits;}
  bool is_robot_limit_configured(const std::string & field) const override
  {
    return configured.count(field) > 0;
  }
  void set_robot_limits(const easynav::RobotLimits & value) override {limits = value;}

  easynav::RobotLimits limits;
  std::set<std::string> configured;
};

/// What a planner gives: "path", left in the navigation state as the planner node.
class Plan
{
public:
  explicit Plan(const easynav::NavState & state)
  : nav_state_(state.view("planner_node")) {}

  void set(const crom::nav_msgs::msg::Path & path) {nav_state_.set("path", path);}

private:
  easynav::NavState nav_state_;
};

/// What a localizer gives: "robot_pose", left in the navigation state as the localizer node.
class Pose
{
public:
  explicit Pose(const easynav::NavState & state)
  : nav_state_(state.view("localizer_node")) {}

  void set(const crom::nav_msgs::msg::Odometry & pose) {nav_state_.set("robot_pose", pose);}

private:
  easynav::NavState nav_state_;
};

/// What the goal manager tells: "navigation_state", "navigation_paused" and
/// "goal_tolerance.*", left in the navigation state as the system node.
class Navigation
{
public:
  using State = easynav::GoalManager::State;

  explicit Navigation(const easynav::NavState & state)
  : nav_state_(state.view("system_node")) {}

  /// A mission (or none), with tolerances so loose they leave the MPC's own by default.
  void tell(State state, double position_tolerance = 100.0, double angle_tolerance = 100.0)
  {
    nav_state_.set("navigation_state", state);
    nav_state_.set("goal_tolerance.position", position_tolerance);
    nav_state_.set("goal_tolerance.height", 100.0);
    nav_state_.set("goal_tolerance.yaw", angle_tolerance);
  }

  /// Only whether there is a mission: no tolerance is told.
  void state(State state) {nav_state_.set("navigation_state", state);}

  void paused(bool paused) {nav_state_.set("navigation_paused", paused);}

  easynav::NavState & view() {return nav_state_;}

private:
  easynav::NavState nav_state_;
};

/// A path along x from the origin, a pose every 0.1 m.
inline crom::nav_msgs::msg::Path straight_path(double length)
{
  crom::nav_msgs::msg::Path path;
  path.header.frame_id = easynav::get_tf_info().map_frame;
  const int n = static_cast<int>(std::lround(length / 0.1));
  for (int i = 0; i <= n; ++i) {
    crom::geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = path.header.frame_id;
    pose.pose.position.x = 0.1 * i;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

/// The robot there, as its localizer knew at \p stamp.
inline crom::nav_msgs::msg::Odometry robot_at(
  double x, double y, double yaw, crom::Time stamp = crom::Time())
{
  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = easynav::get_tf_info().map_frame;
  odom.header.stamp = easynav::to_stamp(stamp);
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
  odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
  return odom;
}

inline crom::geometry_msgs::msg::Twist command(const TestMpc & mpc)
{
  return mpc.last_command().twist;
}

}  // namespace mpc_test

#endif  // CONTROLLERS__EASYNAV_MPC_CONTROLLER__TESTS__MPC_FIXTURE_HPP_

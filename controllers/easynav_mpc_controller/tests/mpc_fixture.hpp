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
/// owner of the robot limits, and the inputs of a cycle.

#ifndef CONTROLLERS__EASYNAV_MPC_CONTROLLER__TESTS__MPC_FIXTURE_HPP_
#define CONTROLLERS__EASYNAV_MPC_CONTROLLER__TESTS__MPC_FIXTURE_HPP_

#include <cmath>
#include <set>
#include <cstdint>
#include <string>

#include "crom/crom.hpp"
#include "crom/easynav_interfaces/msg/navigation_state.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_core/RobotLimits.hpp"
#include "easynav_mpc_controller/MPCController.hpp"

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

  /// One update, in a real-time cycle of its component.
  void update()
  {
    easynav::testing::in_rt_cycles(
      get_component(), [&](crom::Cycle & cycle) {
        stamp_ = cycle.now();
        given_ = internal_update_rt(cycle);
        if (given_) {last_given_ = given_;}
      });
  }

  /// Whether the last update() gave a command.
  bool gave() const {return given_.has_value();}
  /// The last command it gave, in this update() or an earlier one.
  const crom::geometry_msgs::msg::TwistStamped & last_command() const {return last_given_.value();}

  /// The time of the cycle of the last update().
  crom::Time stamp() const {return stamp_;}

private:
  crom::Time stamp_;
  std::optional<crom::geometry_msgs::msg::TwistStamped> given_;
  std::optional<crom::geometry_msgs::msg::TwistStamped> last_given_;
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

/// What a planner gives: a path on "/plan", told by a component of the test.
class Plan
{
public:
  Plan()
  : writer_("planner_node", "/", easynav::testing::Parameters().arguments()),
    out_(writer_.connect_out<crom::nav_msgs::msg::Path>("/plan",
      crom::Options::with_capacity(1 << 20)))
  {}

  void set(const crom::nav_msgs::msg::Path & path) {out_.set(path);}

private:
  crom::Component writer_;
  crom::Out<crom::nav_msgs::msg::Path> out_;
};

/// What a localizer gives: the robot's pose on "/odometry/filtered", by a component of the test.
class Pose
{
public:
  Pose()
  : writer_("localizer_node", "/", easynav::testing::Parameters().arguments()),
    out_(writer_.connect_out<crom::nav_msgs::msg::Odometry>("/odometry/filtered"))
  {}

  void set(const crom::nav_msgs::msg::Odometry & pose) {out_.set(pose);}

private:
  crom::Component writer_;
  crom::Out<crom::nav_msgs::msg::Odometry> out_;
};

/// What a goal manager tells: "/navigation_state", by a component of the test.
class Navigation
{
public:
  using State = crom::easynav_interfaces::msg::NavigationState;

  Navigation()
  : writer_("system_node", "/", easynav::testing::Parameters().arguments()),
    out_(writer_.connect_out<State>("/navigation_state"))
  {}

  /// A mission (or none), with tolerances so loose they leave the MPC's own by default.
  void tell(std::uint8_t state, double position_tolerance = 100.0, double angle_tolerance = 100.0)
  {
    State msg;
    msg.state = state;
    msg.position_tolerance = position_tolerance;
    msg.height_tolerance = 100.0;
    msg.angle_tolerance = angle_tolerance;
    out_.set(msg);
  }

private:
  crom::Component writer_;
  crom::Out<State> out_;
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

inline crom::nav_msgs::msg::Odometry robot_at(double x, double y, double yaw)
{
  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = easynav::get_tf_info().map_frame;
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

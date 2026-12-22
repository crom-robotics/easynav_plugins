// Copyright 2025 Intelligent Robotics Lab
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

/// \file
/// \brief A parameters file from before the robot limits still configures the controller node.

#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_controller/ControllerNode.hpp"

namespace
{

const std::vector<std::string> & file_arguments()
{
  static const std::vector<std::string> arguments {
    "test", "--ros-args", "--params-file",
    std::string(TEST_DATA_DIR) + "/legacy_bonxai.amcl.params.urjc_alt_imu.yaml"};
  return arguments;
}

void expect_defaults(const easynav::RobotLimits & limits)
{
  const easynav::RobotLimits defaults;
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, defaults.max_linear_vel) << "max_linear_vel";
  EXPECT_DOUBLE_EQ(limits.min_linear_vel, defaults.min_linear_vel) << "min_linear_vel";
  EXPECT_DOUBLE_EQ(limits.max_angular_vel, defaults.max_angular_vel) << "max_angular_vel";
  EXPECT_DOUBLE_EQ(limits.max_linear_acc, defaults.max_linear_acc) << "max_linear_acc";
  EXPECT_DOUBLE_EQ(limits.max_linear_decel, defaults.max_linear_decel) << "max_linear_decel";
  EXPECT_DOUBLE_EQ(limits.max_angular_acc, defaults.max_angular_acc) << "max_angular_acc";
  EXPECT_DOUBLE_EQ(limits.max_angular_decel, defaults.max_angular_decel) << "max_angular_decel";
}

}  // namespace

class MpcLegacyParamsFileTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  easynav::testing::Domain domain_;
};

TEST_F(MpcLegacyParamsFileTest, TheFileIsRead)
{
  easynav::ControllerNode node(file_arguments());
  // What the file says of the controller node, and nothing of the other nodes in it
  EXPECT_DOUBLE_EQ(node.get_rt_frequency(), 30.0);
  EXPECT_TRUE(node.param_given("controller_types"));
  EXPECT_TRUE(node.param_given("mpc.plugin"));
  EXPECT_FALSE(node.param_given("robot_limits.max_linear_vel"));
}

TEST_F(MpcLegacyParamsFileTest, LegacyParamsFileStillConfiguresTheLimits)
{
  easynav::ControllerNode node(file_arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), crom::State::Inactive);
  EXPECT_EQ(node.get_loaded_controller(), "mpc");
  expect_defaults(node.get_robot_limits());
}

TEST_F(MpcLegacyParamsFileTest, TheControllerItLoadsCommandsTheRobotWithinThoseLimits)
{
  easynav::ControllerNode node(file_arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));

  const auto map_frame = easynav::get_tf_info().map_frame;
  crom::nav_msgs::msg::Path path;
  path.header.frame_id = map_frame;
  for (int i = 0; i <= 60; ++i) {
    crom::geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = map_frame;
    pose.pose.position.x = 0.1 * i;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  // What a planner and a localizer leave in the navigation state of the node.
  const easynav::NavState & state = node.nav_state().main();
  easynav::NavState planner = state.view("planner_node");
  planner.set("path", path);
  easynav::NavState localizer = state.view("localizer_node");
  crom::nav_msgs::msg::Odometry robot_pose;
  robot_pose.header.frame_id = map_frame;
  robot_pose.pose.pose.orientation.w = 1.0;

  easynav::testing::LogCapture log;
  double fastest = 0.0;
  easynav::testing::in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      robot_pose.header.stamp = easynav::to_stamp(cycle.now());  // a pose of now
      localizer.set("robot_pose", robot_pose);
      const auto cmd = node.cycle_rt(cycle);
      ASSERT_TRUE(cmd.has_value()) << "a new command in every cycle";
      fastest = std::max(fastest, cmd->twist.linear.x);
    }, 50);
  EXPECT_GT(fastest, 0.0) << "it moves along the path";
  EXPECT_LE(fastest, easynav::RobotLimits().max_linear_vel + 1e-6);
  expect_defaults(node.get_robot_limits());
  EXPECT_EQ(log.count({}, "ERROR"), 0u);
  EXPECT_EQ(log.count({"deprecated"}), 0u) << "the file has no deprecated limit of the MPC";
}

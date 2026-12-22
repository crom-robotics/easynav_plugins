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
/// \brief The robot limits of the MPC controller: the node's, its deprecated ones, and those
/// that change while it runs.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_controller/ControllerNode.hpp"

#include "mpc_fixture.hpp"

using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using mpc_test::TestMpc;

class MpcRobotLimitsTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  // Limits the node enforces once the controller is initialized with those parameters.
  static easynav::RobotLimits limits_with(const Parameters & parameters)
  {
    easynav::ControllerNode node(parameters.arguments());
    easynav::MPCController controller;
    controller.set_robot_limits_provider(&node);
    controller.initialize(node, "ctrl");
    return node.get_robot_limits();
  }

  // The parameters of a node that loads the MPC as "mpc", as EasyNav does.
  static Parameters with_mpc()
  {
    return Parameters().set("controller_types", std::vector<std::string>{"mpc"})
           .set("mpc.plugin", "easynav_mpc_controller/MPCController");
  }

  // A straight path ahead of a robot at the origin.
  void navigating()
  {
    plan_.set(mpc_test::straight_path(6.0));
    pose_.set(mpc_test::robot_at(0.0, 0.0, 0.0));
  }

  easynav::testing::Domain domain_;
  // The navigation state of the test, and who leaves the path and the robot pose in it.
  easynav::NavState state_;
  mpc_test::Plan plan_ {state_};
  mpc_test::Pose pose_ {state_};
};

TEST_F(MpcRobotLimitsTest, DeprecatedParametersStillApply)
{
  LogCapture log;
  const auto limits = limits_with(
    Parameters().set("ctrl.max_linear_velocity", 0.7).set("ctrl.max_angular_velocity", 1.3));
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.7) << "max_linear_velocity";
  EXPECT_DOUBLE_EQ(limits.max_angular_vel, 1.3) << "max_angular_velocity";
  EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 0.7) << "the lateral one follows the linear";
  EXPECT_EQ(log.count({"ctrl.max_linear_velocity", "deprecated"}), 1u);
  EXPECT_EQ(log.count({"ctrl.max_angular_velocity", "deprecated"}), 1u);
}

TEST_F(MpcRobotLimitsTest, RobotLimitsTakePrecedence)
{
  LogCapture log;
  const auto limits = limits_with(
    Parameters().set("robot_limits.max_linear_vel", 0.25).set("ctrl.max_linear_velocity", 0.7));
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.25);
  EXPECT_EQ(log.count({"ctrl.max_linear_velocity", "deprecated and ignored"}), 1u);
}

TEST_F(MpcRobotLimitsTest, WithoutDeprecatedParametersTheRobotLimitsApply)
{
  LogCapture log;
  const auto limits = limits_with(Parameters().set("robot_limits.max_linear_vel", 0.25));
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.25);
  EXPECT_DOUBLE_EQ(limits.max_linear_decel, easynav::RobotLimits{}.max_linear_decel);
  EXPECT_EQ(log.count({"deprecated"}), 0u);
}

TEST_F(MpcRobotLimitsTest, WithoutAnOwnerTheDefaultsAndItsDeprecatedOnesApply)
{
  crom::Component node(
    "controller_node", "/", Parameters().set("mpc.max_linear_velocity", 0.7).arguments());
  TestMpc mpc;
  mpc.use(state_);
  mpc.initialize(node, "mpc");
  EXPECT_DOUBLE_EQ(mpc.limits().max_linear_vel, 0.7);
  EXPECT_DOUBLE_EQ(mpc.limits().max_angular_vel, easynav::RobotLimits{}.max_angular_vel);

  // And they still do after it runs
  navigating();
  mpc.update();
  EXPECT_DOUBLE_EQ(mpc.limits().max_linear_vel, 0.7);
}

TEST_F(MpcRobotLimitsTest, InvalidLimitsOfTheOwnerFailToInitialize)
{
  crom::Component node("controller_node", "/", Parameters().arguments());
  for (const double decel : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
    mpc_test::LimitsOwner owner;
    owner.limits.max_linear_decel = decel;
    TestMpc mpc;
    mpc.use(state_);
    mpc.use(state_);
    mpc.set_robot_limits_provider(&owner);
    EXPECT_THROW(mpc.initialize(node, "mpc"), std::runtime_error) << decel;
  }
}

TEST_F(MpcRobotLimitsTest, AnOwnerKnownAfterInitializingGivesItsLimitsInTheFirstCycle)
{
  // The controller node tells its plugins who owns the limits once they are initialized
  crom::Component node(
    "controller_node", "/",
    Parameters().set("mpc.motion_model", "ackermann").set("mpc.max_angular_velocity", 0.8)
    .arguments());
  mpc_test::LimitsOwner owner;
  owner.limits.max_linear_vel = 2.0;
  owner.limits.max_linear_acc = 3.0;
  owner.limits.min_turning_radius = 4.0;
  owner.configured = {"max_linear_vel", "max_linear_acc", "min_turning_radius"};

  TestMpc mpc;
  mpc.use(state_);
  mpc.initialize(node, "mpc");
  EXPECT_DOUBLE_EQ(mpc.limits().min_turning_radius, 0.0) << "nobody to ask yet";
  mpc.set_robot_limits_provider(&owner);

  LogCapture log;
  mpc.update();
  EXPECT_DOUBLE_EQ(mpc.limits().max_linear_vel, 2.0);
  EXPECT_DOUBLE_EQ(mpc.limits().max_linear_acc, 3.0);
  EXPECT_DOUBLE_EQ(mpc.limits().min_turning_radius, 4.0);
  EXPECT_DOUBLE_EQ(mpc.path_smoothing(), 1.45 * 4.0) << "what depends on them follows";
  EXPECT_DOUBLE_EQ(mpc.limits().max_angular_vel, 0.8) << "its deprecated one still applies";
  EXPECT_DOUBLE_EQ(owner.limits.max_angular_vel, 0.8) << "and its owner enforces it too";
  EXPECT_EQ(log.count({"min_turning_radius"}), 0u) << "the car has its turning radius";

  // Once: later cycles say nothing more
  LogCapture later;
  mpc.update();
  mpc.update();
  EXPECT_EQ(later.count({}, ""), 0u);
}

TEST_F(MpcRobotLimitsTest, InvalidLimitsOfAnOwnerKnownLaterStopTheRobot)
{
  crom::Component node("controller_node", "/", Parameters().arguments());
  mpc_test::LimitsOwner owner;
  owner.limits.max_linear_acc = -1.0;
  TestMpc mpc;
  mpc.use(state_);
  mpc.initialize(node, "mpc");
  mpc.set_robot_limits_provider(&owner);
  navigating();
  LogCapture log;
  mpc.update();
  EXPECT_EQ(log.count({"invalid robot limits", "max_linear_acc"}, "ERROR"), 1u);
  const auto cmd = mpc_test::command(mpc);
  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular.z, 0.0);
}

TEST_F(MpcRobotLimitsTest, WarnsOfACarWithoutTurningRadiusAndOfADroneThatCannotClimb)
{
  for (const auto & [model, what] : std::vector<std::pair<std::string, std::string>>{
    {"ackermann", "min_turning_radius"}, {"aerial", "max_vertical_vel"}})
  {
    crom::Component node(
      "controller_node", "/", Parameters().set("mpc.motion_model", model).arguments());
    mpc_test::LimitsOwner owner;
    TestMpc mpc;
    mpc.use(state_);
    mpc.use(state_);
    mpc.set_robot_limits_provider(&owner);
    mpc.initialize(node, "mpc");
    LogCapture log;
    mpc.update();
    mpc.update();
    EXPECT_EQ(log.count({model, what}), 1u) << model << ": once, when it starts to run";
  }
}

TEST_F(MpcRobotLimitsTest, LimitsThatChangeWhileItRunsApplyInTheNextCycle)
{
  crom::Component node("controller_node", "/", Parameters().arguments());
  mpc_test::LimitsOwner owner;
  owner.limits.max_linear_vel = 1.0;
  owner.limits.max_linear_acc = 50.0;  // so the speed limit is what binds
  owner.limits.max_linear_decel = 50.0;
  owner.configured = {"max_linear_vel", "max_linear_acc", "max_linear_decel"};
  TestMpc mpc;
  mpc.use(state_);
  mpc.set_robot_limits_provider(&owner);
  mpc.initialize(node, "mpc");

  navigating();
  double fast = 0.0;
  for (int i = 0; i < 30; ++i) {
    mpc.update();
    fast = std::max(fast, mpc_test::command(mpc).linear.x);
  }
  EXPECT_GT(fast, 0.5);
  EXPECT_LE(fast, 1.0 + 1e-6);

  // A safely limited speed
  owner.limits.max_linear_vel = 0.2;
  for (int i = 0; i < 30; ++i) {
    mpc.update();
    EXPECT_LE(mpc_test::command(mpc).linear.x, 0.2 + 1e-3) << "cycle " << i;
  }
  EXPECT_DOUBLE_EQ(mpc.limits().max_linear_vel, 0.2);

  // And back
  owner.limits.max_linear_vel = 1.0;
  fast = 0.0;
  for (int i = 0; i < 30; ++i) {
    mpc.update();
    fast = std::max(fast, mpc_test::command(mpc).linear.x);
  }
  EXPECT_GT(fast, 0.5);
}

TEST_F(MpcRobotLimitsTest, LoadedByTheControllerNodeItTakesTheLimitsOfTheNode)
{
  easynav::ControllerNode node(
    with_mpc().set("mpc.motion_model", "ackermann").set("robot_limits.max_linear_vel", 0.3)
    .set("robot_limits.min_linear_vel", 0.0).set("robot_limits.min_turning_radius", 2.0)
    .arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_EQ(node.get_loaded_controller(), "mpc");

  navigating();
  LogCapture log;
  double fastest = 0.0;
  easynav::testing::in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      pose_.set(mpc_test::robot_at(0.0, 0.0, 0.0, cycle.now()));  // a pose of now
      const auto proposed = node.cycle_rt(cycle);
      ASSERT_TRUE(proposed.has_value()) << "a new command in every cycle";
      const auto cmd = proposed->twist;
      fastest = std::max(fastest, cmd.linear.x);
      EXPECT_LE(std::abs(cmd.angular.z), std::abs(cmd.linear.x) / 2.0 + 1e-6);
    }, 60);
  EXPECT_GT(fastest, 0.1);
  EXPECT_LE(fastest, 0.3 + 1e-6);
  EXPECT_EQ(log.count({"min_turning_radius"}), 0u) << "the node has the car's turning radius";
  EXPECT_EQ(log.count({}, "ERROR"), 0u);
}

TEST_F(MpcRobotLimitsTest, LoadedByTheControllerNodeItsDeprecatedLimitsReachTheNode)
{
  easynav::ControllerNode node(
    with_mpc().set("mpc.max_linear_velocity", 0.7).set("mpc.max_angular_velocity", 1.3)
    .set("robot_limits.max_angular_vel", 0.9).arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  navigating();
  easynav::testing::in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      pose_.set(mpc_test::robot_at(0.0, 0.0, 0.0, cycle.now()));  // a pose of now
      node.cycle_rt(cycle);
    }, 3);
  const auto limits = node.get_robot_limits();
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.7) << "the deprecated one, as nothing else is given";
  EXPECT_DOUBLE_EQ(limits.max_angular_vel, 0.9) << "robot_limits takes precedence";
}

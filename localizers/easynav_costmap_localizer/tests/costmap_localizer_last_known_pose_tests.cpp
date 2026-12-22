// Copyright 2025 Intelligent Robotics Lab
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
/// \brief After a reconfiguration, the localizer starts from the pose the previous one left in
/// the NavState ("robot_pose"), whatever localizer that was.

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"

#include "localizer_test_utils.hpp"

namespace
{

using easynav::testing::in_cycles;
using easynav::testing::in_rt_cycles;
using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using Odometry = crom::nav_msgs::msg::Odometry;

constexpr double kInitX = 1.0, kInitY = 2.0, kInitYaw = 0.3;

Odometry pose_at(double x, double y, double yaw)
{
  Odometry odom;
  odom.header.frame_id = easynav::get_tf_info().map_frame;
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.orientation = easynav::quaternion_from_yaw(yaw);
  odom.pose.covariance[0] = odom.pose.covariance[7] = odom.pose.covariance[35] = 1e-6;
  return odom;
}

class CostmapLastKnownPoseTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    nav_state_.use(state_);
    node_ = std::make_unique<crom::Component>(
      "localizer_node", "/",
      Parameters()
      .set("loc.initial_pose.x", kInitX)
      .set("loc.initial_pose.y", kInitY)
      .set("loc.initial_pose.yaw", kInitYaw)
      .set("loc.initial_pose.std_dev_xy", 1e-6)
      .set("loc.initial_pose.std_dev_yaw", 1e-6)
      .set("loc.min_noise_xy", 1e-6)
      .set("loc.min_noise_yaw", 1e-6)
      .set("off.initial_pose.x", kInitX)
      .set("off.initial_pose.y", kInitY)
      .set("off.initial_pose.yaw", kInitYaw)
      .set("off.initial_pose.std_dev_xy", 1e-6)
      .set("off.initial_pose.std_dev_yaw", 1e-6)
      .set("off.initial_pose.use_last_known", false)
      .set("off.min_noise_xy", 1e-6)
      .set("off.min_noise_yaw", 1e-6).arguments());
  }

  // A new localizer in the node, as after a reconfiguration: the state is the one there was.
  std::shared_ptr<easynav::AMCLLocalizer> make_localizer(bool use_last_known = true)
  {
    auto localizer = std::make_shared<easynav::AMCLLocalizer>();
    localizer->initialize(*node_, use_last_known ? "loc" : "off");
    return localizer;
  }

  // What the localizer there was before left in the NavState: written as its node.
  void left(const Odometry & pose) {before_.set("robot_pose", pose);}

  // A real-time update of a localizer, as its node runs it: the pose another node reads then.
  std::optional<Odometry> first_update_rt(easynav::AMCLLocalizer & localizer)
  {
    in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {
        localizer.internal_update_rt(cycle, nav_state_.begin_rt());
      });
    return robot_pose();
  }

  // An update that is not real-time.
  std::optional<Odometry> first_update(easynav::AMCLLocalizer & localizer)
  {
    in_cycles(
      *node_, [&](crom::Cycle & cycle) {localizer.internal_update(cycle, nav_state_.begin());});
    return robot_pose();
  }

  // "robot_pose" as another node reads it now.
  std::optional<Odometry> robot_pose()
  {
    reader_.begin_cycle();
    return reader_.has("robot_pose") ?
           std::optional<Odometry>(reader_.get<Odometry>("robot_pose")) : std::nullopt;
  }

  static void expect_pose(const Odometry & odom, double x, double y, double yaw)
  {
    EXPECT_NEAR(odom.pose.pose.position.x, x, 0.05);
    EXPECT_NEAR(odom.pose.pose.position.y, y, 0.05);
    EXPECT_NEAR(easynav::get_yaw(odom.pose.pose.orientation), yaw, 0.05);
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> node_;
  // The state outlives the localizers: the views of their node, and of who reads the pose.
  easynav::NavState state_;
  easynav::NodeNavState nav_state_ {"localizer_node"};
  easynav::NavState before_ {state_.view("localizer_node")};
  easynav::NavState reader_ {state_.view("controller_node")};
};

}  // namespace

TEST_F(CostmapLastKnownPoseTest, StartsFromTheLastKnownPose)
{
  auto localizer = make_localizer();
  left(pose_at(-3.0, 4.0, -1.2));

  const auto given = first_update_rt(*localizer);
  expect_pose(localizer->get_pose(), -3.0, 4.0, -1.2);
  ASSERT_TRUE(given) << "and it leaves it as the robot's";
  expect_pose(*given, -3.0, 4.0, -1.2);
}

TEST_F(CostmapLastKnownPoseTest, StartsFromItToWhenTheOtherUpdateIsTheFirst)
{
  auto localizer = make_localizer();
  left(pose_at(-3.0, 4.0, -1.2));

  const auto given = first_update(*localizer);
  expect_pose(localizer->get_pose(), -3.0, 4.0, -1.2);
  ASSERT_TRUE(given);
  expect_pose(*given, -3.0, 4.0, -1.2);
}

TEST_F(CostmapLastKnownPoseTest, OnlyTheFirstUpdateLooksAtIt)
{
  auto localizer = make_localizer();
  left(pose_at(-3.0, 4.0, -1.2));
  first_update_rt(*localizer);

  // What is left there later moves nothing
  left(pose_at(8.0, 8.0, 0.0));
  first_update_rt(*localizer);
  const auto given = first_update(*localizer);
  expect_pose(localizer->get_pose(), -3.0, 4.0, -1.2);
  ASSERT_TRUE(given);
  expect_pose(*given, -3.0, 4.0, -1.2);
}

TEST_F(CostmapLastKnownPoseTest, KeepsTheInitialPoseWhenDisabled)
{
  auto localizer = make_localizer(false);
  left(pose_at(-3.0, 4.0, -1.2));

  const auto given = first_update_rt(*localizer);
  expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
  ASSERT_TRUE(given) << "its own pose replaces the one there was";
  expect_pose(*given, kInitX, kInitY, kInitYaw);
}

TEST_F(CostmapLastKnownPoseTest, KeepsTheInitialPoseOnAFreshStart)
{
  auto localizer = make_localizer();
  EXPECT_FALSE(robot_pose());

  const auto given = first_update_rt(*localizer);
  expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
  ASSERT_TRUE(given);
  expect_pose(*given, kInitX, kInitY, kInitYaw);
}

TEST_F(CostmapLastKnownPoseTest, IgnoresAPoseInAnotherFrame)
{
  auto localizer = make_localizer();
  auto odom = pose_at(-3.0, 4.0, -1.2);
  odom.header.frame_id = "odom";
  left(odom);

  first_update_rt(*localizer);
  expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
}

TEST_F(CostmapLastKnownPoseTest, IgnoresAPoseThatMakesNoSense)
{
  for (int kind = 0; kind < 3; ++kind) {
    auto localizer = make_localizer();
    auto odom = pose_at(-3.0, 4.0, -1.2);
    if (kind == 0) {
      odom.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
    } else if (kind == 1) {
      odom.pose.pose.orientation.z = odom.pose.pose.orientation.w = 0.0;
    } else {
      // The base lets it through: it is the localizer that refuses it
      odom.pose.covariance[0] = std::numeric_limits<double>::infinity();
    }
    left(odom);

    const auto given = first_update_rt(*localizer);
    expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
    ASSERT_TRUE(given) << kind;
    EXPECT_TRUE(std::isfinite(given->pose.pose.position.x)) << kind;
  }
}

TEST_F(CostmapLastKnownPoseTest, ChainOfReconfigurations)
{
  // Each new instance continues from where the previous one left the robot.
  left(pose_at(-3.0, 4.0, -1.2));
  for (int i = 0; i < 3; ++i) {
    auto localizer = make_localizer();
    first_update_rt(*localizer);
    expect_pose(localizer->get_pose(), -3.0 + i, 4.0, -1.2);
    left(pose_at(-3.0 + i + 1, 4.0, -1.2));
  }
}

TEST_F(CostmapLastKnownPoseTest, ALocalizerMadeAgainGoesOnFromWhereItWasItself)
{
  // Nobody tells it: the pose the first one left is what the second one finds.
  auto first = make_localizer();
  left(pose_at(5.0, -6.0, 2.0));
  first_update_rt(*first);
  first_update(*first);
  first.reset();

  LogCapture log;
  auto second = make_localizer();
  expect_pose(second->get_pose(), kInitX, kInitY, kInitYaw);
  const auto given = first_update(*second);
  EXPECT_EQ(log.count({"starting from the last known pose (5.000, -6.000)"}, "INFO"), 1u);
  expect_pose(second->get_pose(), 5.0, -6.0, 2.0);
  ASSERT_TRUE(given);
  expect_pose(*given, 5.0, -6.0, 2.0);
}

TEST_F(CostmapLastKnownPoseTest, ALocalizerThatDoesNotUseItLeavesItsOwnForTheNext)
{
  left(pose_at(-3.0, 4.0, -1.2));
  auto off = make_localizer(false);
  first_update_rt(*off);
  off.reset();

  // The next one starts from what that one left: its configured pose
  auto on = make_localizer();
  first_update_rt(*on);
  expect_pose(on->get_pose(), kInitX, kInitY, kInitYaw);
}

TEST_F(CostmapLastKnownPoseTest, PublishesItsCovarianceTrace)
{
  // Read by AmclConvergenceEvaluator: variances x + y + yaw of the pose it leaves.
  auto localizer = make_localizer(false);
  EXPECT_FALSE(reader_.has("localizer.amcl.covariance_trace"));

  const auto pose = first_update_rt(*localizer);
  ASSERT_TRUE(pose);
  ASSERT_TRUE(reader_.has("localizer.amcl.covariance_trace"));
  EXPECT_DOUBLE_EQ(
    reader_.get<double>("localizer.amcl.covariance_trace"),
    pose->pose.covariance[0] + pose->pose.covariance[7] + pose->pose.covariance[35]);
  EXPECT_LT(reader_.get<double>("localizer.amcl.covariance_trace"), 0.01) << "converged";
  EXPECT_FALSE(reader_.has("localizer.amcl.match_score")) << "only once it weighed";
  EXPECT_FALSE(reader_.has("localizer.amcl.quality_ratio"));
}

TEST_F(CostmapLastKnownPoseTest, PublishesItsCovarianceTraceOnDiagnostics)
{
  // On "/diagnostics" too: from the update that is not real-time.
  localizer_testing::Diagnostics diagnostics;
  auto localizer = make_localizer(false);
  EXPECT_FALSE(diagnostics.value("covariance_trace"));

  const auto given = first_update(*localizer);
  ASSERT_TRUE(given);
  const auto trace = diagnostics.value("covariance_trace");
  ASSERT_TRUE(trace);
  // As text: std::to_string() keeps six decimals.
  EXPECT_NEAR(
    *trace, given->pose.covariance[0] + given->pose.covariance[7] + given->pose.covariance[35],
    1e-6);
  EXPECT_NEAR(*trace, reader_.get<double>("localizer.amcl.covariance_trace"), 1e-6);
  EXPECT_LT(*trace, 0.01) << "converged";
}

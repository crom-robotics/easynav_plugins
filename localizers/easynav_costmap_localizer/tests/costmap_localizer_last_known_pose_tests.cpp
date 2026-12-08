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
/// \brief After a reconfiguration, the localizer starts from the pose last published on
/// "/odometry/filtered", whatever localizer that was.

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "nav_msgs/msg/odometry.hpp"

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
using easynav::testing::Parameters;

constexpr double kInitX = 1.0, kInitY = 2.0, kInitYaw = 0.3;

nav_msgs::msg::Odometry pose_at(double x, double y, double yaw)
{
  nav_msgs::msg::Odometry odom;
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

  // A new localizer in the node, as after a reconfiguration.
  std::shared_ptr<easynav::AMCLLocalizer> make_localizer(bool use_last_known = true)
  {
    auto localizer = std::make_shared<easynav::AMCLLocalizer>();
    localizer->initialize(*node_, use_last_known ? "loc" : "off");
    return localizer;
  }

  // The first real-time update of a localizer, as its node runs it: the pose it gives.
  std::optional<nav_msgs::msg::Odometry> first_update_rt(
    easynav::AMCLLocalizer & localizer, easynav::NavState & nav_state)
  {
    std::optional<nav_msgs::msg::Odometry> given;
    in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {given = localizer.internal_update_rt(cycle, nav_state);});
    return given;
  }

  // The first update that is not real-time.
  void first_update(easynav::AMCLLocalizer & localizer, easynav::NavState & nav_state)
  {
    in_cycles(*node_, [&](crom::Cycle & cycle) {localizer.internal_update(cycle, nav_state);});
  }

  static void expect_pose(
    const nav_msgs::msg::Odometry & odom, double x, double y, double yaw)
  {
    EXPECT_NEAR(odom.pose.pose.position.x, x, 0.05);
    EXPECT_NEAR(odom.pose.pose.position.y, y, 0.05);
    EXPECT_NEAR(easynav::get_yaw(odom.pose.pose.orientation), yaw, 0.05);
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> node_;
  // What the localizer there was before left: the robot's pose on "/odometry/filtered".
  crom::Component before_ {"localizer_before", "/", Parameters().arguments()};
  crom::Out<nav_msgs::msg::Odometry> left_ {before_.connect_out<nav_msgs::msg::Odometry>(
      "/odometry/filtered")};
};

}  // namespace

TEST_F(CostmapLastKnownPoseTest, StartsFromTheLastKnownPose)
{
  auto localizer = make_localizer();
  easynav::NavState nav_state;
  left_.set(pose_at(-3.0, 4.0, -1.2));

  const auto given = first_update_rt(*localizer, nav_state);
  expect_pose(localizer->get_pose(), -3.0, 4.0, -1.2);
  ASSERT_TRUE(given) << "and it gives it as the robot's";
  expect_pose(*given, -3.0, 4.0, -1.2);
}

TEST_F(CostmapLastKnownPoseTest, StartsFromItToWhenTheOtherUpdateIsTheFirst)
{
  auto localizer = make_localizer();
  easynav::NavState nav_state;
  left_.set(pose_at(-3.0, 4.0, -1.2));

  first_update(*localizer, nav_state);
  expect_pose(localizer->get_pose(), -3.0, 4.0, -1.2);
}

TEST_F(CostmapLastKnownPoseTest, OnlyTheFirstUpdateLooksAtIt)
{
  auto localizer = make_localizer();
  easynav::NavState nav_state;
  left_.set(pose_at(-3.0, 4.0, -1.2));
  first_update_rt(*localizer, nav_state);

  // What other nodes leave there later moves nothing
  left_.set(pose_at(8.0, 8.0, 0.0));
  first_update_rt(*localizer, nav_state);
  first_update(*localizer, nav_state);
  expect_pose(localizer->get_pose(), -3.0, 4.0, -1.2);
}

TEST_F(CostmapLastKnownPoseTest, KeepsTheInitialPoseWhenDisabled)
{
  auto localizer = make_localizer(false);
  easynav::NavState nav_state;
  left_.set(pose_at(-3.0, 4.0, -1.2));

  first_update_rt(*localizer, nav_state);
  expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
}

TEST_F(CostmapLastKnownPoseTest, KeepsTheInitialPoseOnAFreshStart)
{
  auto localizer = make_localizer();
  easynav::NavState nav_state;

  first_update_rt(*localizer, nav_state);
  expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
}

TEST_F(CostmapLastKnownPoseTest, IgnoresAPoseInAnotherFrame)
{
  auto localizer = make_localizer();
  easynav::NavState nav_state;
  auto odom = pose_at(-3.0, 4.0, -1.2);
  odom.header.frame_id = "odom";
  left_.set(odom);

  first_update_rt(*localizer, nav_state);
  expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
}

TEST_F(CostmapLastKnownPoseTest, IgnoresAPoseThatMakesNoSense)
{
  for (int kind = 0; kind < 3; ++kind) {
    auto localizer = make_localizer();
    easynav::NavState nav_state;
    auto odom = pose_at(-3.0, 4.0, -1.2);
    if (kind == 0) {
      odom.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
    } else if (kind == 1) {
      odom.pose.pose.orientation.z = odom.pose.pose.orientation.w = 0.0;
    } else {
      // The base lets it through: it is the localizer that refuses it
      odom.pose.covariance[0] = std::numeric_limits<double>::infinity();
    }
    left_.set(odom);

    first_update_rt(*localizer, nav_state);
    expect_pose(localizer->get_pose(), kInitX, kInitY, kInitYaw);
  }
}

TEST_F(CostmapLastKnownPoseTest, ChainOfReconfigurations)
{
  // Each new instance continues from where the previous one left the robot.
  easynav::NavState nav_state;
  left_.set(pose_at(-3.0, 4.0, -1.2));
  for (int i = 0; i < 3; ++i) {
    auto localizer = make_localizer();
    first_update_rt(*localizer, nav_state);
    expect_pose(localizer->get_pose(), -3.0 + i, 4.0, -1.2);
    left_.set(pose_at(-3.0 + i + 1, 4.0, -1.2));
  }
}

TEST_F(CostmapLastKnownPoseTest, PublishesItsCovarianceTrace)
{
  // On "/diagnostics": variances x + y + yaw of the pose it gives.
  localizer_testing::Diagnostics diagnostics;
  auto localizer = make_localizer(false);
  easynav::NavState nav_state;
  EXPECT_FALSE(diagnostics.value("covariance_trace"));

  std::optional<nav_msgs::msg::Odometry> given;
  easynav::testing::in_cycles(
    *node_, [&](crom::Cycle & cycle) {given = localizer->internal_update(cycle, nav_state);});
  ASSERT_TRUE(given);
  const auto trace = diagnostics.value("covariance_trace");
  ASSERT_TRUE(trace);
  // As text: std::to_string() keeps six decimals.
  EXPECT_NEAR(
    *trace, given->pose.covariance[0] + given->pose.covariance[7] + given->pose.covariance[35],
    1e-6);
  EXPECT_LT(*trace, 0.01) << "converged";
}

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
/// \brief robot_pose carries the robot's velocity, from the odometry topic or from TF. And
/// how the odometry is read: in the real-time update, the latest message, none that is bad.

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"

#include "localizer_test_utils.hpp"

namespace
{

using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using localizer_testing::odometry_at;
using namespace std::chrono_literals;

class AMCLLocalizerVelocityTest : public localizer_testing::LocalizerTest
{
protected:
  std::shared_ptr<localizer_testing::TestAMCLLocalizer> make_from(bool from_tf)
  {
    return make(Parameters().set("test.compute_odom_from_tf", from_tf));
  }

  /// odom -> robot footprint at \p t seconds, as the real-time cycles know it.
  void set_odom_tf(double t, double x, double y, double yaw)
  {
    const auto tf_info = easynav::get_tf_info();
    ASSERT_TRUE(
      localizer_->get_rt_tf().set(
        tf_info.odom_frame, tf_info.robot_footprint_frame,
        crom::Time() + crom::Duration::from_seconds(t), crom::Transform::from_xy_yaw(x, y, yaw)));
  }
};

}  // namespace

TEST_F(AMCLLocalizerVelocityTest, NoOdometryYetIsStopped)
{
  const auto twist = make_from(false)->get_pose().twist.twist;
  EXPECT_EQ(twist.linear.x, 0.0);
  EXPECT_EQ(twist.linear.y, 0.0);
  EXPECT_EQ(twist.angular.z, 0.0);
}

TEST_F(AMCLLocalizerVelocityTest, TheOdometryTopicGivesTheVelocity)
{
  auto localizer = make_from(false);

  auto odom = odometry_at(0.0, 0.0, 0.0);
  odom.twist.twist.linear.x = 0.4;
  odom.twist.twist.linear.y = -0.1;
  odom.twist.twist.angular.z = 0.7;
  localizer->on_odometry(odom);
  auto twist = localizer->get_pose().twist.twist;
  EXPECT_DOUBLE_EQ(twist.linear.x, 0.4);
  EXPECT_DOUBLE_EQ(twist.linear.y, -0.1);
  EXPECT_DOUBLE_EQ(twist.angular.z, 0.7);

  // Turning in place is not stopped.
  odom = odometry_at(0.0, 0.0, 0.0);
  odom.twist.twist.angular.z = -1.0;
  localizer->on_odometry(odom);
  twist = localizer->get_pose().twist.twist;
  EXPECT_EQ(twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(twist.angular.z, -1.0);
}

TEST_F(AMCLLocalizerVelocityTest, TheOdometryIsReadInTheRealTimeUpdate)
{
  auto localizer = make_from(false);
  ASSERT_TRUE(localizer->odom_in_);
  EXPECT_EQ(localizer->odom_in_->topic(), "/odom");
  auto robot = other("robot");
  auto pub = robot.connect_out<crom::nav_msgs::msg::Odometry>("odom");

  auto odom = odometry_at(1.0, 2.0, 0.5, crom::Time() + 42s);
  odom.twist.twist.linear.x = 0.3;
  pub.set(odom);
  // Nothing happens when it arrives, nor in the update that is not real-time
  EXPECT_FALSE(localizer->initialized_odom_);
  update();
  EXPECT_FALSE(localizer->initialized_odom_);

  update_rt();
  EXPECT_TRUE(localizer->initialized_odom_);
  const auto pose = last_pose();
  EXPECT_DOUBLE_EQ(pose.twist.twist.linear.x, 0.3);
  EXPECT_EQ(easynav::to_time(pose.header.stamp), crom::Time() + 42s) << "the stamp of the odometry";
  EXPECT_EQ(pose.header.frame_id, "map");
  EXPECT_EQ(pose.child_frame_id, "base_footprint");
}

TEST_F(AMCLLocalizerVelocityTest, OfSeveralOdometryMessagesTheLatestCounts)
{
  auto localizer = make(localizer_testing::exact("test"));
  auto robot = other("robot");
  auto pub = robot.connect_out<crom::nav_msgs::msg::Odometry>("odom");

  pub.set(odometry_at(0.0, 0.0, 0.0, crom::Time() + 1s));
  update_rt();

  // Three between two updates: the motion is the one up to the last
  for (int k = 1; k <= 3; ++k) {
    auto odom = odometry_at(0.1 * k, 0.0, 0.0, crom::Time() + 1s + std::chrono::nanoseconds(k));
    odom.twist.twist.linear.x = 0.1 * k;
    pub.set(odom);
  }
  update_rt();
  EXPECT_NEAR(localizer->getEstimatedPose().translation().x(), 0.3, 1e-9);
  EXPECT_NEAR(localizer->get_pose().twist.twist.linear.x, 0.3, 1e-12);
  EXPECT_EQ(localizer->last_input_time_, crom::Time() + 1s + 3ns);

  // Without news, the robot does not move again
  update_rt(5);
  EXPECT_NEAR(localizer->getEstimatedPose().translation().x(), 0.3, 1e-9);
}

TEST_F(AMCLLocalizerVelocityTest, AnOdometryThatMakesNoSenseIsRefused)
{
  auto localizer = make(localizer_testing::exact("test"));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  auto good = odometry_at(1.0, 0.0, 0.0, crom::Time() + 5ns);
  good.twist.twist.linear.x = 0.2;
  localizer->on_odometry(good);

  LogCapture log;
  for (int field = 0; field < 8; ++field) {
    for (const double bad : {nan, inf}) {
      auto odom = odometry_at(50.0, 50.0, 1.0, crom::Time() + 99ns);
      switch (field) {
        case 0: odom.pose.pose.position.x = bad; break;
        case 1: odom.pose.pose.position.y = bad; break;
        case 2: odom.pose.pose.position.z = bad; break;
        case 3: odom.pose.pose.orientation.w = bad; break;
        case 4: odom.twist.twist.linear.x = bad; break;
        case 5: odom.twist.twist.angular.z = bad; break;
        case 6: odom.twist.twist.linear.z = bad; break;
        default:
          odom.pose.pose.orientation.z = odom.pose.pose.orientation.w = 0.0;
          break;
      }
      localizer->on_odometry(odom);
      localizer->predict();
    }
  }
  // The one before stays, the particles did not move, and it is said (not sixteen times)
  EXPECT_EQ(localizer->last_input_time_, crom::Time() + 5ns);
  EXPECT_DOUBLE_EQ(localizer->get_pose().twist.twist.linear.x, 0.2);
  EXPECT_NEAR(localizer->getEstimatedPose().translation().x(), 0.0, 1e-9);
  EXPECT_EQ(log.count({"odometry message with values that are not finite"}), 1u);
  for (const auto & p : localizer->particles_) {
    ASSERT_TRUE(p.pose.matrix().allFinite());
  }
}

TEST_F(AMCLLocalizerVelocityTest, ABadFirstOdometryDoesNotStartTheFilter)
{
  auto localizer = make_from(false);
  auto odom = odometry_at(1.0, 0.0, 0.0);
  odom.pose.pose.position.y = std::numeric_limits<double>::quiet_NaN();
  localizer->on_odometry(odom);
  EXPECT_FALSE(localizer->initialized_odom_);
}

TEST_F(AMCLLocalizerVelocityTest, WithOdometryFromTFTheTopicIsNotEvenOpened)
{
  auto localizer = make_from(true);
  EXPECT_FALSE(localizer->odom_in_);
  localizer->on_odometry(odometry_at(1.0, 0.0, 0.0));
  EXPECT_FALSE(localizer->initialized_odom_);
}

TEST_F(AMCLLocalizerVelocityTest, TFGivesTheVelocityFromItsMotion)
{
  auto localizer = make_from(true);

  // The first sample: no motion yet.
  set_odom_tf(10.0, 1.0, 2.0, M_PI / 2.0);
  localizer->update_odom_from_tf();
  EXPECT_EQ(localizer->get_pose().twist.twist.linear.x, 0.0);

  // 0.2 m ahead (along +y in odom, the robot's heading) and 0.3 rad in 0.5 s.
  set_odom_tf(10.5, 1.0, 2.2, M_PI / 2.0 + 0.3);
  localizer->update_odom_from_tf();
  auto twist = localizer->get_pose().twist.twist;
  EXPECT_NEAR(twist.linear.x, 0.4, 1e-9);
  EXPECT_NEAR(twist.linear.y, 0.0, 1e-9);
  EXPECT_NEAR(twist.angular.z, 0.6, 1e-9);
  EXPECT_EQ(localizer->last_input_time_, crom::Time() + 10500ms) << "the stamp of the transform";

  // The same sample again (TF slower than the cycle): kept.
  localizer->update_odom_from_tf();
  twist = localizer->get_pose().twist.twist;
  EXPECT_NEAR(twist.linear.x, 0.4, 1e-9);
  EXPECT_NEAR(twist.angular.z, 0.6, 1e-9);

  // Turning in place.
  set_odom_tf(11.0, 1.0, 2.2, M_PI / 2.0 - 0.2);
  localizer->update_odom_from_tf();
  twist = localizer->get_pose().twist.twist;
  EXPECT_NEAR(twist.linear.x, 0.0, 1e-9);
  EXPECT_NEAR(twist.angular.z, -1.0, 1e-9);

  // Stopped.
  set_odom_tf(11.5, 1.0, 2.2, M_PI / 2.0 - 0.2);
  localizer->update_odom_from_tf();
  twist = localizer->get_pose().twist.twist;
  EXPECT_NEAR(twist.linear.x, 0.0, 1e-9);
  EXPECT_NEAR(twist.angular.z, 0.0, 1e-9);
}

TEST_F(AMCLLocalizerVelocityTest, TurningThroughPiIsTheShortTurn)
{
  auto localizer = make_from(true);
  set_odom_tf(1.0, 0.0, 0.0, M_PI - 0.1);
  localizer->update_odom_from_tf();
  set_odom_tf(2.0, 0.0, 0.0, -M_PI + 0.1);
  localizer->update_odom_from_tf();
  EXPECT_NEAR(localizer->get_pose().twist.twist.angular.z, 0.2, 1e-9);
  set_odom_tf(2.5, 0.0, 0.0, M_PI - 0.1);
  localizer->update_odom_from_tf();
  EXPECT_NEAR(localizer->get_pose().twist.twist.angular.z, -0.4, 1e-9);
}

TEST_F(AMCLLocalizerVelocityTest, WithoutTheTransformItWaitsAndSaysSoOnce)
{
  auto localizer = make_from(true);
  LogCapture log;
  update_rt(20);
  EXPECT_FALSE(localizer->initialized_odom_);
  EXPECT_EQ(log.count({"AMCLLocalizer::update: TF failed"}), 1u) << "not in every cycle";
  // The pose is still told, where it started
  ASSERT_TRUE(last_pose_.has_value());

  set_odom_tf(1.0, 0.5, 0.0, 0.0);
  update_rt();
  EXPECT_TRUE(localizer->initialized_odom_);
}

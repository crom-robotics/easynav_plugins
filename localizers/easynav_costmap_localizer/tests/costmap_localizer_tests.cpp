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
/// \brief The initial pose: from the parameters, and from the topic "initialpose".

#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "easynav_common/testing/LogCapture.hpp"

#include "localizer_test_utils.hpp"

namespace
{

using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using localizer_testing::angle_diff;
using localizer_testing::initial_pose_at;
using localizer_testing::yaw_of;
using PoseWithCovarianceStamped = geometry_msgs::msg::PoseWithCovarianceStamped;

class AMCLLocalizerInitialPoseTest : public localizer_testing::LocalizerTest
{
protected:
  static constexpr double kX0 = 1.25, kY0 = -2.5, kYaw0 = 0.4;

  // Particles at (kX0, kY0, kYaw0), which an initial pose moves as one.
  static Parameters parameters()
  {
    return Parameters()
           .set("test.num_particles", 100)
           .set("test.initial_pose.x", kX0)
           .set("test.initial_pose.y", kY0)
           .set("test.initial_pose.yaw", kYaw0)
           .set("test.initial_pose.std_dev_xy", 1e-12)
           .set("test.initial_pose.std_dev_yaw", 1e-12)
           .set("test.min_noise_xy", 1e-12)
           .set("test.min_noise_yaw", 1e-12)
           .set("test.compute_odom_from_tf", true);
  }

  // Who gives initial poses (RViz): its output keeps them all until they are read.
  static crom::Out<PoseWithCovarianceStamped> initial_poses(crom::Component & rviz)
  {
    crom::Options options;
    options.history = 16;
    return rviz.connect_out<PoseWithCovarianceStamped>("initialpose", options);
  }

  void expect_at(double x, double y, double yaw, double tolerance = 1e-9)
  {
    const Eigen::Isometry3d tf = localizer_->getEstimatedPose();
    EXPECT_NEAR(tf.translation().x(), x, tolerance);
    EXPECT_NEAR(tf.translation().y(), y, tolerance);
    EXPECT_NEAR(angle_diff(yaw_of(tf), yaw), 0.0, tolerance);

    const nav_msgs::msg::Odometry odom = localizer_->get_pose();
    EXPECT_NEAR(odom.pose.pose.position.x, x, tolerance);
    EXPECT_NEAR(odom.pose.pose.position.y, y, tolerance);
    EXPECT_NEAR(angle_diff(easynav::get_yaw(odom.pose.pose.orientation), yaw), 0.0, tolerance);
  }

  easynav::NavState nav_state_;
};

TEST_F(AMCLLocalizerInitialPoseTest, StartsWhereItsParametersSay)
{
  make(parameters());
  expect_at(kX0, kY0, kYaw0, 1e-6);
}

TEST_F(AMCLLocalizerInitialPoseTest, AnInitialPoseOnItsTopicIsAttendedInTheUpdate)
{
  const double x1 = -0.75, y1 = 0.9, yaw1 = -1.2;
  make(parameters());
  ASSERT_TRUE(localizer_->init_pose_in_);
  EXPECT_EQ(localizer_->init_pose_in_->topic(), "/initialpose");

  auto rviz = other("rviz");
  auto pub = initial_poses(rviz);
  auto msg = initial_pose_at(x1, y1, yaw1);
  msg.header.stamp = easynav::to_stamp(rviz.now_ns());
  pub.set(msg);

  // Nothing happens when it arrives: it is the update that attends it
  expect_at(kX0, kY0, kYaw0, 1e-6);
  update(nav_state_);
  expect_at(x1, y1, yaw1);

  // And only once: the particles are not drawn again in the updates that follow
  localizer_->place_all(5.0, 5.0, 0.0);
  update(nav_state_, 3);
  expect_at(5.0, 5.0, 0.0);
}

TEST_F(AMCLLocalizerInitialPoseTest, TheRealTimeUpdateDoesNotAttendInitialPoses)
{
  make(parameters());
  auto rviz = other("rviz");
  auto pub = initial_poses(rviz);
  pub.set(initial_pose_at(3.0, 3.0, 1.0));
  update_rt(nav_state_, 3);
  expect_at(kX0, kY0, kYaw0, 1e-6);
  update(nav_state_);
  expect_at(3.0, 3.0, 1.0);
}

TEST_F(AMCLLocalizerInitialPoseTest, EveryInitialPoseBetweenTwoUpdatesIsAttendedInOrder)
{
  make(parameters());
  auto rviz = other("rviz");
  auto pub = initial_poses(rviz);

  LogCapture log;
  pub.set(initial_pose_at(1.0, 1.0, 0.1));
  pub.set(initial_pose_at(2.0, 2.0, 0.2));
  pub.set(initial_pose_at(3.0, -3.0, 0.3));
  update(nav_state_);

  // None is skipped, and the last one is where the particles end
  EXPECT_EQ(log.count({"reinitialized 100 particles"}, "INFO"), 3u);
  EXPECT_EQ(log.count({"around (1.000, 1.000, 0.100)"}, "INFO"), 1u);
  EXPECT_EQ(log.count({"around (2.000, 2.000, 0.200)"}, "INFO"), 1u);
  expect_at(3.0, -3.0, 0.3);
}

TEST_F(AMCLLocalizerInitialPoseTest, ABadInitialPoseBetweenGoodOnesOnlyLosesItself)
{
  make(parameters());
  auto rviz = other("rviz");
  auto pub = initial_poses(rviz);

  LogCapture log;
  pub.set(initial_pose_at(1.0, 1.0, 0.1));
  auto bad = initial_pose_at(2.0, 2.0, 0.2);
  bad.header.frame_id = "odom";
  pub.set(bad);
  update(nav_state_);
  expect_at(1.0, 1.0, 0.1);
  EXPECT_EQ(log.count({"in frame 'odom' but expected 'map'"}), 1u);

  // The other way around: the good one after the bad one
  pub.set(bad);
  pub.set(initial_pose_at(-1.0, 4.0, -0.5));
  update(nav_state_);
  expect_at(-1.0, 4.0, -0.5);
  EXPECT_EQ(log.count({"in frame 'odom' but expected 'map'"}), 2u);
}

TEST_F(AMCLLocalizerInitialPoseTest, AnInitialPoseFromBeforeItStartedIsNotAttended)
{
  // The topic keeps its last value: a localizer made again must not go back to it
  auto rviz = other("rviz");
  auto pub = initial_poses(rviz);
  pub.set(initial_pose_at(7.0, 7.0, 1.0));

  make(parameters());
  update(nav_state_, 2);
  expect_at(kX0, kY0, kYaw0, 1e-6);

  // One given after it started is
  pub.set(initial_pose_at(-2.0, 1.0, 0.5));
  update(nav_state_);
  expect_at(-2.0, 1.0, 0.5);
}

TEST_F(AMCLLocalizerInitialPoseTest, APoseInAnotherFrameIsRefused)
{
  make(parameters());
  LogCapture log;
  auto msg = initial_pose_at(3.0, 3.0, 1.0);
  msg.header.frame_id = "base_link";
  EXPECT_FALSE(localizer_->set_initial_pose(msg));
  expect_at(kX0, kY0, kYaw0, 1e-6);
  EXPECT_EQ(log.count({"in frame 'base_link' but expected 'map'"}), 1u);
}

TEST_F(AMCLLocalizerInitialPoseTest, APoseWithoutFrameIsTakenAsInTheMap)
{
  make(parameters());
  auto msg = initial_pose_at(3.0, 3.0, 1.0);
  msg.header.frame_id = "";
  EXPECT_TRUE(localizer_->set_initial_pose(msg));
  expect_at(3.0, 3.0, 1.0);
}

TEST_F(AMCLLocalizerInitialPoseTest, APoseThatIsNotFiniteIsRefused)
{
  make(parameters());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  LogCapture log;
  std::size_t refused = 0;
  for (const double bad : {nan, inf, -inf}) {
    for (int field = 0; field < 9; ++field) {
      auto msg = initial_pose_at(3.0, 3.0, 1.0, 0.1, 0.1);
      switch (field) {
        case 0: msg.pose.pose.position.x = bad; break;
        case 1: msg.pose.pose.position.y = bad; break;
        case 2: msg.pose.pose.position.z = bad; break;
        case 3: msg.pose.pose.orientation.z = bad; break;
        case 4: msg.pose.pose.orientation.w = bad; break;
        case 5: msg.pose.covariance[0] = bad; break;
        case 6: msg.pose.covariance[1] = bad; break;
        case 7: msg.pose.covariance[7] = bad; break;
        default: msg.pose.covariance[35] = bad; break;
      }
      EXPECT_FALSE(localizer_->set_initial_pose(msg)) << "field " << field << " = " << bad;
      ++refused;
    }
  }
  EXPECT_EQ(log.count({"Ignoring message"}), refused);
  expect_at(kX0, kY0, kYaw0, 1e-6);
  for (const auto & p : localizer_->particles_) {
    ASSERT_TRUE(p.pose.matrix().allFinite());
    ASSERT_TRUE(std::isfinite(p.weight));
  }
}

TEST_F(AMCLLocalizerInitialPoseTest, AnOrientationThatIsNoRotationIsRefused)
{
  make(parameters());
  auto msg = initial_pose_at(3.0, 3.0, 1.0);
  msg.pose.pose.orientation.x = msg.pose.pose.orientation.y = 0.0;
  msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = 0.0;
  EXPECT_FALSE(localizer_->set_initial_pose(msg));
  expect_at(kX0, kY0, kYaw0, 1e-6);
}

TEST_F(AMCLLocalizerInitialPoseTest, AnOrientationThatIsNotNormalizedIsStillARotation)
{
  make(parameters());
  auto msg = initial_pose_at(3.0, 3.0, 1.0);
  for (double * part : {&msg.pose.pose.orientation.z, &msg.pose.pose.orientation.w}) {
    *part *= 7.5;
  }
  EXPECT_TRUE(localizer_->set_initial_pose(msg));
  expect_at(3.0, 3.0, 1.0);
}

TEST_F(AMCLLocalizerInitialPoseTest, OnlyTheYawOfATiltedPoseIsUsed)
{
  // As ever: the heading of the pose is its yaw (Z-Y-X angles), whatever its roll and pitch
  make(parameters());
  for (const double yaw : {0.0, 0.7, -2.9, 3.1, M_PI, -M_PI}) {
    auto msg = initial_pose_at(1.0, 2.0, 0.0);
    const Eigen::Quaterniond q = easynav::quaternion_from_rpy(0.3, -0.2, yaw);
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    msg.pose.pose.position.z = 0.4;
    ASSERT_TRUE(localizer_->set_initial_pose(msg)) << yaw;
    expect_at(1.0, 2.0, yaw);
    for (const auto & p : localizer_->particles_) {
      // Particles live in the plane: no height, no roll, no pitch
      ASSERT_EQ(p.pose.translation().z(), 0.0);
      const Eigen::Vector3d rpy = easynav::get_rpy(p.pose.linear());
      ASSERT_NEAR(rpy.x(), 0.0, 1e-12);
      ASSERT_NEAR(rpy.y(), 0.0, 1e-12);
    }
  }
}

TEST_F(AMCLLocalizerInitialPoseTest, TheParticlesSpreadAsItsCovarianceSays)
{
  make(Parameters().set("test.num_particles", 4000));
  // Correlated in x and y: the cloud lies along the diagonal
  auto msg = initial_pose_at(1.0, -1.0, 0.5);
  msg.pose.covariance[0] = 0.04;
  msg.pose.covariance[1] = 0.03;
  msg.pose.covariance[7] = 0.09;
  msg.pose.covariance[35] = 0.01;
  ASSERT_TRUE(localizer_->set_initial_pose(msg));

  double mx = 0.0, my = 0.0;
  const double n = static_cast<double>(localizer_->particles_.size());
  for (const auto & p : localizer_->particles_) {
    mx += p.pose.translation().x() / n;
    my += p.pose.translation().y() / n;
  }
  double xx = 0.0, xy = 0.0, yy = 0.0, tt = 0.0, total = 0.0;
  for (const auto & p : localizer_->particles_) {
    const double dx = p.pose.translation().x() - mx, dy = p.pose.translation().y() - my;
    xx += dx * dx / n;
    xy += dx * dy / n;
    yy += dy * dy / n;
    tt += std::pow(angle_diff(yaw_of(p.pose), 0.5), 2) / n;
    total += p.weight;
    EXPECT_EQ(p.hits, 0);
    EXPECT_EQ(p.possible_hits, 0);
  }
  EXPECT_NEAR(mx, 1.0, 0.02);
  EXPECT_NEAR(my, -1.0, 0.03);
  EXPECT_NEAR(xx, 0.04, 0.006);
  EXPECT_NEAR(xy, 0.03, 0.006);
  EXPECT_NEAR(yy, 0.09, 0.012);
  EXPECT_NEAR(tt, 0.01, 0.002);
  EXPECT_NEAR(total, 1.0, 1e-9);
}

TEST_F(AMCLLocalizerInitialPoseTest, ACovarianceThatMakesNoSenseStillGivesFiniteParticles)
{
  make(Parameters().set("test.num_particles", 50));
  struct Case {double xx, xy, yy, tt;};
  for (const auto & c : {Case{-1.0, 0.0, -1.0, -1.0}, Case{0.0, 5.0, 0.0, 0.0},
      Case{1.0, 100.0, 1.0, 1.0}, Case{1e-30, 1.0, 1e-30, 1e-30}, Case{0.0, 0.0, 4.0, 0.0}})
  {
    auto msg = initial_pose_at(1.0, 1.0, 0.0);
    msg.pose.covariance[0] = c.xx;
    msg.pose.covariance[1] = c.xy;
    msg.pose.covariance[7] = c.yy;
    msg.pose.covariance[35] = c.tt;
    localizer_->set_initial_pose(msg);
    for (const auto & p : localizer_->particles_) {
      ASSERT_TRUE(p.pose.matrix().allFinite()) << c.xx << " " << c.xy << " " << c.yy;
      ASSERT_TRUE(std::isfinite(p.weight));
    }
    ASSERT_TRUE(localizer_->getEstimatedPose().matrix().allFinite());
  }
  // One too large to draw with is refused
  auto huge = initial_pose_at(1.0, 1.0, 0.0);
  huge.pose.covariance[0] = 1e-300;
  huge.pose.covariance[1] = 1e300;
  localizer_->set_initial_pose(huge);
  for (const auto & p : localizer_->particles_) {
    ASSERT_TRUE(p.pose.matrix().allFinite());
  }
}

TEST_F(AMCLLocalizerInitialPoseTest, AnInitialPoseForgetsTheScoresAndPutsOffTheReseed)
{
  make(parameters());
  localizer_->quality_.add(0.5, 0.8);
  for (auto & p : localizer_->particles_) {
    p.hits = 3;
    p.possible_hits = 9;
  }
  ASSERT_TRUE(localizer_->set_initial_pose(initial_pose_at(1.0, 1.0, 0.0)));
  EXPECT_FALSE(localizer_->quality_.has_data());
  for (const auto & p : localizer_->particles_) {
    EXPECT_EQ(p.possible_hits, 0);
    EXPECT_DOUBLE_EQ(p.weight, 0.01);
  }
}

}  // namespace

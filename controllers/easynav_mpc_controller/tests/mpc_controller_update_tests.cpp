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
/// \brief One cycle of the MPC controller at a time: what it commands, what it publishes for
/// whoever looks, and what it does with inputs that make no sense.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_system/GoalManager.hpp"

#include "mpc_fixture.hpp"

using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using geometry_msgs::msg::TwistStamped;
using mpc_test::command;
using mpc_test::robot_at;
using mpc_test::straight_path;
using mpc_test::TestMpc;

namespace
{

const double kNaN = std::numeric_limits<double>::quiet_NaN();

bool is_zero(const geometry_msgs::msg::Twist & t)
{
  return t.linear.x == 0.0 && t.linear.y == 0.0 && t.linear.z == 0.0 && t.angular.x == 0.0 &&
         t.angular.y == 0.0 && t.angular.z == 0.0;
}

bool is_finite(const geometry_msgs::msg::Twist & t)
{
  return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.linear.z) &&
         std::isfinite(t.angular.x) && std::isfinite(t.angular.y) && std::isfinite(t.angular.z);
}

}  // namespace

class MpcUpdateTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // A controller in a node with those parameters; the ones there were go first.
  TestMpc & make(const Parameters & parameters = Parameters())
  {
    mpc_.reset();
    node_.reset();
    node_ = std::make_unique<crom::Component>("controller_node", "/", parameters.arguments());
    mpc_ = std::make_unique<TestMpc>();
    mpc_->set_robot_limits_provider(&owner_);
    mpc_->initialize(*node_, "mpc");
    return *mpc_;
  }

  // The robot at the origin of the map, for whoever asks the frames.
  void robot_at_origin()
  {
    const auto tf_info = easynav::get_tf_info();
    mpc_->get_rt_tf().set_static(
      tf_info.map_frame, tf_info.robot_frame, crom::Transform::from_translation(0.0, 0.0, 0.0));
  }

  // A wall of points beside the path, at the height of the robot: 0.25 m apart, so each one
  // is in a voxel of its own, and all within the 3 m around the robot the MPC looks at.
  static easynav::PointPerception wall(const std::string & frame, std::int64_t stamp, int points)
  {
    easynav::PointPerception perception;
    perception.frame_id = frame;
    perception.stamp = stamp;
    perception.valid = true;
    for (int i = 0; i < points; ++i) {
      const int row = i / 23, column = i % 23;
      perception.data.push_back(pcl::PointXYZ(-2.8f + 0.25f * column, 1.2f + 0.25f * row, 0.3f));
    }
    return perception;
  }

  easynav::testing::Domain domain_;
  mpc_test::LimitsOwner owner_;
  std::unique_ptr<crom::Component> node_;
  std::unique_ptr<TestMpc> mpc_;
  easynav::NavState nav_state_;
  crom::Component viewer_ {"viewer", "/", Parameters().arguments()};
};

TEST_F(MpcUpdateTest, WithNothingToFollowItCommandsNothing)
{
  auto & mpc = make();
  mpc.update(nav_state_);
  EXPECT_FALSE(nav_state_.has("cmd_vel"));

  nav_state_.set("path", straight_path(3.0));
  mpc.update(nav_state_);
  EXPECT_FALSE(nav_state_.has("cmd_vel")) << "a path, but no robot pose";

  easynav::NavState only_pose;
  only_pose.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  mpc.update(only_pose);
  EXPECT_FALSE(only_pose.has("cmd_vel")) << "a robot pose, but no path";
}

TEST_F(MpcUpdateTest, AnEmptyPathStopsWithACommandOfItsCycle)
{
  auto & mpc = make();
  nav_state_.set("path", nav_msgs::msg::Path());
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  mpc.update(nav_state_);
  ASSERT_TRUE(nav_state_.has("cmd_vel"));
  const auto cmd = nav_state_.get<TwistStamped>("cmd_vel");
  EXPECT_TRUE(is_zero(cmd.twist));
  EXPECT_EQ(easynav::to_ns(cmd.header.stamp), mpc.stamp());
  EXPECT_EQ(cmd.header.frame_id, easynav::get_tf_info().robot_frame);
}

TEST_F(MpcUpdateTest, FollowsAPathAheadWithCommandsStampedByTheirCycles)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  std::int64_t last_stamp = 0;
  double fastest = 0.0;
  for (int i = 0; i < 20; ++i) {
    mpc.update(nav_state_);
    const auto cmd = nav_state_.get<TwistStamped>("cmd_vel");
    EXPECT_EQ(easynav::to_ns(cmd.header.stamp), mpc.stamp());
    EXPECT_GT(mpc.stamp(), last_stamp) << "a new command in every cycle";
    last_stamp = mpc.stamp();
    EXPECT_GE(cmd.twist.linear.x, 0.0);
    EXPECT_NEAR(cmd.twist.angular.z, 0.0, 1e-3) << "the path is straight ahead";
    EXPECT_DOUBLE_EQ(cmd.twist.linear.y, 0.0);
    EXPECT_DOUBLE_EQ(cmd.twist.linear.z, 0.0);
    EXPECT_LE(cmd.twist.linear.x, owner_.limits.max_linear_vel + 1e-6);
    fastest = std::max(fastest, cmd.twist.linear.x);
    EXPECT_EQ(mpc.last_result().status, easynav::mpc::QPStatus::Solved);
    EXPECT_GT(mpc.last_result().variables, 0);
  }
  EXPECT_GT(fastest, 0.0);
}

TEST_F(MpcUpdateTest, TheFramesOfItsCommandAreThoseOfTheCycle)
{
  auto & mpc = make();
  nav_state_.set("path", nav_msgs::msg::Path());
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  easynav::TFInfo tf_info;
  tf_info.tf_prefix = "robot7";
  easynav::set_tf_info(tf_info);
  mpc.update(nav_state_);
  EXPECT_EQ(
    nav_state_.get<TwistStamped>("cmd_vel").header.frame_id,
    "robot7/" + easynav::TFInfo().robot_frame);
}

TEST_F(MpcUpdateTest, IdleStopsAndActiveMoves)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));

  nav_state_.set("navigation_state", easynav::GoalManager::State::ACTIVE);
  for (int i = 0; i < 5; ++i) {
    mpc.update(nav_state_);
  }
  EXPECT_GT(command(nav_state_).linear.x, 0.0);

  nav_state_.set("navigation_state", easynav::GoalManager::State::IDLE);
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));

  // And it starts over when there is a goal again
  nav_state_.set("navigation_state", easynav::GoalManager::State::ACTIVE);
  for (int i = 0; i < 5; ++i) {
    mpc.update(nav_state_);
  }
  EXPECT_GT(command(nav_state_).linear.x, 0.0);
}

TEST_F(MpcUpdateTest, APathThatGoesAndComesBackIsFollowedAgain)
{
  auto & mpc = make();
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  for (int round = 0; round < 3; ++round) {
    nav_state_.set("path", straight_path(5.0));
    for (int i = 0; i < 5; ++i) {
      mpc.update(nav_state_);
    }
    EXPECT_GT(command(nav_state_).linear.x, 0.0) << "round " << round;
    nav_state_.set("path", nav_msgs::msg::Path());
    mpc.update(nav_state_);
    EXPECT_TRUE(is_zero(command(nav_state_))) << "round " << round;
  }
}

TEST_F(MpcUpdateTest, ARobotPoseThatIsNotFiniteStops)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(5.0));
  for (const double bad : {kNaN, std::numeric_limits<double>::infinity()}) {
    auto pose = robot_at(0.0, 0.0, 0.0);
    pose.pose.pose.position.x = bad;
    nav_state_.set("robot_pose", pose);
    mpc.update(nav_state_);
    EXPECT_TRUE(is_zero(command(nav_state_))) << "x = " << bad;

    pose = robot_at(0.0, 0.0, 0.0);
    pose.pose.pose.orientation.w = bad;
    nav_state_.set("robot_pose", pose);
    mpc.update(nav_state_);
    EXPECT_TRUE(is_finite(command(nav_state_))) << "w = " << bad;
  }
  // And a twist that is not finite is no velocity
  make(Parameters().set("mpc.use_odometry_velocity", true));
  auto pose = robot_at(0.0, 0.0, 0.0);
  pose.twist.twist.linear.x = kNaN;
  nav_state_.set("robot_pose", pose);
  for (int i = 0; i < 3; ++i) {
    mpc_->update(nav_state_);
    EXPECT_TRUE(is_finite(command(nav_state_)));
  }
}

TEST_F(MpcUpdateTest, PosesOfThePathThatAreNotFiniteAreLeftOut)
{
  auto & mpc = make();
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  auto path = straight_path(5.0);
  for (std::size_t i = 3; i < path.poses.size() - 1; i += 4) {
    path.poses[i].pose.position.y = kNaN;
  }
  nav_state_.set("path", path);
  for (int i = 0; i < 10; ++i) {
    mpc.update(nav_state_);
    ASSERT_TRUE(is_finite(command(nav_state_)));
  }
  EXPECT_GT(command(nav_state_).linear.x, 0.0) << "it follows the others";

  // None left: nothing to follow
  for (auto & pose : path.poses) {
    pose.pose.position.x = kNaN;
  }
  nav_state_.set("path", path);
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));
}

TEST_F(MpcUpdateTest, APathOfOnePoseFarAwayIsNoPath)
{
  auto & mpc = make();
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  nav_msgs::msg::Path path;
  path.poses.resize(1);
  path.poses[0].pose.position.x = 3.0;
  path.poses[0].pose.orientation.w = 1.0;
  nav_state_.set("path", path);
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));
}

TEST_F(MpcUpdateTest, AtTheGoalItTurnsToItsHeadingAndStops)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(2.0));

  // There, one radian off the heading of the goal: it turns towards it, in place
  nav_state_.set("robot_pose", robot_at(2.0, 0.05, 1.0));
  mpc.update(nav_state_);
  auto cmd = command(nav_state_);
  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular.z, -1.0) << "gain 1, within the angular limit of 1 rad/s";

  // Pushed a little out of the tolerance while it turns: it goes on turning
  nav_state_.set("robot_pose", robot_at(2.3, 0.0, 0.5));
  mpc.update(nav_state_);
  cmd = command(nav_state_);
  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular.z, -0.5);

  // Aligned: stopped
  nav_state_.set("robot_pose", robot_at(2.0, 0.0, 0.1));
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));
}

TEST_F(MpcUpdateTest, AGoalWithoutHeadingAsksForNoTurn)
{
  auto & mpc = make();
  auto path = straight_path(2.0);
  path.poses.back().pose.orientation = geometry_msgs::msg::Quaternion();
  path.poses.back().pose.orientation.w = 0.0;
  nav_state_.set("path", path);
  nav_state_.set("robot_pose", robot_at(2.0, 0.0, 2.0));
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));
}

TEST_F(MpcUpdateTest, ACarAtTheGoalDoesNotTurnInPlace)
{
  owner_.limits.min_turning_radius = 2.0;
  auto & mpc = make(Parameters().set("mpc.motion_model", "ackermann"));
  nav_state_.set("path", straight_path(2.0));
  nav_state_.set("robot_pose", robot_at(2.0, 0.0, 1.0));
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));
}

TEST_F(MpcUpdateTest, TheGoalToleranceOfTheNavStateOnlyTightensItsOwn)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(2.0));
  nav_state_.set("robot_pose", robot_at(1.9, 0.0, 0.0));  // 0.1 m short: within its 0.2 m
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));

  nav_state_.set("goal_tolerance.position", 0.02);
  for (int i = 0; i < 5; ++i) {
    mpc.update(nav_state_);
  }
  EXPECT_GT(command(nav_state_).linear.x, 0.0) << "not there yet for a goal this strict";

  nav_state_.set("goal_tolerance.position", 5.0);
  nav_state_.set("robot_pose", robot_at(1.0, 0.0, 0.0));
  for (int i = 0; i < 5; ++i) {
    mpc.update(nav_state_);
  }
  EXPECT_GT(command(nav_state_).linear.x, 0.0) << "a looser one does not stop it a metre short";

  // One that is no number is as if there were none
  nav_state_.set("goal_tolerance.position", kNaN);
  nav_state_.set("goal_tolerance.yaw", kNaN);
  nav_state_.set("robot_pose", robot_at(1.9, 0.0, 0.0));
  mpc.update(nav_state_);
  EXPECT_TRUE(is_zero(command(nav_state_)));
}

TEST_F(MpcUpdateTest, ADifferentialRobotFacingAwayTurnsInPlaceFirst)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 2.5));
  mpc.update(nav_state_);
  const auto cmd = command(nav_state_);
  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular.z, -owner_.limits.max_angular_vel) << "the short way round";
  EXPECT_EQ(mpc.last_result().variables, 0) << "without solving";
}

TEST_F(MpcUpdateTest, AnOmnidirectionalRobotMovesSidewaysAndADroneClimbs)
{
  owner_.limits.max_vertical_vel = 1.0;
  {
    auto & mpc = make(Parameters().set("mpc.motion_model", "omni"));
    auto path = straight_path(4.0);
    for (auto & pose : path.poses) {
      std::swap(pose.pose.position.x, pose.pose.position.y);  // along y
    }
    nav_state_.set("path", path);
    nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
    for (int i = 0; i < 10; ++i) {
      mpc.update(nav_state_);
    }
    EXPECT_GT(command(nav_state_).linear.y, 0.05);
    EXPECT_DOUBLE_EQ(command(nav_state_).linear.z, 0.0);
  }
  {
    auto & mpc = make(Parameters().set("mpc.motion_model", "aerial"));
    auto path = straight_path(4.0);
    for (auto & pose : path.poses) {
      pose.pose.position.z = pose.pose.position.x;  // climbing at 45 degrees
    }
    nav_state_.set("path", path);
    nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
    for (int i = 0; i < 10; ++i) {
      mpc.update(nav_state_);
    }
    EXPECT_GT(command(nav_state_).linear.x, 0.05);
    EXPECT_GT(command(nav_state_).linear.z, 0.05);
    EXPECT_LE(command(nav_state_).linear.z, 1.0 + 1e-6);
  }
}

TEST_F(MpcUpdateTest, AValueOfAnotherTypeInTheNavStateStopsTheRobot)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  for (int i = 0; i < 5; ++i) {
    mpc.update(nav_state_);
  }
  ASSERT_GT(command(nav_state_).linear.x, 0.0);

  easynav::NavState broken;
  broken.set("path", std::string("not a path"));
  broken.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  {
    LogCapture log;
    mpc.update(broken);
    EXPECT_EQ(log.count({"update_rt()", "mpc"}, "ERROR"), 1u);
  }
  ASSERT_TRUE(broken.has("cmd_vel"));
  EXPECT_TRUE(is_zero(command(broken)));
  EXPECT_EQ(easynav::to_ns(broken.get<TwistStamped>("cmd_vel").header.stamp), mpc.stamp());

  // And it goes on with what makes sense
  for (int i = 0; i < 5; ++i) {
    mpc.update(nav_state_);
  }
  EXPECT_GT(command(nav_state_).linear.x, 0.0);
}

TEST_F(MpcUpdateTest, ItPublishesItsHorizonOnlyForWhoLooks)
{
  auto & mpc = make(Parameters().set("mpc.horizon_steps", 15));
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  mpc.update(nav_state_);
  mpc.update(nav_state_);

  auto predicted = viewer_.connect<nav_msgs::msg::Path>("/controller_node/mpc/predicted");
  EXPECT_EQ(predicted.get(), nullptr) << "nothing was published while nobody looked";
  EXPECT_EQ(mpc.predicted().readers(), 1u);
  EXPECT_EQ(mpc.reference().readers(), 0u);

  mpc.update(nav_state_);
  const auto * path = predicted.get();
  ASSERT_NE(path, nullptr);
  EXPECT_EQ(path->header.frame_id, easynav::get_tf_info().map_frame);
  EXPECT_EQ(easynav::to_ns(path->header.stamp), mpc.stamp());
  ASSERT_EQ(path->poses.size(), 16u) << "the pose now and one per step";
  EXPECT_NEAR(path->poses.front().pose.position.x, 0.0, 1e-9);
  for (std::size_t i = 1; i < path->poses.size(); ++i) {
    EXPECT_EQ(path->poses[i].header.frame_id, path->header.frame_id);
    EXPECT_GE(path->poses[i].pose.position.x, path->poses[i - 1].pose.position.x - 1e-6);
    EXPECT_NEAR(path->poses[i].pose.position.y, 0.0, 1e-3);
    EXPECT_NEAR(easynav::get_yaw(path->poses[i].pose.orientation), 0.0, 1e-3);
  }
  EXPECT_GT(path->poses.back().pose.position.x, 0.0);

  // The reference too, once somebody looks at it
  auto reference = viewer_.connect<nav_msgs::msg::Path>("/controller_node/mpc/reference");
  EXPECT_EQ(reference.get(), nullptr);
  mpc.update(nav_state_);
  const auto * ref = reference.get();
  ASSERT_NE(ref, nullptr);
  EXPECT_EQ(easynav::to_ns(ref->header.stamp), mpc.stamp());
  EXPECT_GE(ref->poses.size(), 15u);
  EXPECT_LE(ref->poses.size(), 16u);
  EXPECT_TRUE(predicted.updated()) << "and the prediction of this cycle with it";
}

TEST_F(MpcUpdateTest, NothingOfTheHorizonIsPublishedWhenItDoesNotSolve)
{
  auto & mpc = make();
  auto predicted = viewer_.connect<nav_msgs::msg::Path>("/controller_node/mpc/predicted");
  nav_state_.set("path", nav_msgs::msg::Path());
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  mpc.update(nav_state_);
  nav_state_.set("path", straight_path(2.0));
  nav_state_.set("robot_pose", robot_at(2.0, 0.0, 0.0));  // at the goal
  mpc.update(nav_state_);
  EXPECT_EQ(predicted.get(), nullptr);
}

TEST_F(MpcUpdateTest, AHorizonThatDoesNotFitIsNotPublishedAndTheRobotIsStillCommanded)
{
  auto & mpc = make();
  auto predicted = viewer_.connect<nav_msgs::msg::Path>("/controller_node/mpc/predicted");
  auto reference = viewer_.connect<nav_msgs::msg::Path>("/controller_node/mpc/reference");
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));

  // Frames with names no deployment has: every pose carries one
  easynav::TFInfo tf_info;
  tf_info.map_frame = std::string(2000, 'm');
  easynav::set_tf_info(tf_info);
  {
    LogCapture log;
    for (int i = 0; i < 5; ++i) {
      mpc.update(nav_state_);
    }
    EXPECT_EQ(log.count({"mpc", "poses not published"}), 1u) << "said, but not in every cycle";
    EXPECT_EQ(log.count({}, "ERROR"), 0u);
  }
  EXPECT_EQ(predicted.get(), nullptr);
  EXPECT_EQ(reference.get(), nullptr);
  EXPECT_GT(command(nav_state_).linear.x, 0.0);

  // With the usual ones it is published again
  easynav::set_tf_info(easynav::TFInfo());
  mpc.update(nav_state_);
  EXPECT_NE(predicted.get(), nullptr);
  EXPECT_NE(reference.get(), nullptr);
}

TEST_F(MpcUpdateTest, TheLongestHorizonFitsInItsOutputs)
{
  auto & mpc = make(Parameters().set("mpc.horizon_steps", 500).set("mpc.dt", 0.02));
  auto predicted = viewer_.connect<nav_msgs::msg::Path>(
    "/controller_node/mpc/predicted", crom::Options::with_capacity(1024 * 1024));
  auto reference = viewer_.connect<nav_msgs::msg::Path>(
    "/controller_node/mpc/reference", crom::Options::with_capacity(1024 * 1024));
  easynav::TFInfo tf_info;
  tf_info.tf_prefix = "a_fleet_of_robots/robot_number_seventeen";
  easynav::set_tf_info(tf_info);
  nav_state_.set("path", straight_path(20.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  LogCapture log;
  mpc.update(nav_state_);
  EXPECT_EQ(log.count({"not published"}), 0u);
  ASSERT_NE(predicted.get(), nullptr);
  EXPECT_EQ(predicted.get()->poses.size(), 501u);
  ASSERT_NE(reference.get(), nullptr);
}

TEST_F(MpcUpdateTest, ObstaclesArePublishedOnlyForWhoLooks)
{
  auto & mpc = make();
  robot_at_origin();
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  nav_state_.set("points", wall(easynav::get_tf_info().map_frame, node_->now_ns(), 24));
  mpc.update(nav_state_);
  EXPECT_EQ(mpc.obstacles(), 24u) << "avoided, looked at or not";

  auto cloud = viewer_.connect<sensor_msgs::msg::PointCloud2>("/controller_node/mpc/obstacles");
  EXPECT_EQ(cloud.get(), nullptr) << "nothing was published while nobody looked";
  mpc.update(nav_state_);
  ASSERT_NE(cloud.get(), nullptr);
  EXPECT_EQ(cloud.get()->width * cloud.get()->height, 24u);
  EXPECT_EQ(cloud.get()->header.frame_id, easynav::get_tf_info().map_frame);
  EXPECT_EQ(easynav::to_ns(cloud.get()->header.stamp), mpc.stamp());
}

TEST_F(MpcUpdateTest, ObstaclesThatDoNotFitAreNotPublishedAndStillAvoided)
{
  auto & mpc = make(Parameters().set("mpc.obstacles_capacity", 1024));
  robot_at_origin();
  auto cloud = viewer_.connect<sensor_msgs::msg::PointCloud2>("/controller_node/mpc/obstacles");
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  const auto map_frame = easynav::get_tf_info().map_frame;

  nav_state_.set("points", wall(map_frame, node_->now_ns(), 96));  // 1.5 KiB of points
  {
    LogCapture log;
    for (int i = 0; i < 5; ++i) {
      mpc.update(nav_state_);
    }
    EXPECT_EQ(log.count({"mpc", "96 obstacle points not published", "obstacles_capacity"}), 1u);
    EXPECT_EQ(log.count({}, "ERROR"), 0u);
  }
  EXPECT_EQ(cloud.get(), nullptr);
  EXPECT_EQ(mpc.obstacles(), 96u);
  EXPECT_GT(command(nav_state_).linear.x, 0.0);

  // Fewer fit again
  nav_state_.set("points", wall(map_frame, node_->now_ns(), 12));
  mpc.update(nav_state_);
  ASSERT_NE(cloud.get(), nullptr);
  EXPECT_EQ(cloud.get()->width, 12u);
}

TEST_F(MpcUpdateTest, APerceptionWhoseFrameIsNotKnownIsLeftOut)
{
  auto & mpc = make();
  auto cloud = viewer_.connect<sensor_msgs::msg::PointCloud2>("/controller_node/mpc/obstacles");
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  const auto tf_info = easynav::get_tf_info();

  // Nobody said where the robot is yet: the points cannot be told from its own body
  nav_state_.set("points", wall(tf_info.map_frame, node_->now_ns(), 24));
  for (int i = 0; i < 3; ++i) {
    mpc.update(nav_state_);
  }
  EXPECT_EQ(mpc.obstacles(), 0u);
  ASSERT_NE(cloud.get(), nullptr) << "an empty cloud says there are none";
  EXPECT_EQ(cloud.get()->width, 0u);
  EXPECT_TRUE(cloud.get()->data.empty());
  EXPECT_GT(command(nav_state_).linear.x, 0.0) << "and the path is still followed";

  // Once it is known they are obstacles; those of a sensor nobody placed, never
  robot_at_origin();
  nav_state_.set("ghost", wall("a_sensor_nobody_placed", node_->now_ns(), 24));
  mpc.update(nav_state_);
  EXPECT_EQ(mpc.obstacles(), 24u);
  EXPECT_EQ(cloud.get()->width, 24u);
}

TEST_F(MpcUpdateTest, PointsThatAreNoObstaclesAreLeftOut)
{
  auto & mpc = make();
  robot_at_origin();
  nav_state_.set("path", straight_path(5.0));
  nav_state_.set("robot_pose", robot_at(0.0, 0.0, 0.0));
  const auto tf_info = easynav::get_tf_info();

  easynav::PointPerception perception;
  perception.frame_id = tf_info.map_frame;
  perception.stamp = node_->now_ns();
  perception.valid = true;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  perception.data.push_back(pcl::PointXYZ(nan, 1.0f, 0.3f));
  perception.data.push_back(pcl::PointXYZ(1.0f, inf, 0.3f));
  perception.data.push_back(pcl::PointXYZ(1.0f, 1.0f, nan));
  perception.data.push_back(pcl::PointXYZ(0.25f, 0.0f, 0.3f));   // its own body
  perception.data.push_back(pcl::PointXYZ(1.0f, 1.5f, 0.02f));   // the floor
  perception.data.push_back(pcl::PointXYZ(1.0f, 1.5f, 2.0f));    // above it
  perception.data.push_back(pcl::PointXYZ(500.0f, 0.0f, 0.3f));  // too far to matter
  perception.data.push_back(pcl::PointXYZ(2.0f, 1.5f, 0.3f));    // the only obstacle
  nav_state_.set("points", perception);
  mpc.update(nav_state_);
  EXPECT_EQ(mpc.obstacles(), 1u);
  EXPECT_TRUE(is_finite(command(nav_state_)));

  // An empty perception, and one that is not valid, are none
  easynav::PointPerception empty;
  empty.frame_id = tf_info.map_frame;
  empty.valid = true;
  nav_state_.set("points", empty);
  mpc.update(nav_state_);
  EXPECT_EQ(mpc.obstacles(), 0u);
  perception.valid = false;
  nav_state_.set("points", perception);
  mpc.update(nav_state_);
  EXPECT_EQ(mpc.obstacles(), 0u);
}

TEST_F(MpcUpdateTest, ObstaclesAreSeenWhereTheFramesSayTheSensorIs)
{
  auto & mpc = make();
  nav_state_.set("path", straight_path(5.0));
  // The robot at (1, 2) looking along +y, and a sensor 0.2 m ahead of its frame
  const auto tf_info = easynav::get_tf_info();
  nav_state_.set("robot_pose", robot_at(1.0, 2.0, M_PI / 2.0));
  mpc.get_rt_tf().set_static(
    tf_info.map_frame, tf_info.robot_frame, crom::Transform::from_xy_yaw(1.0, 2.0, M_PI / 2.0));
  mpc.get_rt_tf().set_static(
    tf_info.robot_frame, "laser", crom::Transform::from_translation(0.2, 0.0, 0.3));
  auto cloud = viewer_.connect<sensor_msgs::msg::PointCloud2>("/controller_node/mpc/obstacles");

  easynav::PointPerception perception;
  perception.frame_id = "laser";
  perception.stamp = node_->now_ns();
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(1.0f, 0.5f, 0.0f));  // ahead, to its left
  nav_state_.set("points", perception);
  mpc.update(nav_state_);
  ASSERT_EQ(mpc.obstacles(), 1u);
  ASSERT_NE(cloud.get(), nullptr);
  ASSERT_EQ(cloud.get()->data.size(), 16u);
  float point[3];
  std::memcpy(point, cloud.get()->data.data(), sizeof(point));
  // In the robot: (1.2, 0.5, 0.3); turned 90 degrees and moved to (1, 2): (0.5, 3.2, 0.3)
  EXPECT_NEAR(point[0], 0.5, 1e-5);
  EXPECT_NEAR(point[1], 3.2, 1e-5);
  EXPECT_NEAR(point[2], 0.3, 1e-5);
}

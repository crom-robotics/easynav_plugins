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
/// \brief SafeRetreatRecovery: which way it moves away from an obstacle, and when it ends.

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_diagnostic_recovery/mitigations/SafeRetreatRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;

namespace
{

using Points = std::vector<std::array<float, 3>>;

// A point this far, at this bearing (deg) from the front of the robot.
std::array<float, 3> at_bearing(double distance, double degrees)
{
  const double bearing = degrees * M_PI / 180.0;
  return {static_cast<float>(distance * std::cos(bearing)),
    static_cast<float>(distance * std::sin(bearing)), 0.0f};
}

class SafeRetreatRecoveryTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry());
  }

  // A mitigation "retreat" with these parameters. Robot radius 0.3, height 0.5 by default.
  easynav::SafeRetreatRecovery & make(const Parameters & parameters = Parameters())
  {
    nodes_.push_back(
      std::make_unique<crom::Component>(
        "recovery_node_" + std::to_string(nodes_.size()), "/", parameters.arguments()));
    mitigations_.push_back(std::make_unique<easynav::SafeRetreatRecovery>());
    mitigations_.back()->initialize(*nodes_.back(), "retreat");
    return *mitigations_.back();
  }

  // One cycle in which the only sensor sees these points, in the frame of the robot.
  RecoveryStatus cycle(easynav::SafeRetreatRecovery & mitigation, const Points & points)
  {
    test_.perceptions.clear();
    test_.add_points("base_link", points);
    return mitigation.internal_cycle(test_.situation);
  }

  // The linear speed last commanded.
  double vx() const
  {
    return test_.actions.commands.empty() ? std::nan("") :
           test_.actions.commands.back().twist.linear.x;
  }

  // How many reports have this text.
  int reported(const std::string & text, std::uint8_t level) const
  {
    int count = 0;
    for (const auto & told : test_.actions.reports) {
      count += (told.text == text && told.level == level && told.name == "retreat") ? 1 : 0;
    }
    return count;
  }

  easynav::testing::Domain domain_;
  crom::Component tf_node_ {"tf_node", "/", Parameters().arguments()};
  recovery_testing::TestSituation test_ {tf_node_};
  std::vector<std::unique_ptr<crom::Component>> nodes_;
  std::vector<std::unique_ptr<easynav::SafeRetreatRecovery>> mitigations_;
};

}  // namespace

TEST_F(SafeRetreatRecoveryTest, ItCommandsTheRobot)
{
  EXPECT_TRUE(make().requires_control());
}

TEST_F(SafeRetreatRecoveryTest, ItHandlesOnlyErrorsOfObstacleProximity)
{
  auto & mitigation = make();
  const std::string id = "obstacle_proximity";
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, id)));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::STALE, id)));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::WARN, id)));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::OK, id)));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "")));
  // The name of the diagnostic does not matter.
  EXPECT_FALSE(mitigation.can_handle(status_of("obstacle_proximity", DiagnosticStatus::ERROR)));
}

TEST_F(SafeRetreatRecoveryTest, WhenItStartsItSaysSo)
{
  auto & mitigation = make();
  mitigation.internal_start(test_.at(3.0));
  ASSERT_EQ(test_.actions.reports.size(), 1u);
  EXPECT_EQ(test_.actions.reports[0].level, Log::WARN);
  EXPECT_EQ(test_.actions.reports[0].name, "retreat");
  EXPECT_EQ(
    test_.actions.reports[0].text,
    "SafeRetreatRecovery [retreat]: retreating from a too-close obstacle");
  EXPECT_EQ(test_.actions.reports[0].stamp, recovery_testing::at(3.0));
  EXPECT_TRUE(test_.actions.commands.empty()) << "it commands in its cycles";
}

TEST_F(SafeRetreatRecoveryTest, ItRetreatsBackwardWhileTheObstacleIsAheadAndClose)
{
  auto & mitigation = make();
  test_.at(7.5);
  // Ahead, well within the default safe distance. Not even started: the first cycle chooses.
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  const auto & cmd = test_.actions.commands[0];
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, -0.15);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
  EXPECT_EQ(cmd.header.frame_id, "base_link");
  EXPECT_EQ(easynav::to_time(cmd.header.stamp), recovery_testing::at(7.5));
  EXPECT_EQ(
    reported("SafeRetreatRecovery [retreat]: moving backward away from the obstacle", Log::WARN),
    1);
}

TEST_F(SafeRetreatRecoveryTest, ItSucceedsStoppedOnceFarEnough)
{
  auto & mitigation = make();
  EXPECT_EQ(cycle(mitigation, {{5.0f, 0.0f, 0.0f}}), RecoveryStatus::SUCCEEDED);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  EXPECT_TRUE(test_.actions.reports.empty());
}

TEST_F(SafeRetreatRecoveryTest, WithoutPerceptionItFailsStopped)
{
  // Blind: the obstacle may still be there; another mitigation must take over.
  auto & mitigation = make();
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::FAILED);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  EXPECT_EQ(
    reported("SafeRetreatRecovery [retreat]: no perception, cannot retreat safely", Log::ERROR),
    1);

  // A sensor with no data yet is no perception either.
  test_.add_points("base_link", {{0.2f, 0.0f, 0.0f}}, false);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.1)), RecoveryStatus::FAILED);
  EXPECT_EQ(test_.actions.commands.size(), 2u);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(SafeRetreatRecoveryTest, ItFailsIfPerceptionIsLostWhileRetreating)
{
  auto & mitigation = make();
  mitigation.internal_start(test_.at(0.0));
  ASSERT_EQ(cycle(mitigation, {{0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  test_.perceptions.clear();
  EXPECT_EQ(mitigation.internal_cycle(test_.at(0.1)), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(SafeRetreatRecoveryTest, ItSucceedsWhenTheSceneIsClear)
{
  // Perceiving, nothing in range.
  auto & mitigation = make();
  EXPECT_EQ(cycle(mitigation, {}), RecoveryStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(SafeRetreatRecoveryTest, ItIgnoresTheGround)
{
  // A 3D lidar sees the ground right in front of the robot: not an obstacle to retreat from.
  auto & mitigation = make(Parameters().set("retreat.z_min_filter", 0.25));
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, 0.0f}}), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, 0.125f}}), RecoveryStatus::SUCCEEDED);
  // At the limit it is an obstacle.
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, 0.25f}}), RecoveryStatus::RUNNING);
  EXPECT_LT(vx(), 0.0);
}

TEST_F(SafeRetreatRecoveryTest, ByDefaultThePointsAtTheHeightOfTheRobotFrameAreObstacles)
{
  auto & mitigation = make();
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, -0.01f}}), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
}

TEST_F(SafeRetreatRecoveryTest, ItIgnoresWhatIsAboveTheRobot)
{
  auto & mitigation = make();
  // The default height of the robot is 0.5 m.
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, 0.75f}}), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(cycle(mitigation, {{0.2f, 0.0f, 0.5f}}), RecoveryStatus::RUNNING) << "at the limit";

  easynav::RobotGeometryRegistry::getInstance()->set_geometry(
    easynav::RobotGeometry(0.3, 0.3, 1.0));
  auto & tall = make();
  EXPECT_EQ(cycle(tall, {{0.2f, 0.0f, 0.75f}}), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(tall, {{0.2f, 0.0f, 1.25f}}), RecoveryStatus::SUCCEEDED);
}

TEST_F(SafeRetreatRecoveryTest, TheSpeedOfTheRetreatIsAParameter)
{
  auto & mitigation = make(Parameters().set("retreat.retreat_speed", 0.4));
  ASSERT_EQ(cycle(mitigation, {{0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), -0.4);
  mitigation.internal_start(test_.situation);
  ASSERT_EQ(cycle(mitigation, {{-0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.4);
}

TEST_F(SafeRetreatRecoveryTest, TheSafeDistanceIsAParameterAndReachingItIsEnough)
{
  auto & mitigation = make(Parameters().set("retreat.safe_distance", 0.5));
  EXPECT_EQ(cycle(mitigation, {{0.4990f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, {{0.5f, 0.0f, 0.0f}}), RecoveryStatus::SUCCEEDED) << "exactly at it";
  // By default it is 0.6 m.
  auto & usual = make();
  EXPECT_EQ(cycle(usual, {{0.59f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(usual, {{0.61f, 0.0f, 0.0f}}), RecoveryStatus::SUCCEEDED);
  // The distance is to the point, wherever it is.
  auto & other = make(Parameters().set("retreat.safe_distance", 0.5));
  EXPECT_EQ(cycle(other, {{0.3f, 0.4f, 0.0f}}), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(cycle(other, {{0.3f, 0.39f, 0.0f}}), RecoveryStatus::RUNNING);
}

TEST_F(SafeRetreatRecoveryTest, TheClearanceItNeedsIsAParameterAndHavingItIsEnough)
{
  easynav::RobotGeometryRegistry::getInstance()->set_geometry(
    easynav::RobotGeometry(0.25, 0.25, 0.5));
  // Nearest ahead at 0.3 m: backward. Behind, a point 0.5 m away leaves 0.25 m free.
  auto & exact = make(Parameters().set("retreat.min_clearance", 0.25));
  EXPECT_EQ(cycle(exact, {{0.3f, 0.0f, 0.0f}, {-0.5f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_LT(vx(), 0.0);
  auto & more = make(Parameters().set("retreat.min_clearance", 0.26));
  EXPECT_EQ(cycle(more, {{0.3f, 0.0f, 0.0f}, {-0.5f, 0.0f, 0.0f}}), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  // By default 0.05 m are enough.
  auto & usual = make();
  EXPECT_EQ(cycle(usual, {{0.27f, 0.0f, 0.0f}, {-0.31f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  auto & tight = make();
  EXPECT_EQ(cycle(tight, {{0.27f, 0.0f, 0.0f}, {-0.29f, 0.0f, 0.0f}}), RecoveryStatus::FAILED);
}

TEST_F(SafeRetreatRecoveryTest, TheCorridorIsAsWideAsTheRobot)
{
  // 0.35 m to the side, 0.2 m behind: in the way of a robot of radius 0.4, not of one of 0.3.
  const Points points {{0.3f, 0.0f, 0.0f}, {-0.2f, 0.35f, 0.0f}};
  auto & narrow = make();
  EXPECT_EQ(cycle(narrow, points), RecoveryStatus::RUNNING);
  EXPECT_LT(vx(), 0.0);
  easynav::RobotGeometryRegistry::getInstance()->set_geometry(
    easynav::RobotGeometry(0.4, 0.4, 0.5));
  auto & wide = make();
  EXPECT_EQ(cycle(wide, points), RecoveryStatus::FAILED);
}

// ---------------------------------------------------------------------------------------
// The direction. Robot radius 0.3; min_clearance 0.05.

namespace
{

class SafeRetreatDirectionTest : public SafeRetreatRecoveryTest
{
protected:
  void SetUp() override
  {
    SafeRetreatRecoveryTest::SetUp();
    mitigation_ = &make();
    mitigation_->internal_start(test_.at(0.0));
  }

  RecoveryStatus cycle(const Points & points)
  {
    return SafeRetreatRecoveryTest::cycle(*mitigation_, points);
  }

  easynav::SafeRetreatRecovery * mitigation_ {nullptr};
};

}  // namespace

TEST_F(SafeRetreatDirectionTest, AnObstacleBehindMakesItMoveForward)
{
  EXPECT_EQ(cycle({{-0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.15);
  EXPECT_EQ(
    reported("SafeRetreatRecovery [retreat]: moving forward away from the obstacle", Log::WARN),
    1);
}

TEST_F(SafeRetreatDirectionTest, AnObstacleBesideMakesItMoveForward)
{
  // The case seen in simulation: 0.36 m away, to the right and slightly behind.
  const float x = static_cast<float>(0.36 * std::cos(-1.71));
  const float y = static_cast<float>(0.36 * std::sin(-1.71));
  EXPECT_EQ(cycle({{x, y, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_GT(vx(), 0.0);
}

TEST_F(SafeRetreatDirectionTest, AnObstacleBesideAndAWallAheadMakeItMoveBackward)
{
  EXPECT_EQ(cycle({{0.0f, -0.36f, 0.0f}, {0.32f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_LT(vx(), 0.0) << "forward is not clear, backward is";
}

TEST_F(SafeRetreatDirectionTest, AnObstacleAheadWithTheWayBackBlockedFails)
{
  EXPECT_EQ(cycle({{0.32f, 0.0f, 0.0f}, {-0.34f, 0.0f, 0.0f}}), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0) << "stopped";
  EXPECT_EQ(
    reported(
      "SafeRetreatRecovery [retreat]: no clear way away from the obstacle (bearing=0.000000 rad)",
      Log::ERROR), 1);
}

TEST_F(SafeRetreatDirectionTest, AnObstacleBehindWithTheWayForwardBlockedFails)
{
  // Not beside: moving backward would approach the nearest obstacle.
  EXPECT_EQ(cycle({{-0.32f, 0.0f, 0.0f}, {0.34f, 0.0f, 0.0f}}), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  EXPECT_EQ(
    reported(
      "SafeRetreatRecovery [retreat]: no clear way away from the obstacle (bearing=3.141593 rad)",
      Log::ERROR), 1);
}

TEST_F(SafeRetreatDirectionTest, PointsOutsideTheCorridorDoNotBlockTheWay)
{
  // Beside the robot, ahead: not in the corridor it sweeps moving forward.
  EXPECT_EQ(cycle({{-0.35f, 0.0f, 0.0f}, {0.32f, 0.31f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_GT(vx(), 0.0);
}

TEST_F(SafeRetreatDirectionTest, TheDirectionIsKeptDuringTheEpisode)
{
  ASSERT_EQ(cycle({{-0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  ASSERT_GT(vx(), 0.0);
  // The nearest obstacle is now ahead-ish but outside the corridor: it keeps moving forward.
  EXPECT_EQ(cycle({{0.1f, 0.4f, 0.0f}, {-0.45f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_GT(vx(), 0.0);
  EXPECT_EQ(
    reported("SafeRetreatRecovery [retreat]: moving forward away from the obstacle", Log::WARN),
    1) << "the direction is told once, when it is chosen";
}

TEST_F(SafeRetreatDirectionTest, ItStopsWhenTheWayGetsBlocked)
{
  ASSERT_EQ(cycle({{-0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle({{-0.4f, 0.0f, 0.0f}, {0.33f, 0.0f, 0.0f}}), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  EXPECT_EQ(
    reported("SafeRetreatRecovery [retreat]: the way is blocked, stopping", Log::ERROR), 1);
}

TEST_F(SafeRetreatDirectionTest, ANewEpisodeChoosesAgain)
{
  ASSERT_EQ(cycle({{-0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  ASSERT_GT(vx(), 0.0);
  mitigation_->internal_start(test_.at(1.0));
  EXPECT_EQ(cycle({{0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_LT(vx(), 0.0);
}

TEST_F(SafeRetreatDirectionTest, ItSucceedsOnceFarEnough)
{
  ASSERT_EQ(cycle({{-0.35f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle({{-0.65f, 0.0f, 0.0f}}), RecoveryStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(SafeRetreatDirectionTest, ItCommandsInEveryCycleUntilItIsFarEnough)
{
  // The obstacle ahead gets farther as the robot backs away.
  std::size_t cycles = 0;
  for (const float x : {0.35f, 0.4f, 0.45f, 0.5f, 0.55f, 0.59f}) {
    test_.at(0.1 * static_cast<double>(cycles));
    ASSERT_EQ(cycle({{x, 0.0f, 0.0f}}), RecoveryStatus::RUNNING) << x;
    ASSERT_EQ(test_.actions.commands.size(), ++cycles);
    EXPECT_DOUBLE_EQ(vx(), -0.15);
    EXPECT_EQ(
      easynav::to_time(test_.actions.commands.back().header.stamp), test_.situation.now);
  }
  EXPECT_EQ(cycle({{0.61f, 0.0f, 0.0f}}), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(test_.actions.commands.size(), cycles + 1);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  // What it told: that it started, and which way it went.
  EXPECT_EQ(test_.actions.reports.size(), 2u);
}

TEST_F(SafeRetreatDirectionTest, AnObstacleExactlyBesideMakesItMoveBackwardIfItCan)
{
  // Its bearing is pi/2 as a double, whose cosine is just above zero: taken as ahead.
  EXPECT_EQ(cycle({{0.0f, 0.36f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_LT(vx(), 0.0);
}

TEST_F(SafeRetreatDirectionTest, OnlyAnObstacleRoughlyBesideLetsItTryTheOtherWay)
{
  // The nearest obstacle is 0.36 m away, outside the corridor; farther, one right behind
  // and one right ahead, each too near for a clearance of 0.2 m.
  auto & mitigation = make(Parameters().set("retreat.min_clearance", 0.2));
  const std::array<float, 3> behind {-0.4f, 0.0f, 0.0f};
  const std::array<float, 3> ahead {0.4f, 0.0f, 0.0f};
  auto first_cycle = [&](const Points & points) {
      mitigation.internal_start(test_.situation);
      return SafeRetreatRecoveryTest::cycle(mitigation, points);
    };

  // Ahead of the side (59 deg): backward or nothing.
  EXPECT_EQ(first_cycle({at_bearing(0.36, 59.0), behind}), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  // Beside, a bit ahead (61 deg): backward first, forward if it cannot.
  EXPECT_EQ(first_cycle({at_bearing(0.36, 61.0)}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), -0.15);
  EXPECT_EQ(first_cycle({at_bearing(0.36, 61.0), behind}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.15);
  // Beside, a bit behind (119 deg): forward first, backward if it cannot.
  EXPECT_EQ(first_cycle({at_bearing(0.36, 119.0)}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.15);
  EXPECT_EQ(first_cycle({at_bearing(0.36, 119.0), ahead}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), -0.15);
  // Behind the side (121 deg): forward or nothing.
  EXPECT_EQ(first_cycle({at_bearing(0.36, 121.0), ahead}), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  // Beside with no way clear: nothing. And the same on the other side of the robot.
  EXPECT_EQ(first_cycle({at_bearing(0.36, 90.0), ahead, behind}), RecoveryStatus::FAILED);
  EXPECT_EQ(first_cycle({at_bearing(0.36, -61.0), behind}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.15);
  EXPECT_EQ(first_cycle({at_bearing(0.36, -119.0), ahead}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), -0.15);
}

TEST_F(SafeRetreatDirectionTest, AfterFailingItCanBeStartedAgain)
{
  ASSERT_EQ(cycle({{0.32f, 0.0f, 0.0f}, {-0.34f, 0.0f, 0.0f}}), RecoveryStatus::FAILED);
  mitigation_->internal_stop(test_.at(1.0));
  // The way back is clear now.
  mitigation_->internal_start(test_.at(2.0));
  EXPECT_EQ(cycle({{0.32f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), -0.15);
  EXPECT_EQ(cycle({{0.7f, 0.0f, 0.0f}}), RecoveryStatus::SUCCEEDED);
  mitigation_->internal_stop(test_.at(3.0));
  // And again, the other way.
  mitigation_->internal_start(test_.at(4.0));
  EXPECT_EQ(cycle({{-0.32f, 0.0f, 0.0f}}), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.15);
  EXPECT_EQ(
    reported("SafeRetreatRecovery [retreat]: retreating from a too-close obstacle", Log::WARN),
    3);
}

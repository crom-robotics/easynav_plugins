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
/// \brief The evaluator of a robot stopped too close to an obstacle: what "stopped" is, how
/// long it must last, and which points are obstacles.

#include <cmath>
#include <string>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/evaluators/ObstacleTooCloseEvaluator.hpp"

#include "EvaluatorTest.hpp"

using evaluator_testing::DiagnosticStatus;
using evaluator_testing::Parameters;

namespace
{

class ObstacleTooCloseEvaluatorTest
  : public evaluator_testing::EvaluatorTest<easynav::ObstacleTooCloseEvaluator>
{
protected:
  // How the robot moves (it is at the origin: the points are in its frame).
  void set_speed(double vx, double wz = 0.0, double vy = 0.0)
  {
    crom::nav_msgs::msg::Odometry pose;
    pose.header.stamp = easynav::to_stamp(test_->now());
    pose.pose.pose.orientation.w = 1.0;
    pose.twist.twist.linear.x = vx;
    pose.twist.twist.linear.y = vy;
    pose.twist.twist.angular.z = wz;
    test_->state().view("localizer_node").set("robot_pose", pose);
  }

  // The only thing the sensors see: a point there.
  void set_obstacle(float x, float y, float z = 0.0)
  {
    test_->clear_points();
    test_->add_points("base_link", {{x, y, z}});
  }

  // Without waiting for "stopped" to be confirmed.
  static Parameters at_once() {return Parameters().set("eval.debounce_duration", 0.0);}
};

class ObstacleTooCloseManagerTest : public recovery_testing::ManagerTest {};

}  // namespace

TEST_F(ObstacleTooCloseEvaluatorTest, OkWithoutRobotPose)
{
  start(at_once());
  set_obstacle(0.1, 0.0);
  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no obstacle too close");
  EXPECT_EQ(status.hardware_id, "obstacle_proximity");
  EXPECT_TRUE(status.values.empty());
}

TEST_F(ObstacleTooCloseEvaluatorTest, OkWhileStillMovingEvenIfObstacleIsClose)
{
  // Compound condition: it must not fire while the robot is still moving (e.g. the safety
  // reflex is still braking).
  start(at_once());
  set_speed(0.5);
  set_obstacle(0.1, 0.0);  // Very close
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "still moving");
  EXPECT_EQ(status.hardware_id, "obstacle_proximity");
  status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << "however long";
  EXPECT_EQ(status.message, "still moving");
}

TEST_F(ObstacleTooCloseEvaluatorTest, OkWhenStoppedButNoObstacleNearby)
{
  start();
  set_speed(0.0);
  set_obstacle(5.0, 0.0);  // Far away
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::OK);
  const auto status = update(10.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no obstacle too close");
  EXPECT_TRUE(status.values.empty());
}

TEST_F(ObstacleTooCloseEvaluatorTest, ErrorWhenStoppedTooCloseToAnObstacle)
{
  // No debounce: one sample is "stopped" already. The window has its own tests below.
  start(at_once());
  set_speed(0.0);
  set_obstacle(0.2, 0.0);  // Well within the default safe_distance

  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.hardware_id, "obstacle_proximity");
  EXPECT_EQ(status.message, "stopped too close to an obstacle");
  ASSERT_EQ(status.values.size(), 2u);
  EXPECT_EQ(status.values[0].key, "distance");
  EXPECT_NEAR(std::stod(status.values[0].value), 0.2, 1e-3);
  EXPECT_EQ(status.values[1].key, "bearing");
  EXPECT_NEAR(std::stod(status.values[1].value), 0.0, 1e-3);
}

TEST_F(ObstacleTooCloseEvaluatorTest, ItSaysHowFarAndWhichWayTheObstacleIs)
{
  start(at_once());
  set_speed(0.0);
  struct Case
  {
    float x, y;
    double distance, bearing;
  };
  for (const auto & c : {Case{-0.3, 0.0, 0.3, M_PI}, Case{0.0, 0.4, 0.4, M_PI_2},
      Case{0.0, -0.4, 0.4, -M_PI_2}, Case{0.3, 0.3, std::sqrt(0.18), M_PI_4}})
  {
    set_obstacle(c.x, c.y);
    const auto status = update(1.0);
    ASSERT_EQ(status.level, DiagnosticStatus::ERROR) << c.x << ", " << c.y;
    ASSERT_EQ(status.values.size(), 2u);
    double distance = 0.0;
    double bearing = 0.0;
    EXPECT_TRUE(easynav_diagnostic_recovery::value_of(status, "distance", distance));
    EXPECT_TRUE(easynav_diagnostic_recovery::value_of(status, "bearing", bearing));
    EXPECT_NEAR(distance, c.distance, 1e-5) << c.x << ", " << c.y;
    EXPECT_NEAR(std::abs(bearing), std::abs(c.bearing), 1e-5) << c.x << ", " << c.y;
    if (c.x >= 0.0) {EXPECT_NEAR(bearing, c.bearing, 1e-5) << c.x << ", " << c.y;}
  }
}

TEST_F(ObstacleTooCloseEvaluatorTest, ByDefaultTooCloseIsNearerThanSixtyCentimetres)
{
  start(at_once());
  set_speed(0.0);
  set_obstacle(0.59, 0.0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::ERROR);
  set_obstacle(0.61, 0.0);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::OK);
  set_obstacle(0.0, -0.59);
  EXPECT_EQ(update(3.0).level, DiagnosticStatus::ERROR) << "in any direction";
}

TEST_F(ObstacleTooCloseEvaluatorTest, AnObstacleExactlyAtTheSafeDistanceIsNotTooClose)
{
  // 0.5 is held exactly by a float.
  start(at_once().set("eval.safe_distance", 0.5));
  set_speed(0.0);
  set_obstacle(0.5, 0.0);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no obstacle too close");
  set_obstacle(std::nextafter(0.5f, 0.0f), 0.0);
  status = update(2.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  // What was too close by default is not now.
  set_obstacle(0.55, 0.0);
  EXPECT_EQ(update(3.0).level, DiagnosticStatus::OK);
}

TEST_F(ObstacleTooCloseEvaluatorTest, WithoutPerceptionsNothingIsTooClose)
{
  start(at_once());
  set_speed(0.0);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no obstacle too close");

  // Nor with sensors that have no data yet, or that see nothing.
  test_->add_points("base_link", {{0.1, 0.0, 0.2}}, false);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::OK);
  test_->add_points("base_link", {});
  status = update(3.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_TRUE(status.values.empty());
}

TEST_F(ObstacleTooCloseEvaluatorTest, ASensorLeftWithoutDataIsNoObstacleAnyMore)
{
  // A perception stays in the navigation state for ever: what counts is whether it is valid.
  start(at_once());
  set_speed(0.0);
  test_->add_points("base_link", {{0.2, 0.0, 0.1}});
  ASSERT_EQ(update(1.0).level, DiagnosticStatus::ERROR);
  test_->clear_points();
  auto status = update(2.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no obstacle too close");
  EXPECT_TRUE(status.values.empty());
  test_->add_points("base_link", {{0.0, 0.3, 0.1}});
  status = update(3.0);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_NEAR(std::stod(status.values[0].value), 0.3, 1e-5);
}

TEST_F(ObstacleTooCloseEvaluatorTest, TheNearestPointOfAllTheSensorsCounts)
{
  start(at_once());
  set_speed(0.0);
  test_->add_points("base_link", {{3.0, 0.0, 0.1}, {2.0, 1.0, 0.1}});
  test_->add_points("base_link", {{0.1, 0.0, 0.1}}, false);  // Not valid: not seen
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::OK);

  test_->add_points("base_link", {{1.0, 0.0, 0.1}, {0.0, 0.25, 0.1}});
  const auto status = update(2.0);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR);
  double distance = 0.0;
  ASSERT_TRUE(easynav_diagnostic_recovery::value_of(status, "distance", distance));
  EXPECT_NEAR(distance, 0.25, 1e-6);
}

TEST_F(ObstacleTooCloseEvaluatorTest, IgnoresPointsOutsideTheRobotHeight)
{
  // The ground seen by a 3D lidar (below z_min_filter) and anything above the robot
  // (the height of robot_geometry) are not obstacles.
  start(at_once().set("eval.z_min_filter", 0.1));
  set_speed(0.0);
  set_obstacle(0.2, 0.0, 0.0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::OK) << "the ground";

  set_obstacle(0.2, 0.0, 3.0);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::OK) << "above the robot";

  set_obstacle(0.2, 0.0, 0.3);
  EXPECT_EQ(update(3.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ObstacleTooCloseEvaluatorTest, TheHeightsOfAnObstacleAtTheirExactLimits)
{
  // From z_min_filter to the height of the robot (0.5 m by default), both included.
  start(at_once().set("eval.z_min_filter", 0.25));
  set_speed(0.0);
  struct Case
  {
    float z;
    bool obstacle;
  };
  for (const auto & c : {Case{std::nextafter(0.25f, 0.0f), false}, Case{0.25f, true},
      Case{0.375f, true}, Case{0.5f, true}, Case{std::nextafter(0.5f, 1.0f), false}})
  {
    set_obstacle(0.2, 0.0, c.z);
    EXPECT_EQ(update(1.0).level, c.obstacle ? DiagnosticStatus::ERROR : DiagnosticStatus::OK)
      << c.z;
  }
}

TEST_F(ObstacleTooCloseEvaluatorTest, ByDefaultWhatIsAtTheHeightOfTheRobotFrameIsAnObstacle)
{
  // z_min_filter is 0 by default: a 2D laser at the height of the frame counts.
  start(at_once());
  set_speed(0.0);
  set_obstacle(0.2, 0.0, 0.0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::ERROR);
  set_obstacle(0.2, 0.0, -0.01f);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::OK) << "below it";
  set_obstacle(0.2, 0.0, 0.51f);
  EXPECT_EQ(update(3.0).level, DiagnosticStatus::OK) << "above the robot";
}

TEST_F(ObstacleTooCloseEvaluatorTest, TheHeightIsTheOneOfTheRobotGeometry)
{
  easynav::RobotGeometryRegistry::getInstance()->set_geometry(
    easynav::RobotGeometry(0.3, 0.3, 1.5), {"height"});
  start(at_once());
  set_speed(0.0);
  set_obstacle(0.2, 0.0, 1.0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::ERROR) << "under a robot this tall";
  set_obstacle(0.2, 0.0, 1.5);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::ERROR);
  set_obstacle(0.2, 0.0, 1.51f);
  EXPECT_EQ(update(3.0).level, DiagnosticStatus::OK);
}

TEST_F(ObstacleTooCloseEvaluatorTest, StoppedIsSlowerThanBothEpsilons)
{
  struct Case
  {
    double vx, vy, wz;
    bool stopped;
  };
  // By default 0.02 m/s and 0.05 rad/s.
  for (const auto & c : {Case{0.019, 0.0, 0.0, true}, Case{0.02, 0.0, 0.0, false},
      Case{-0.02, 0.0, 0.0, false}, Case{-0.019, 0.0, 0.0, true}, Case{0.0, 0.02, 0.0, false},
      Case{0.0, -0.019, 0.0, true}, Case{0.015, 0.015, 0.0, false}, Case{0.01, 0.01, 0.0, true},
      Case{0.0, 0.0, 0.049, true}, Case{0.0, 0.0, 0.05, false}, Case{0.0, 0.0, -0.05, false},
      Case{0.0, 0.0, -0.049, true}, Case{0.019, 0.0, 0.05, false}, Case{0.02, 0.0, 0.049, false},
      Case{0.019, 0.0, 0.049, true}})
  {
    start(at_once());
    set_speed(c.vx, c.wz, c.vy);
    set_obstacle(0.2, 0.0);
    const auto status = update(1.0);
    EXPECT_EQ(status.level, c.stopped ? DiagnosticStatus::ERROR : DiagnosticStatus::OK)
      << c.vx << ", " << c.vy << ", " << c.wz;
    EXPECT_EQ(status.message, c.stopped ? "stopped too close to an obstacle" : "still moving")
      << c.vx << ", " << c.vy << ", " << c.wz;
  }
}

TEST_F(ObstacleTooCloseEvaluatorTest, TheEpsilonsOfStoppedAreParameters)
{
  start(
    at_once().set("eval.linear_velocity_epsilon", 0.5)
    .set("eval.angular_velocity_epsilon", 0.25));
  set_obstacle(0.2, 0.0);
  set_speed(0.499, 0.249);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::ERROR) << "stopped enough";
  set_speed(0.5, 0.0);
  EXPECT_EQ(update(2.0).message, "still moving");
  set_speed(0.0, 0.25);
  EXPECT_EQ(update(3.0).message, "still moving");
  set_speed(0.0, 0.0);
  EXPECT_EQ(update(4.0).level, DiagnosticStatus::ERROR);
}

// ---------------------------------------------------------------------------------------
// The window of "stopped": it must last before it is trusted, so a single slow sample taken
// mid-brake (the real-time loop runs in parallel) is not taken for "already stopped".

TEST_F(ObstacleTooCloseEvaluatorTest, RemainsOkWithinDebounceWindowEvenIfObstacleIsClose)
{
  // By default 0.2 s: one sample right after stopping is no ERROR, however close.
  start();
  set_speed(0.0);
  set_obstacle(0.2, 0.0);
  auto status = update(10.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "recently stopped, confirming before evaluating proximity");
  EXPECT_EQ(status.hardware_id, "obstacle_proximity");
  EXPECT_TRUE(status.values.empty());
  status = update(10.19);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "recently stopped, confirming before evaluating proximity");
  EXPECT_EQ(update(10.21).level, DiagnosticStatus::ERROR);
}

TEST_F(ObstacleTooCloseEvaluatorTest, ErrorOnceDebounceWindowElapses)
{
  start(Parameters().set("eval.debounce_duration", 0.05));
  set_speed(0.0);
  set_obstacle(0.2, 0.0);
  ASSERT_EQ(update(1.0).level, DiagnosticStatus::OK);  // Starts the window
  const auto status = update(1.06);  // Past the 50 ms
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "stopped too close to an obstacle");
  EXPECT_EQ(update(5.0).level, DiagnosticStatus::ERROR) << "and while it lasts";
}

TEST_F(ObstacleTooCloseEvaluatorTest, TheWindowEndsExactlyAtItsDuration)
{
  start(Parameters().set("eval.debounce_duration", 0.5));
  set_speed(0.0);
  set_obstacle(0.2, 0.0);
  EXPECT_EQ(update(10.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(10.499).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(10.5).level, DiagnosticStatus::ERROR) << "stopped the whole duration";
}

TEST_F(ObstacleTooCloseEvaluatorTest, DebounceResetsIfRobotMovesAgain)
{
  start(Parameters().set("eval.debounce_duration", 0.05));
  set_obstacle(0.2, 0.0);

  // Stops, long enough for the window...
  set_speed(0.0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::OK);

  // ...but moves again before it is judged, which must start the window again.
  set_speed(0.5);
  EXPECT_EQ(update(1.06).message, "still moving");

  // Stops again 10 ms later: were the window not started again, this would be an ERROR.
  set_speed(0.0);
  const auto status = update(1.07);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "recently stopped, confirming before evaluating proximity");
  EXPECT_EQ(update(1.11).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(1.13).level, DiagnosticStatus::ERROR);
}

TEST_F(ObstacleTooCloseEvaluatorTest, WhileStoppedObstaclesComeAndGoWithoutAnotherWindow)
{
  start(Parameters().set("eval.debounce_duration", 0.5));
  set_speed(0.0);
  set_obstacle(5.0, 0.0);
  update(10.0);
  EXPECT_EQ(update(11.0).message, "no obstacle too close");

  // Somebody walks up to the stopped robot, leaves, and comes back.
  set_obstacle(0.3, 0.0);
  EXPECT_EQ(update(11.1).level, DiagnosticStatus::ERROR) << "it was stopped long ago";
  set_obstacle(5.0, 0.0);
  auto status = update(11.2);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_TRUE(status.values.empty());
  set_obstacle(0.0, 0.3);
  status = update(11.3);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.values.size(), 2u);
}

TEST_F(ObstacleTooCloseEvaluatorTest, AfterMovingAwayAndStoppingCloseAgainItTakesAnotherWindow)
{
  start(Parameters().set("eval.debounce_duration", 0.5));
  set_speed(0.0);
  set_obstacle(0.2, 0.0);
  update(10.0);
  ASSERT_EQ(update(10.5).level, DiagnosticStatus::ERROR);

  // A mitigation backs the robot away: fine while it moves.
  set_speed(-0.2);
  auto status = update(10.6);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "still moving");
  EXPECT_TRUE(status.values.empty());

  // Stopped, still too close.
  set_speed(0.0);
  set_obstacle(0.4, 0.0);
  EXPECT_EQ(update(12.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(12.25).level, DiagnosticStatus::OK);
  status = update(12.5);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_NEAR(std::stod(status.values[0].value), 0.4, 1e-3);
}

TEST_F(ObstacleTooCloseEvaluatorTest, ANegativeDebounceIsNoWindow)
{
  // Not refused, as in the reference.
  EXPECT_NO_THROW(start(Parameters().set("eval.debounce_duration", -1.0)));
  set_speed(0.0);
  set_obstacle(0.2, 0.0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ObstacleTooCloseEvaluatorTest, WhenTheTimeStartsAgainTheWindowStartsAgain)
{
  start(Parameters().set("eval.debounce_duration", 0.5));
  set_speed(0.0);
  set_obstacle(0.2, 0.0);
  update(100.0);
  ASSERT_EQ(update(100.5).level, DiagnosticStatus::ERROR);

  // A simulator or a recording started again: an earlier time.
  auto status = update(3.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "recently stopped, confirming before evaluating proximity");
  EXPECT_EQ(update(3.499).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(3.5).level, DiagnosticStatus::ERROR) << "half a second from the new time";

  // Also within a window.
  update(1.0);
  EXPECT_EQ(update(1.25).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(0.5).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(0.999).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ObstacleTooCloseManagerTest, TheManagerLoadsItAndItsDiagnosticReachesDiagnostics)
{
  start(
    evaluator_testing::manager_with(
      "obstacle_close", "easynav_diagnostic_recovery/ObstacleTooCloseEvaluator"));
  ASSERT_EQ(manager_->get_num_evaluators(), 1u);
  decide();
  const auto status = said("recovery_manager.obstacle_close");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->hardware_id, "obstacle_proximity");
  EXPECT_EQ(status->message, "no obstacle too close");
}

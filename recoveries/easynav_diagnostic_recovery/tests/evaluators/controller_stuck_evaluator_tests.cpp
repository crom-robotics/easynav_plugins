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
/// \brief The evaluator of a robot commanded to move that makes no progress: when it judges,
/// what it does with its window in each case it does not, and when it is an error.

#include <cmath>
#include <functional>
#include <string>

#include "gtest/gtest.h"

#include "easynav_core/SafetyChannel.hpp"
#include "easynav_diagnostic_recovery/evaluators/ControllerStuckEvaluator.hpp"

#include "EvaluatorTest.hpp"

using evaluator_testing::DiagnosticStatus;
using evaluator_testing::Parameters;
using evaluator_testing::status_of;

namespace
{

class ControllerStuckEvaluatorTest
  : public evaluator_testing::EvaluatorTest<easynav::ControllerStuckEvaluator>
{
protected:
  // A mission, a command to move and a robot that does not: all it takes to be stuck.
  void ready(const Parameters & parameters = Parameters())
  {
    start(parameters);
    test_->set_goals(1);
    test_->set_controller_command(0.3);
    test_->set_pose(1.0, 1.0);
  }

  void pause(bool paused) {test_->set_paused(paused);}

  // What a safety reflex says.
  void reflex(std::uint8_t level, const std::string & name = "recovery_manager.collision")
  {
    test_->say(status_of(name, level, "safety_reflex"));
  }
};

// A pause in what is expected (a reflex holding the robot, no mission, no command) must not
// count towards being stuck: once it ends, a full stuck_time_threshold window starts again.
class ControllerStuckFreshWindowTest : public ControllerStuckEvaluatorTest
{
protected:
  using Interruption = std::function<void (bool)>;

  // Robot not moving all along; \p interrupt(active) toggles the interruption. The window
  // starts at \p armed: the first update after it (11.1), or the last one of a stop (11.0).
  void check_fresh_window(const Interruption & interrupt, double armed = 11.1)
  {
    ready(Parameters().set("eval.stuck_time_threshold", 0.5));
    EXPECT_EQ(update(10.0).level, DiagnosticStatus::OK);  // Reference armed

    interrupt(true);
    EXPECT_EQ(update(10.1).level, DiagnosticStatus::OK);
    // Longer than the threshold
    ASSERT_EQ(update(11.0).level, DiagnosticStatus::OK);

    interrupt(false);
    EXPECT_EQ(update(11.1).level, DiagnosticStatus::OK)
      << "a fresh window, not the one armed before the interruption";
    EXPECT_EQ(update(armed + 0.49).level, DiagnosticStatus::OK);

    EXPECT_EQ(update(armed + 0.5).level, DiagnosticStatus::ERROR)
      << "still detected after a full window";
  }
};

class ControllerStuckManagerTest : public recovery_testing::ManagerTest {};

}  // namespace

TEST_F(ControllerStuckEvaluatorTest, OkWithoutActiveGoal)
{
  start();
  test_->set_controller_command(0.3);
  test_->set_pose(0.0, 0.0);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no active goal");
  EXPECT_EQ(status.hardware_id, "controller_stuck");

  // The same with a mission that has no goals left, however long.
  test_->set_goals(0);
  status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no active goal");
}

TEST_F(ControllerStuckEvaluatorTest, OkWhenControlOwnerIsNotController)
{
  ready();
  test_->set_control_owner("recovery:retreat");
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "a recovery mitigation owns control_owner");
  EXPECT_EQ(status.hardware_id, "controller_stuck");
  status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << "however long the mitigation takes";
}

TEST_F(ControllerStuckEvaluatorTest, OkWhenSafetyReflexIsIntervening)
{
  ready();
  reflex(DiagnosticStatus::WARN);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "a safety reflex is intervening");
  status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "a safety reflex is intervening");
}

TEST_F(ControllerStuckEvaluatorTest, AnyLevelOfAReflexButOkIsIntervening)
{
  for (const auto level : {DiagnosticStatus::WARN, DiagnosticStatus::ERROR,
      DiagnosticStatus::STALE})
  {
    ready();
    reflex(level);
    update(1.0);
    EXPECT_EQ(update(100.0).message, "a safety reflex is intervening") << static_cast<int>(level);
  }
}

TEST_F(ControllerStuckEvaluatorTest, OnlyDiagnosticsOfSafetyReflexesThatAreNotOkHoldIt)
{
  ready();
  // A reflex that is fine, and problems of others: none of them holds the robot.
  reflex(DiagnosticStatus::OK);
  test_->say(status_of("recovery_manager.no_path", DiagnosticStatus::ERROR, "planner"));
  test_->say(status_of("controller", DiagnosticStatus::WARN, ""));
  EXPECT_EQ(update(10.0).message, "making progress");
  EXPECT_EQ(update(12.0).level, DiagnosticStatus::ERROR);

  // One of several reflexes is enough, wherever it is in the table.
  reflex(DiagnosticStatus::OK, "recovery_manager.bumper");
  reflex(DiagnosticStatus::ERROR, "recovery_manager.cliff");
  const auto status = update(12.1);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "a safety reflex is intervening");
}

TEST_F(ControllerStuckEvaluatorTest, OkWhenNotCommandedToMove)
{
  ready();
  test_->set_controller_command(0.0);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "not commanded to move");
  status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "not commanded to move");
}

TEST_F(ControllerStuckEvaluatorTest, TurningInPlaceIsNotBeingCommandedToMove)
{
  ready();
  test_->set_controller_command(0.0, 0.0, 1.5);
  update(1.0);
  const auto status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "not commanded to move");
}

TEST_F(ControllerStuckEvaluatorTest, TheCommandedSpeedCountsFromItsThresholdInAnyDirection)
{
  struct Case
  {
    double vx, vy;
    bool commanded;
  };
  // By default 0.02 m/s.
  for (const auto & c : {Case{0.019, 0.0, false}, Case{0.02, 0.0, true}, Case{-0.02, 0.0, true},
      Case{0.0, 0.019, false}, Case{0.0, -0.02, true}, Case{0.015, 0.015, true},
      Case{0.01, 0.01, false}})
  {
    ready();
    test_->set_controller_command(c.vx, c.vy);
    update(10.0);
    const auto status = update(12.0);
    EXPECT_EQ(status.level, c.commanded ? DiagnosticStatus::ERROR : DiagnosticStatus::OK)
      << c.vx << ", " << c.vy;
    EXPECT_EQ(
      status.message,
      c.commanded ? "commanded to move but not making progress" : "not commanded to move")
      << c.vx << ", " << c.vy;
  }
}

TEST_F(ControllerStuckEvaluatorTest, TheVelocityThresholdIsAParameter)
{
  ready(Parameters().set("eval.linear_velocity_threshold", 0.5));
  test_->set_controller_command(0.499);
  update(10.0);
  EXPECT_EQ(update(12.0).message, "not commanded to move");
  test_->set_controller_command(0.5);
  EXPECT_EQ(update(12.1).message, "making progress");
  EXPECT_EQ(update(14.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(14.2).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, OkBeforeTheControllerCommandsAnything)
{
  start();
  test_->set_goals(1);
  test_->set_pose(1.0, 1.0);
  update(1.0);
  const auto status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no cmd_vel yet");
}

TEST_F(ControllerStuckEvaluatorTest, OkBeforeTheRobotPoseIsKnown)
{
  start();
  test_->set_goals(1);
  test_->set_controller_command(0.3);
  update(1.0);
  auto status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no robot_pose yet");

  // The window starts with the first pose.
  test_->set_pose(1.0, 1.0);
  status = update(100.1);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "making progress");
  EXPECT_EQ(update(102.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(102.2).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, ACommandOfTheControllerCountsHoweverOldItIs)
{
  ready();
  test_->at(1.0);
  test_->set_controller_command(0.3);  // Stamped at 1 s
  EXPECT_EQ(update(50.0).message, "making progress");
  EXPECT_EQ(update(52.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, OkWhileMakingProgress)
{
  ready(Parameters().set("eval.stuck_time_threshold", 0.05));
  double t = 1.0;
  for (double x = 0.0; x < 0.5; x += 0.2) {
    test_->set_pose(x, 0.0);
    const auto status = update(t);
    EXPECT_EQ(status.level, DiagnosticStatus::OK) << x;
    EXPECT_EQ(status.message, "making progress") << x;
    EXPECT_TRUE(status.values.empty());
    t += 0.06;
  }
}

TEST_F(ControllerStuckEvaluatorTest, ProgressIsMovingFurtherThanItsThresholdInAnyDirection)
{
  struct Case
  {
    double x, y;
    bool progress;
  };
  // By default 0.05 m, from (0, 0).
  for (const auto & c : {Case{0.05, 0.0, false}, Case{0.051, 0.0, true}, Case{-0.051, 0.0, true},
      Case{0.0, 0.05, false}, Case{0.0, -0.051, true}, Case{0.03, 0.03, false},
      Case{0.04, 0.04, true}})
  {
    ready();
    test_->set_pose(0.0, 0.0);
    update(10.0);
    test_->set_pose(c.x, c.y);
    EXPECT_EQ(update(12.0).level, c.progress ? DiagnosticStatus::OK : DiagnosticStatus::ERROR)
      << c.x << ", " << c.y;
  }
}

TEST_F(ControllerStuckEvaluatorTest, TheProgressThresholdIsAParameter)
{
  ready(Parameters().set("eval.progress_distance_threshold", 0.5));
  test_->set_pose(0.0, 0.0);
  update(10.0);
  test_->set_pose(0.5, 0.0);
  EXPECT_EQ(update(12.0).level, DiagnosticStatus::ERROR) << "half a metre is not further";
  test_->set_pose(0.51, 0.0);
  EXPECT_EQ(update(12.1).level, DiagnosticStatus::OK);
}

TEST_F(ControllerStuckEvaluatorTest, CreepingLessThanTheThresholdFromTheReferenceIsNotProgress)
{
  ready();
  test_->set_pose(0.0, 0.0);
  update(10.0);
  // Small steps that never leave the 5 cm around where the window started.
  test_->set_pose(0.02, 0.0);
  EXPECT_EQ(update(11.0).level, DiagnosticStatus::OK);
  test_->set_pose(0.04, 0.0);
  EXPECT_EQ(update(12.0).level, DiagnosticStatus::ERROR);
  // Leaving them is progress: the window starts there.
  test_->set_pose(0.06, 0.0);
  EXPECT_EQ(update(12.5).level, DiagnosticStatus::OK);
  test_->set_pose(0.1, 0.0);
  EXPECT_EQ(update(14.4).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(14.5).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, OkWhileNavigationPaused)
{
  ready(Parameters().set("eval.stuck_time_threshold", 0.05));
  pause(true);

  // Reference position established, still OK
  ASSERT_EQ(update(1.0).level, DiagnosticStatus::OK);

  // Long enough to be stuck if the reference were frozen, not re-armed.
  const auto status = update(1.06);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "navigation paused");
  EXPECT_EQ(status.hardware_id, "controller_stuck");
  EXPECT_EQ(update(500.0).level, DiagnosticStatus::OK);
}

TEST_F(ControllerStuckEvaluatorTest, OkImmediatelyAfterResumingFromPause)
{
  ready(Parameters().set("eval.stuck_time_threshold", 0.5));
  pause(true);
  update(1.0);  // Reference established while paused
  update(5.0);  // Still paused, long past the threshold

  // Resumed where it was: the last paused cycle re-armed the reference.
  pause(false);
  auto status = update(5.1);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "making progress");
  EXPECT_EQ(update(5.4).level, DiagnosticStatus::OK);

  // Still stuck half a second after the last paused cycle.
  status = update(5.5);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, APauseWhileStuckClearsItAndGivesAFullWindowAfter)
{
  ready();
  update(10.0);
  ASSERT_EQ(update(12.0).level, DiagnosticStatus::ERROR);
  pause(true);
  EXPECT_EQ(update(12.1).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(20.0).level, DiagnosticStatus::OK);
  pause(false);
  EXPECT_EQ(update(21.999).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(22.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, PausedWithoutAPoseTheWindowStartsWithTheFirstPose)
{
  start(Parameters().set("eval.stuck_time_threshold", 0.5));
  test_->set_goals(1);
  test_->set_controller_command(0.3);
  pause(true);
  EXPECT_EQ(update(1.0).message, "navigation paused");
  pause(false);
  test_->set_pose(1.0, 1.0);
  // Not compared with the time of the pause: the reference is armed now.
  EXPECT_EQ(update(10.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(10.4).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(10.5).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckFreshWindowTest, AfterAProtectiveStop)
{
  check_fresh_window([this](bool active) {test_->set_protective_stop(active);}, 11.0);
}

TEST_F(ControllerStuckFreshWindowTest, AfterLosingTheSafetyStatus)
{
  check_fresh_window([this](bool active) {test_->set_protective_stop(active, active);}, 11.0);
}

TEST_F(ControllerStuckEvaluatorTest, ReportsTheProtectiveStop)
{
  ready();
  test_->set_protective_stop(true);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "protective stop by the safety channel");
  // Paused too: the stop is what it says.
  pause(true);
  EXPECT_EQ(update(2.0).message, "protective stop by the safety channel");
  test_->set_protective_stop(false);
  EXPECT_EQ(update(3.0).message, "navigation paused");
}

TEST_F(ControllerStuckEvaluatorTest, ASpeedLimitDoesNotHideAStuckRobot)
{
  ready();
  easynav::SafetyChannelState state;
  state.max_linear_vel = 0.1;
  state.max_angular_vel = 0.1;
  test_->set_safety_channel(state);
  EXPECT_EQ(update(10.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(12.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, WhileAMitigationCommandsTheWindowIsFrozen)
{
  ready(Parameters().set("eval.stuck_time_threshold", 0.5));
  update(10.0);  // Reference armed
  test_->set_control_owner("recovery:advance");
  EXPECT_EQ(update(10.1).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(20.0).level, DiagnosticStatus::OK);

  // Back to the controller where it was: the mitigation moved nothing, the window went on.
  test_->set_control_owner("controller");
  const auto status = update(20.1);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "commanded to move but not making progress");
}

TEST_F(ControllerStuckEvaluatorTest, WhatAMitigationMovedTheRobotCountsAsProgress)
{
  ready(Parameters().set("eval.stuck_time_threshold", 0.5));
  update(10.0);
  test_->set_control_owner("recovery:advance");
  update(10.1);
  test_->set_pose(1.3, 1.0);
  update(20.0);

  test_->set_control_owner("controller");
  EXPECT_EQ(update(20.1).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(20.5).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(20.7).level, DiagnosticStatus::ERROR) << "a window from where it left it";
}

TEST_F(ControllerStuckEvaluatorTest, WhatIsCheckedFirstIsWhatItSays)
{
  // Paused, a mitigation in control, a reflex, no goals, no command: in that order.
  start();
  pause(true);
  test_->set_control_owner("recovery:advance");
  reflex(DiagnosticStatus::ERROR);
  EXPECT_EQ(update(1.0).message, "navigation paused");
  pause(false);
  EXPECT_EQ(update(2.0).message, "a recovery mitigation owns control_owner");
  test_->set_control_owner("controller");
  EXPECT_EQ(update(3.0).message, "a safety reflex is intervening");
  reflex(DiagnosticStatus::OK);
  EXPECT_EQ(update(4.0).message, "no active goal");
  test_->set_goals(1);
  EXPECT_EQ(update(5.0).message, "no cmd_vel yet");
  test_->set_controller_command(0.0);
  EXPECT_EQ(update(6.0).message, "not commanded to move");
  test_->set_controller_command(0.3);
  EXPECT_EQ(update(7.0).message, "no robot_pose yet");
  test_->set_pose(0.0, 0.0);
  EXPECT_EQ(update(8.0).message, "making progress");
  EXPECT_EQ(update(10.0).message, "commanded to move but not making progress");
}

TEST_F(ControllerStuckEvaluatorTest, ErrorAfterNotMovingLongEnough)
{
  ready(Parameters().set("eval.stuck_time_threshold", 0.05));

  // Establishes the reference position, still OK
  ASSERT_EQ(update(1.0).level, DiagnosticStatus::OK);

  const auto status = update(1.06);  // Same position, past the 50 ms: stuck
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.hardware_id, "controller_stuck");
  EXPECT_EQ(status.message, "commanded to move but not making progress");
  ASSERT_EQ(status.values.size(), 1u);
  EXPECT_EQ(status.values[0].key, "stuck_duration");
  EXPECT_NEAR(std::stod(status.values[0].value), 0.06, 1e-6);
}

TEST_F(ControllerStuckEvaluatorTest, ByDefaultItTakesTwoSecondsWithoutProgress)
{
  ready();
  EXPECT_EQ(update(10.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(11.0).level, DiagnosticStatus::OK);
  const auto before = update(11.999);
  EXPECT_EQ(before.level, DiagnosticStatus::OK);
  EXPECT_EQ(before.message, "making progress");
  EXPECT_TRUE(before.values.empty());
  EXPECT_EQ(update(12.0).level, DiagnosticStatus::ERROR) << "two whole seconds";
}

TEST_F(ControllerStuckEvaluatorTest, WithAZeroThresholdItIsStuckInTheSecondUpdate)
{
  ready(Parameters().set("eval.stuck_time_threshold", 0.0));
  EXPECT_EQ(update(10.0).level, DiagnosticStatus::OK) << "the one that arms the reference";
  EXPECT_EQ(update(10.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckEvaluatorTest, TheDurationItSaysGrowsWhileItLastsAndProgressClearsIt)
{
  ready();
  update(10.0);
  auto status = update(12.5);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR);
  ASSERT_EQ(status.values.size(), 1u);
  EXPECT_NEAR(std::stod(status.values[0].value), 2.5, 1e-6);
  status = update(30.0);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR);
  ASSERT_EQ(status.values.size(), 1u);
  EXPECT_NEAR(std::stod(status.values[0].value), 20.0, 1e-6);

  // It moves: fine, and a new window from there.
  test_->set_pose(1.5, 1.0);
  status = update(30.1);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "making progress");
  EXPECT_TRUE(status.values.empty());
  EXPECT_EQ(update(32.0).level, DiagnosticStatus::OK);

  // Stuck again there.
  status = update(32.2);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_NEAR(std::stod(status.values[0].value), 2.1, 1e-6);
}

TEST_F(ControllerStuckEvaluatorTest, WhenTheTimeStartsAgainTheWindowStartsAgain)
{
  ready();
  update(100.0);
  EXPECT_EQ(update(101.5).level, DiagnosticStatus::OK);

  // A simulator or a recording started again: an earlier time.
  auto status = update(5.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "making progress");
  EXPECT_EQ(update(6.999).level, DiagnosticStatus::OK);
  status = update(7.0);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR) << "two seconds from the new time";
  ASSERT_EQ(status.values.size(), 1u);
  EXPECT_NEAR(std::stod(status.values[0].value), 2.0, 1e-6);

  // Also when it was an error already.
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(2.999).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(3.0).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckFreshWindowTest, AfterASafetyReflexIntervened)
{
  check_fresh_window(
    [this](bool active) {
      reflex(active ? DiagnosticStatus::WARN : DiagnosticStatus::OK);
    });
}

TEST_F(ControllerStuckFreshWindowTest, AfterAPeriodWithoutMission)
{
  check_fresh_window([this](bool active) {test_->set_goals(active ? 0 : 1);});
}

TEST_F(ControllerStuckFreshWindowTest, AfterAPeriodWithoutCommand)
{
  check_fresh_window([this](bool active) {test_->set_controller_command(active ? 0.0 : 0.3);});
}

TEST_F(ControllerStuckFreshWindowTest, AfterAPause)
{
  // Re-armed in each paused cycle: the window counts from the last of them (11.0 s).
  ready(Parameters().set("eval.stuck_time_threshold", 0.5));
  update(10.0);
  pause(true);
  update(10.1);
  ASSERT_EQ(update(11.0).level, DiagnosticStatus::OK);
  pause(false);
  EXPECT_EQ(update(11.1).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(11.4).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(11.5).level, DiagnosticStatus::ERROR);
}

TEST_F(ControllerStuckManagerTest, TheManagerLoadsItAndItsDiagnosticReachesDiagnostics)
{
  start(
    evaluator_testing::manager_with(
      "controller_stuck", "easynav_diagnostic_recovery/ControllerStuckEvaluator"));
  ASSERT_EQ(manager_->get_num_evaluators(), 1u);
  decide();
  const auto status = said("recovery_manager.controller_stuck");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->hardware_id, "controller_stuck");
  EXPECT_EQ(status->message, "no active goal");
}

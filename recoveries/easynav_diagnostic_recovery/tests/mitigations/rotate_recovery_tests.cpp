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
/// \brief RotateRecovery: a turn in place once per episode, then a pause for the planner.

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/mitigations/RotateRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;

namespace
{

using Names = std::vector<std::string>;

class RotateRecoveryTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // A mitigation "rotate" with these parameters.
  easynav::RotateRecovery & make(const Parameters & parameters = Parameters())
  {
    nodes_.push_back(
      std::make_unique<crom::Component>(
        "recovery_node_" + std::to_string(nodes_.size()), "/", parameters.arguments()));
    mitigations_.push_back(std::make_unique<easynav::RotateRecovery>());
    mitigations_.back()->initialize(*nodes_.back(), "rotate");
    return *mitigations_.back();
  }

  // One that ends as soon as it has turned.
  easynav::RotateRecovery & make_no_settle(Parameters parameters = Parameters())
  {
    return make(parameters.set("rotate.settle_time", 0.0));
  }

  // The robot looks this way.
  void yaw(double angle) {test_.set_pose(0.0, 0.0, angle);}

  // Started at `seconds`, the robot looking this way.
  void start(easynav::RotateRecovery & mitigation, double seconds, double angle = 0.0)
  {
    test_.at(seconds);
    yaw(angle);
    mitigation.internal_start(test_.situation);
  }

  // A cycle at `seconds`, the robot looking this way.
  RecoveryStatus cycle(easynav::RotateRecovery & mitigation, double seconds, double angle)
  {
    test_.at(seconds);
    yaw(angle);
    return mitigation.internal_cycle(test_.situation);
  }

  // Turns a full turn in steps of 1.5 rad (crossing +-pi), a cycle every 0.125 s from
  // `seconds`: the status after it. The last cycle is at `seconds` + 0.625.
  RecoveryStatus full_turn(easynav::RotateRecovery & mitigation, double seconds)
  {
    RecoveryStatus status = RecoveryStatus::RUNNING;
    int step = 0;
    for (double a = 0.0; a <= 2.0 * M_PI + 1.5 && status == RecoveryStatus::RUNNING; a += 1.5) {
      status = cycle(mitigation, seconds + 0.125 * step++, std::remainder(a, 2.0 * M_PI));
      if (a + 1.5 <= 2.0 * M_PI) {EXPECT_EQ(status, RecoveryStatus::RUNNING) << a;}
    }
    EXPECT_EQ(step, 6);
    return status;
  }

  double wz() const
  {
    return test_.actions.commands.empty() ? std::nan("") :
           test_.actions.commands.back().twist.angular.z;
  }

  int reported(const std::string & text, std::uint8_t level) const
  {
    int count = 0;
    for (const auto & told : test_.actions.reports) {
      count += (told.text == text && told.level == level && told.name == "rotate") ? 1 : 0;
    }
    return count;
  }

  const std::string kTurning {
    "RotateRecovery [rotate]: no path, turning in place 360 deg to look around"};
  const std::string kEscalating {
    "RotateRecovery [rotate]: already turned in place, still no path: escalating"};

  easynav::testing::Domain domain_;
  recovery_testing::TestSituation test_;
  std::vector<std::unique_ptr<crom::Component>> nodes_;
  std::vector<std::unique_ptr<easynav::RotateRecovery>> mitigations_;
};

}  // namespace

TEST_F(RotateRecoveryTest, ItHandlesNoPathErrorsAndCommandsTheRobot)
{
  auto & mitigation = make();
  EXPECT_TRUE(mitigation.requires_control());
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::STALE, "planner")));
  // No path published yet.
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::WARN, "planner")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::OK, "planner")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "controller_stuck")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "")));
  EXPECT_FALSE(mitigation.can_handle(status_of("planner", DiagnosticStatus::ERROR)));
}

TEST_F(RotateRecoveryTest, WhatItHandlesIsAParameter)
{
  auto & custom = make(
    Parameters().set("rotate.hardware_ids", Names{"controller_stuck", "costmap"}));
  EXPECT_TRUE(custom.can_handle(status_of("x", DiagnosticStatus::ERROR, "controller_stuck")));
  EXPECT_TRUE(custom.can_handle(status_of("x", DiagnosticStatus::ERROR, "costmap")));
  EXPECT_FALSE(custom.can_handle(status_of("x", DiagnosticStatus::WARN, "costmap")));
  EXPECT_FALSE(custom.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
}

TEST_F(RotateRecoveryTest, WhenItStartsItSaysHowMuchItWillTurn)
{
  auto & mitigation = make();
  start(mitigation, 3.0);
  ASSERT_EQ(test_.actions.reports.size(), 1u);
  EXPECT_EQ(test_.actions.reports[0].level, Log::WARN);
  EXPECT_EQ(test_.actions.reports[0].name, "rotate");
  EXPECT_EQ(test_.actions.reports[0].text, kTurning);
  EXPECT_EQ(test_.actions.reports[0].stamp, recovery_testing::at(3.0));
  EXPECT_TRUE(test_.actions.commands.empty());

  auto & half = make(Parameters().set("rotate.angle", -M_PI));
  start(half, 3.0);
  EXPECT_EQ(
    test_.actions.reports.back().text,
    "RotateRecovery [rotate]: no path, turning in place 180 deg to look around");
}

TEST_F(RotateRecoveryTest, ItTurnsAFullTurnThenStandsStillAndSucceeds)
{
  auto & mitigation = make();
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.125, 0.0), RecoveryStatus::RUNNING);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  const auto & cmd = test_.actions.commands[0];
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.5);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_EQ(cmd.header.frame_id, "base_link");
  EXPECT_EQ(easynav::to_time(cmd.header.stamp), recovery_testing::at(0.125));

  // Through +-pi: the turned angle accumulates. Turned at 0.875 s: now standing still.
  EXPECT_EQ(full_turn(mitigation, 0.25), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  EXPECT_EQ(test_.actions.commands.size(), 7u) << "a command in every cycle";
  EXPECT_EQ(cycle(mitigation, 1.0, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  // The 2 s of settle_time, exactly.
  EXPECT_EQ(cycle(mitigation, 2.75, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  EXPECT_EQ(cycle(mitigation, 2.875, 0.0), RecoveryStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  EXPECT_EQ(test_.actions.commands.size(), 10u);
  EXPECT_EQ(test_.actions.reports.size(), 1u) << "only that it started";
}

TEST_F(RotateRecoveryTest, HowLongItStandsStillIsAParameter)
{
  auto & mitigation = make(Parameters().set("rotate.settle_time", 0.5));
  start(mitigation, 0.0);
  ASSERT_EQ(full_turn(mitigation, 0.0), RecoveryStatus::RUNNING);  // Turned at 0.625 s.
  EXPECT_EQ(cycle(mitigation, 1.0, 0.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 1.125, 0.0), RecoveryStatus::SUCCEEDED);
}

TEST_F(RotateRecoveryTest, WhileItStandsStillNeitherTheTurnNorItsTimeoutCount)
{
  auto & mitigation = make(
    Parameters().set("rotate.settle_time", 10.0).set("rotate.timeout", 5.0));
  start(mitigation, 0.0);
  ASSERT_EQ(full_turn(mitigation, 0.0), RecoveryStatus::RUNNING);
  // Longer than the timeout of the turn, and the robot pushed around meanwhile.
  EXPECT_EQ(cycle(mitigation, 9.0, 2.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  // Without a pose it still stands and waits.
  test_.situation.robot_pose = nullptr;
  EXPECT_EQ(mitigation.internal_cycle(test_.at(10.0)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(10.625)), RecoveryStatus::SUCCEEDED);
}

TEST_F(RotateRecoveryTest, ANegativeAngleTurnsClockwiseAndWithNoSettleItSucceedsAtOnce)
{
  auto & mitigation = make(
    Parameters().set("rotate.angle", -M_PI).set("rotate.angular_speed", 0.8)
    .set("rotate.settle_time", 0.0));
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.1, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), -0.8);
  EXPECT_EQ(cycle(mitigation, 0.2, -2.0), RecoveryStatus::RUNNING);
  // -3.38 rad: past half a turn, across -pi.
  EXPECT_EQ(cycle(mitigation, 0.3, 2.9), RecoveryStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
}

TEST_F(RotateRecoveryTest, TheSpeedIsItsAbsoluteValueTheAngleGivesTheDirection)
{
  auto & mitigation = make(Parameters().set("rotate.angular_speed", -0.8));
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.1, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.8);
  auto & clockwise = make(
    Parameters().set("rotate.angular_speed", -0.8).set("rotate.angle", -1.0));
  start(clockwise, 0.0);
  EXPECT_EQ(cycle(clockwise, 0.1, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), -0.8);
}

TEST_F(RotateRecoveryTest, TheAngleIsReachedWhenTheRobotHasTurnedThatMuch)
{
  auto & mitigation = make_no_settle(Parameters().set("rotate.angle", 1.0));
  start(mitigation, 0.0, 2.0);
  EXPECT_EQ(cycle(mitigation, 0.1, 2.99), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
  EXPECT_EQ(cycle(mitigation, 0.2, 3.01), RecoveryStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
}

TEST_F(RotateRecoveryTest, WhatCountsIsHowMuchTheRobotMovedWhicheverWay)
{
  auto & mitigation = make_no_settle(Parameters().set("rotate.angle", 1.0));
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.1, 0.3), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 0.2, 0.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 0.3, 0.3), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 0.4, 0.0), RecoveryStatus::SUCCEEDED) << "0.3 rad, four times";
}

TEST_F(RotateRecoveryTest, ItTurnsOncePerEpisodeThenEscalates)
{
  auto & mitigation = make_no_settle();
  start(mitigation, 0.0);
  EXPECT_EQ(full_turn(mitigation, 0.0), RecoveryStatus::SUCCEEDED);
  mitigation.internal_stop(test_.at(1.0));
  // Still no path right after: the turn did not help, give way to the next mitigation.
  start(mitigation, 1.5);
  EXPECT_EQ(reported(kEscalating, Log::WARN), 1);
  EXPECT_EQ(reported(kTurning, Log::WARN), 1) << "it does not say it turns again";
  EXPECT_EQ(cycle(mitigation, 1.625, 0.0), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  mitigation.internal_stop(test_.at(1.625));
  start(mitigation, 2.0);
  EXPECT_EQ(cycle(mitigation, 2.125, 0.0), RecoveryStatus::FAILED);
  EXPECT_EQ(reported(kEscalating, Log::WARN), 2);
}

TEST_F(RotateRecoveryTest, ALongGapStartsANewEpisode)
{
  auto & mitigation = make_no_settle();
  start(mitigation, 0.0);
  ASSERT_EQ(full_turn(mitigation, 0.0), RecoveryStatus::SUCCEEDED);
  mitigation.internal_stop(test_.at(1.0));
  // Exactly the 30 s of episode_gap: still the same episode.
  start(mitigation, 31.0);
  EXPECT_EQ(cycle(mitigation, 31.0, 0.0), RecoveryStatus::FAILED);

  auto & other = make_no_settle();
  start(other, 0.0);
  ASSERT_EQ(full_turn(other, 0.0), RecoveryStatus::SUCCEEDED);
  other.internal_stop(test_.at(1.0));
  start(other, 31.125);
  EXPECT_EQ(cycle(other, 31.25, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
  EXPECT_EQ(reported(kTurning, Log::WARN), 3);
}

TEST_F(RotateRecoveryTest, TheGapIsAParameterAndCountsFromTheLastStopWhateverItsResult)
{
  auto & mitigation = make_no_settle(Parameters().set("rotate.episode_gap", 2.0));
  start(mitigation, 0.0);
  ASSERT_EQ(full_turn(mitigation, 0.0), RecoveryStatus::SUCCEEDED);
  mitigation.internal_stop(test_.at(1.0));
  // Coming back again and again keeps the episode going, however long since the turn.
  for (const double t : {3.0, 5.0, 7.0}) {
    start(mitigation, t);
    EXPECT_EQ(cycle(mitigation, t, 0.0), RecoveryStatus::FAILED) << t;
    mitigation.internal_stop(test_.at(t));
  }
  start(mitigation, 9.125);
  EXPECT_EQ(cycle(mitigation, 9.25, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
}

TEST_F(RotateRecoveryTest, ItFailsIfTheRobotDoesNotTurnInTime)
{
  auto & mitigation = make(Parameters().set("rotate.timeout", 5.0));
  start(mitigation, 10.0, 1.0);
  EXPECT_EQ(cycle(mitigation, 10.125, 1.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 14.875, 1.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
  // Blocked: never turned.
  EXPECT_EQ(cycle(mitigation, 15.0, 1.0), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  EXPECT_EQ(
    reported(
      "RotateRecovery [rotate]: could not turn in 5 s (turned 0 deg): escalating", Log::ERROR),
    1);
  mitigation.internal_stop(test_.at(15.0));
  // And it does not try again in this episode.
  start(mitigation, 16.0, 1.0);
  EXPECT_EQ(cycle(mitigation, 16.125, 1.0), RecoveryStatus::FAILED);
  EXPECT_EQ(reported(kEscalating, Log::WARN), 1);
}

TEST_F(RotateRecoveryTest, WhenItGivesUpItSaysHowMuchItTurned)
{
  auto & mitigation = make(Parameters().set("rotate.timeout", 5.0));
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 1.0, 1.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 5.0, 1.0), RecoveryStatus::FAILED);
  EXPECT_EQ(
    reported(
      "RotateRecovery [rotate]: could not turn in 5 s (turned 57 deg): escalating", Log::ERROR),
    1);
}

TEST_F(RotateRecoveryTest, HavingTurnedComesBeforeTheTimeout)
{
  auto & mitigation = make_no_settle(
    Parameters().set("rotate.timeout", 5.0).set("rotate.angle", 1.0));
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 5.0, 1.5), RecoveryStatus::SUCCEEDED);
}

TEST_F(RotateRecoveryTest, ByDefaultTheTimeoutIsTwiceTheTimeOfTheTurnPlusFiveSeconds)
{
  // A full turn at 0.5 rad/s: 12.57 s; twice plus 5: 30.13 s.
  auto & mitigation = make();
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 30.0, 0.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 30.25, 0.0), RecoveryStatus::FAILED);
  EXPECT_EQ(
    reported(
      "RotateRecovery [rotate]: could not turn in 30 s (turned 0 deg): escalating", Log::ERROR),
    1);

  // Half a turn at 1 rad/s: 3.14 s; twice plus 5: 11.28 s. So is it with a timeout below 0.
  for (const double timeout : {0.0, -3.0}) {
    auto & half = make(
      Parameters().set("rotate.angle", -M_PI).set("rotate.angular_speed", 1.0)
      .set("rotate.timeout", timeout));
    start(half, 0.0);
    EXPECT_EQ(cycle(half, 11.25, 0.0), RecoveryStatus::RUNNING) << timeout;
    EXPECT_EQ(cycle(half, 11.5, 0.0), RecoveryStatus::FAILED) << timeout;
  }
}

TEST_F(RotateRecoveryTest, InvalidParametersFallBackToTheDefaults)
{
  easynav::testing::LogCapture log;
  auto & mitigation = make(
    Parameters().set("rotate.angle", 0.0).set("rotate.angular_speed", 0.0)
    .set("rotate.settle_time", 0.0));
  EXPECT_EQ(log.count({"[rotate] angular_speed must be non-zero: using 0.5 rad/s"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"[rotate] angle must be non-zero: using a full turn"}, "WARN"), 1u);
  start(mitigation, 0.0);
  EXPECT_EQ(reported(kTurning, Log::WARN), 1);
  EXPECT_EQ(cycle(mitigation, 0.125, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
  EXPECT_EQ(full_turn(mitigation, 0.25), RecoveryStatus::SUCCEEDED);  // A full turn.
}

TEST_F(RotateRecoveryTest, InfiniteParametersFallBackToo)
{
  const double inf = std::numeric_limits<double>::infinity();
  easynav::testing::LogCapture log;
  auto & mitigation = make(
    Parameters().set("rotate.angle", inf).set("rotate.angular_speed", inf)
    .set("rotate.settle_time", -1.0).set("rotate.timeout", inf));
  EXPECT_EQ(log.count({"[rotate] angular_speed must be non-zero"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"[rotate] angle must be non-zero"}, "WARN"), 1u);
  start(mitigation, 0.0);
  EXPECT_EQ(reported(kTurning, Log::WARN), 1);
  EXPECT_EQ(cycle(mitigation, 0.125, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
  // A negative settle time is none: done as soon as it has turned.
  EXPECT_EQ(full_turn(mitigation, 0.25), RecoveryStatus::SUCCEEDED);

  // An infinite timeout is the default one, of 30.13 s; minus infinity is no angle either.
  auto & blocked = make(
    Parameters().set("rotate.angle", -inf).set("rotate.angular_speed", -inf)
    .set("rotate.timeout", inf));
  start(blocked, 0.0);
  EXPECT_EQ(cycle(blocked, 30.0, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5) << "a full turn, counterclockwise";
  EXPECT_EQ(cycle(blocked, 30.25, 0.0), RecoveryStatus::FAILED);
}

TEST_F(RotateRecoveryTest, AParameterThatIsNotANumberIsRefused)
{
  // CROM does not take NaN as the value of a parameter: the mitigation never sees one.
  for (const std::string name : {"angle", "angular_speed", "settle_time", "timeout",
      "episode_gap"})
  {
    EXPECT_THROW(make(Parameters().set("rotate." + name, std::nan(""))), std::runtime_error)
      << name;
    mitigations_.pop_back();
  }
}

TEST_F(RotateRecoveryTest, ValidParametersAreTakenWithoutWarnings)
{
  easynav::testing::LogCapture log;
  make(
    Parameters().set("rotate.angle", -1.0).set("rotate.angular_speed", -0.2)
    .set("rotate.settle_time", 0.0).set("rotate.timeout", 1.0));
  make();
  EXPECT_EQ(log.count({"[rotate]"}, "WARN"), 0u);
}

TEST_F(RotateRecoveryTest, WithoutARobotPoseItDoesNotStartAndFailsStopped)
{
  auto & mitigation = make();
  {
    easynav::testing::LogCapture log;
    mitigation.internal_start(test_.at(1.0));
    EXPECT_EQ(log.count({"on_start() of mitigation [rotate]", "no robot pose"}, "ERROR"), 1u);
    EXPECT_TRUE(test_.actions.reports.empty());
    EXPECT_EQ(mitigation.internal_cycle(test_.at(1.1)), RecoveryStatus::FAILED);
    EXPECT_EQ(
      log.count({"on_cycle() of mitigation [rotate]", "no robot pose", "failing safe"}, "ERROR"),
      1u);
  }
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  EXPECT_EQ(test_.actions.commands[0].header.frame_id, "base_link");
  mitigation.internal_stop(test_.at(1.1));

  // Not having turned, it turns when it can.
  start(mitigation, 2.0);
  EXPECT_EQ(cycle(mitigation, 2.125, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
}

TEST_F(RotateRecoveryTest, IfThePoseIsLostWhileTurningItFailsStopped)
{
  auto & mitigation = make();
  start(mitigation, 0.0);
  ASSERT_EQ(cycle(mitigation, 0.125, 0.5), RecoveryStatus::RUNNING);
  test_.situation.robot_pose = nullptr;
  EXPECT_EQ(mitigation.internal_cycle(test_.at(0.25)), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
}

TEST_F(RotateRecoveryTest, AfterANewEpisodeTheWholeSequenceRepeats)
{
  auto & mitigation = make_no_settle();
  double t = 0.0;
  for (int episode = 1; episode <= 3; ++episode) {
    start(mitigation, t);
    EXPECT_EQ(full_turn(mitigation, t), RecoveryStatus::SUCCEEDED) << episode;
    mitigation.internal_stop(test_.at(t + 1.0));
    start(mitigation, t + 2.0);
    EXPECT_EQ(cycle(mitigation, t + 2.0, 0.0), RecoveryStatus::FAILED) << episode;
    mitigation.internal_stop(test_.at(t + 2.0));
    t += 40.0;
  }
  EXPECT_EQ(reported(kTurning, Log::WARN), 3);
  EXPECT_EQ(reported(kEscalating, Log::WARN), 3);
}

TEST_F(RotateRecoveryTest, IfTheTimeStartsAgainBetweenActivationsANewEpisodeStarts)
{
  auto & mitigation = make_no_settle();
  start(mitigation, 100.0);
  ASSERT_EQ(full_turn(mitigation, 100.0), RecoveryStatus::SUCCEEDED);
  mitigation.internal_stop(test_.at(101.0));
  // 5 s is before its last stop: of another time, which says nothing of this episode.
  start(mitigation, 5.0);
  EXPECT_EQ(reported(kTurning, Log::WARN), 2);
  EXPECT_EQ(cycle(mitigation, 5.125, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
}

TEST_F(RotateRecoveryTest, IfTheTimeStartsAgainWhileItStandsStillItStandsTheWholeTimeAgain)
{
  auto & mitigation = make();
  start(mitigation, 100.0);
  ASSERT_EQ(full_turn(mitigation, 100.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 3.0, 0.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
  EXPECT_EQ(cycle(mitigation, 4.875, 0.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 5.0, 0.0), RecoveryStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(wz(), 0.0);
}

TEST_F(RotateRecoveryTest, IfTheTimeStartsAgainWhileItTurnsTheTimeoutCountsAgain)
{
  auto & mitigation = make(Parameters().set("rotate.timeout", 5.0));
  start(mitigation, 100.0);
  ASSERT_EQ(cycle(mitigation, 101.0, 0.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 2.0, 1.0), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(wz(), 0.5);
  EXPECT_EQ(cycle(mitigation, 6.875, 1.5), RecoveryStatus::RUNNING);
  // What it had turned is kept.
  EXPECT_EQ(cycle(mitigation, 7.0, 1.5), RecoveryStatus::FAILED);
  EXPECT_EQ(
    reported(
      "RotateRecovery [rotate]: could not turn in 5 s (turned 86 deg): escalating", Log::ERROR),
    1);
}

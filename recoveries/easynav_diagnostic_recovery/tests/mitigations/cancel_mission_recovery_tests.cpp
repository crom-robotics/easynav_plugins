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
/// \brief CancelMissionRecovery: it has the mission aborted and never says it fixed anything.

#include <string>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/mitigations/CancelMissionRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

#include "MitigationTest.hpp"

using easynav::NavState;
using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;
namespace keys = easynav_diagnostic_recovery::keys;

namespace
{

class CancelMissionRecoveryTest : public mitigation_testing::MitigationTest
{
protected:
  void SetUp() override {mitigation_.initialize(node_, "cancel");}

  // What the manager does once it has had the mission aborted.
  void serve_the_request() {test_.recovery().main().set(keys::kMissionCancelRequested, false);}

  crom::Component node_ {"recovery_node", "/", Parameters().arguments()};
  easynav::CancelMissionRecovery mitigation_;
};

}  // namespace

TEST_F(CancelMissionRecoveryTest, ItDoesNotCommandTheRobot)
{
  EXPECT_FALSE(mitigation_.requires_control());
}

TEST_F(CancelMissionRecoveryTest, ItHandlesAnyErrorWhateverItsHardwareId)
{
  EXPECT_TRUE(
    mitigation_.can_handle(status_of("x", DiagnosticStatus::ERROR, "controller_stuck")));
  EXPECT_TRUE(mitigation_.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));
  EXPECT_TRUE(mitigation_.can_handle(status_of("x", DiagnosticStatus::ERROR, "")));
  EXPECT_TRUE(mitigation_.can_handle(status_of("x", DiagnosticStatus::STALE, "planner")));
  EXPECT_FALSE(
    mitigation_.can_handle(status_of("x", DiagnosticStatus::WARN, "controller_stuck")));
  EXPECT_FALSE(mitigation_.can_handle(status_of("x", DiagnosticStatus::OK, "controller_stuck")));
}

TEST_F(CancelMissionRecoveryTest, OnStartSetsTheCancelRequestFlag)
{
  EXPECT_FALSE(test_.cancel_requested());
  start(mitigation_, 1.0);
  NavState & state = test_.recovery().begin();
  ASSERT_TRUE(state.has("mission_cancel_requested"));
  EXPECT_TRUE(state.get<bool>("mission_cancel_requested"));
}

TEST_F(CancelMissionRecoveryTest, WhenItStartsItAsksForTheMissionToBeAbortedAndSaysSo)
{
  start(mitigation_, 4.0);
  EXPECT_EQ(test_.cancels, 1);
  EXPECT_TRUE(test_.cancel_requested());
  ASSERT_EQ(test_.reports.size(), 1u);
  EXPECT_EQ(test_.reports[0].level, Log::ERROR);
  EXPECT_EQ(test_.reports[0].name, "cancel");
  EXPECT_EQ(
    test_.reports[0].msg,
    "CancelMissionRecovery [cancel]: nothing else resolved this — cancelling the active mission");
  EXPECT_EQ(easynav::to_time(test_.reports[0].stamp), recovery_testing::at(4.0));
  // Nothing else: it does not move the robot, nor end EasyNav.
  EXPECT_TRUE(test_.commands.empty());
  EXPECT_TRUE(test_.shutdowns.empty());
  EXPECT_TRUE(test_.said.empty());
}

TEST_F(CancelMissionRecoveryTest, ItAsksWhetherThereIsAMissionOrNot)
{
  // Aborting no mission is for the system to ignore; the request is made all the same.
  start(mitigation_, 1.0);
  EXPECT_EQ(test_.cancels, 1);
  serve_the_request();
  test_.set_goals(2);
  start(mitigation_, 2.0);
  EXPECT_EQ(test_.cancels, 2);
  EXPECT_TRUE(test_.cancel_requested());
}

TEST_F(CancelMissionRecoveryTest, RunsWhileGoalManagerHasNotConsumedTheRequestYet)
{
  start(mitigation_, 1.0);
  // Nobody served the request: it waits, cycle after cycle, asking nothing more.
  for (int i = 1; i <= 5; ++i) {
    EXPECT_EQ(cycle(mitigation_, 1.0 + 0.1 * i), RecoveryStatus::RUNNING) << i;
  }
  EXPECT_EQ(test_.cancels, 1) << "asked once, when it started";
  EXPECT_TRUE(test_.cancel_requested()) << "it never takes its own request back";
  EXPECT_EQ(test_.reports.size(), 1u);
  EXPECT_TRUE(test_.commands.empty()) << "it does not command: not even a stop";
}

TEST_F(CancelMissionRecoveryTest, ReportsFailedOnceGoalManagerResetsTheFlag)
{
  start(mitigation_, 1.0);
  ASSERT_EQ(cycle(mitigation_, 1.1), RecoveryStatus::RUNNING);
  serve_the_request();
  // FAILED, not SUCCEEDED: cancelling the mission does not resolve the diagnostic that
  // triggered it, so it must not claim success (and be selected again at once).
  EXPECT_EQ(cycle(mitigation_, 1.2), RecoveryStatus::FAILED);
  EXPECT_EQ(cycle(mitigation_, 1.3), RecoveryStatus::FAILED) << "and it stays failed";
  EXPECT_EQ(test_.cancels, 1);
  EXPECT_FALSE(test_.cancel_requested()) << "it does not ask again";
  EXPECT_EQ(test_.reports.size(), 1u);
  EXPECT_TRUE(test_.commands.empty());
}

TEST_F(CancelMissionRecoveryTest, ServedBeforeItsFirstCycleItFailsInThatCycle)
{
  // What happens in the manager: the request is served in the cycle it is made.
  start(mitigation_, 1.0);
  serve_the_request();
  EXPECT_EQ(cycle(mitigation_, 1.1), RecoveryStatus::FAILED);
}

TEST_F(CancelMissionRecoveryTest, ItNeverSucceedsHoweverTheDiagnosticsAre)
{
  test_.say(status_of("localizer", DiagnosticStatus::ERROR, "localizer", "lost"));
  start(mitigation_, 1.0);
  // The diagnostics do not end the wait: only the request being served does.
  EXPECT_EQ(cycle(mitigation_, 1.1), RecoveryStatus::RUNNING);
  test_.say(status_of("localizer", DiagnosticStatus::OK, "localizer"));
  EXPECT_EQ(cycle(mitigation_, 1.2), RecoveryStatus::RUNNING);
  serve_the_request();
  EXPECT_EQ(cycle(mitigation_, 1.3), RecoveryStatus::FAILED);
  test_.say(status_of("localizer", DiagnosticStatus::ERROR, "localizer", "lost"));
  EXPECT_EQ(cycle(mitigation_, 1.4), RecoveryStatus::FAILED);
  EXPECT_EQ(test_.cancels, 1);
}

TEST_F(CancelMissionRecoveryTest, ACycleWithoutHavingStartedFailsAndAsksNothing)
{
  // Nobody ever asked: there is no request to wait for.
  EXPECT_EQ(cycle(mitigation_, 1.0), RecoveryStatus::FAILED);
  EXPECT_EQ(test_.cancels, 0);
  EXPECT_FALSE(test_.cancel_requested());
  EXPECT_TRUE(test_.reports.empty());
}

TEST_F(CancelMissionRecoveryTest, EveryActivationAsksAgain)
{
  for (int activation = 1; activation <= 3; ++activation) {
    start(mitigation_, activation);
    EXPECT_EQ(cycle(mitigation_, activation + 0.1), RecoveryStatus::RUNNING);
    serve_the_request();
    EXPECT_EQ(cycle(mitigation_, activation + 0.2), RecoveryStatus::FAILED);
    stop(mitigation_, activation + 0.2);
    EXPECT_EQ(test_.cancels, activation);
    EXPECT_EQ(test_.reports.size(), static_cast<std::size_t>(activation));
  }
}

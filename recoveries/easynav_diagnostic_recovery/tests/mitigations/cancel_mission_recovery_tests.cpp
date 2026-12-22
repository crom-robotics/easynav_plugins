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

using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;

namespace
{

class CancelMissionRecoveryTest : public ::testing::Test
{
protected:
  void SetUp() override {mitigation_.initialize(node_, "cancel");}

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_node", "/", Parameters().arguments()};
  recovery_testing::TestSituation test_;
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

TEST_F(CancelMissionRecoveryTest, WhenItStartsItAsksForTheMissionToBeAbortedAndSaysSo)
{
  mitigation_.internal_start(test_.at(4.0));
  EXPECT_EQ(test_.actions.cancels, 1);
  ASSERT_EQ(test_.actions.reports.size(), 1u);
  EXPECT_EQ(test_.actions.reports[0].level, Log::ERROR);
  EXPECT_EQ(test_.actions.reports[0].name, "cancel");
  EXPECT_EQ(
    test_.actions.reports[0].text,
    "CancelMissionRecovery [cancel]: nothing else resolved this — cancelling the active mission");
  EXPECT_EQ(test_.actions.reports[0].stamp, recovery_testing::at(4.0));
  // Nothing else: it does not move the robot, nor end EasyNav.
  EXPECT_TRUE(test_.actions.commands.empty());
  EXPECT_TRUE(test_.actions.shutdowns.empty());
  EXPECT_TRUE(test_.actions.said.empty());
}

TEST_F(CancelMissionRecoveryTest, ItAsksWhetherThereIsAMissionOrNot)
{
  // Aborting no mission is for the system to ignore; the request is made all the same.
  mitigation_.internal_start(test_.at(1.0));
  EXPECT_EQ(test_.actions.cancels, 1);
  test_.set_goals(2);
  mitigation_.internal_start(test_.at(2.0));
  EXPECT_EQ(test_.actions.cancels, 2);
}

TEST_F(CancelMissionRecoveryTest, ItsCycleFailsAtOnceBecauseTheDiagnosticIsNotFixed)
{
  // FAILED, not SUCCEEDED: cancelling the mission does not resolve the diagnostic that
  // triggered it, so it must not claim success (and be selected again at once).
  mitigation_.internal_start(test_.at(1.0));
  EXPECT_EQ(mitigation_.internal_cycle(test_.at(1.1)), RecoveryStatus::FAILED);
  EXPECT_EQ(test_.actions.cancels, 1) << "asked once, when it started";
  EXPECT_EQ(test_.actions.reports.size(), 1u);
  EXPECT_TRUE(test_.actions.commands.empty()) << "it does not command: not even a stop";
}

TEST_F(CancelMissionRecoveryTest, ItNeverSucceedsHoweverTheDiagnosticsAre)
{
  test_.diagnostics.set(status_of("localizer", DiagnosticStatus::ERROR, "localizer", "lost"));
  mitigation_.internal_start(test_.at(1.0));
  EXPECT_EQ(mitigation_.internal_cycle(test_.at(1.1)), RecoveryStatus::FAILED);
  test_.diagnostics.set(status_of("localizer", DiagnosticStatus::OK, "localizer"));
  EXPECT_EQ(mitigation_.internal_cycle(test_.at(1.2)), RecoveryStatus::FAILED);
  test_.diagnostics.clear();
  EXPECT_EQ(mitigation_.internal_cycle(test_.at(1.3)), RecoveryStatus::FAILED);
  EXPECT_EQ(test_.actions.cancels, 1);
}

TEST_F(CancelMissionRecoveryTest, ACycleWithoutHavingStartedFailsAndAsksNothing)
{
  EXPECT_EQ(mitigation_.internal_cycle(test_.at(1.0)), RecoveryStatus::FAILED);
  EXPECT_EQ(test_.actions.cancels, 0);
  EXPECT_TRUE(test_.actions.reports.empty());
}

TEST_F(CancelMissionRecoveryTest, EveryActivationAsksAgain)
{
  for (int activation = 1; activation <= 3; ++activation) {
    mitigation_.internal_start(test_.at(activation));
    EXPECT_EQ(mitigation_.internal_cycle(test_.at(activation + 0.1)), RecoveryStatus::FAILED);
    mitigation_.internal_stop(test_.at(activation + 0.1));
    EXPECT_EQ(test_.actions.cancels, activation);
    EXPECT_EQ(test_.actions.reports.size(), static_cast<std::size_t>(activation));
  }
}

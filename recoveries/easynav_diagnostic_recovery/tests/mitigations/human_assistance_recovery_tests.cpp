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
/// \brief HumanAssistanceRecovery: it holds the robot until a person has fixed what is wrong.

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/mitigations/HumanAssistanceRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

#include "MitigationTest.hpp"

using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;

namespace
{

using Names = std::vector<std::string>;

class HumanAssistanceRecoveryTest : public mitigation_testing::MitigationTest
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // A mitigation "human" with these parameters.
  easynav::HumanAssistanceRecovery & make(const Parameters & parameters = Parameters())
  {
    nodes_.push_back(
      std::make_unique<crom::Component>(
        "recovery_node_" + std::to_string(nodes_.size()), "/", parameters.arguments()));
    mitigations_.push_back(std::make_unique<easynav::HumanAssistanceRecovery>());
    mitigations_.back()->initialize(*nodes_.back(), "human");
    return *mitigations_.back();
  }

  // A diagnostic of the rest of EasyNav.
  void diagnostic(
    const std::string & name, std::uint8_t level, const std::string & hardware_id = "any",
    const std::string & message = "test")
  {
    test_.say(status_of(name, level, hardware_id, message));
  }

  int reported(const std::string & text) const
  {
    int count = 0;
    for (const auto & told : test_.reports) {
      count += (told.msg == text && told.level == Log::ERROR && told.name == "human") ? 1 : 0;
    }
    return count;
  }

  // Whether the last command is a stop, of the cycle at `seconds`.
  bool stopped_at(double seconds) const
  {
    if (test_.commands.empty()) {return false;}
    const auto & cmd = test_.commands.back();
    return cmd.twist.linear.x == 0.0 && cmd.twist.linear.y == 0.0 && cmd.twist.angular.z == 0.0 &&
           cmd.header.frame_id == "base_link" &&
           easynav::to_time(cmd.header.stamp) == recovery_testing::at(seconds);
  }

  const std::string kWaiting {
    "HumanAssistanceRecovery [human]: still waiting for human assistance"};
  const std::string kAsking {
    "HumanAssistanceRecovery [human]: no other mitigation resolved this — "
    "requesting human assistance for: "};

  std::vector<std::unique_ptr<crom::Component>> nodes_;
  std::vector<std::unique_ptr<easynav::HumanAssistanceRecovery>> mitigations_;
};

}  // namespace

TEST_F(HumanAssistanceRecoveryTest, ItCommandsTheRobot)
{
  EXPECT_TRUE(make().requires_control());
}

TEST_F(HumanAssistanceRecoveryTest, ItHandlesAnyHardwareIdAtErrorLevelOrAbove)
{
  auto & mitigation = make();
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "localizer.amcl")));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::STALE, "whatever")));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "")));
}

TEST_F(HumanAssistanceRecoveryTest, ItDoesNotHandleWarnOrOk)
{
  auto & mitigation = make();
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::WARN, "any")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::OK, "any")));
}

TEST_F(HumanAssistanceRecoveryTest, ByDefaultItIgnoresTheDiagnosticsOfTheGraph)
{
  // A miswired graph is left to the system-level mitigation, not to a person.
  auto & mitigation = make();
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::STALE, "ros_graph")));
  // By its hardware_id, not by its name.
  EXPECT_TRUE(mitigation.can_handle(status_of("ros_graph", DiagnosticStatus::ERROR, "other")));
}

TEST_F(HumanAssistanceRecoveryTest, WhatItIgnoresIsAParameter)
{
  auto & mitigation = make(
    Parameters().set("human.ignored_hardware_ids", Names{"planner", "power"}));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::STALE, "power")));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "localizer")));

  // Told to ignore nothing, it handles every error.
  auto & all = make(Parameters().set("human.ignored_hardware_ids", Names{}));
  EXPECT_TRUE(all.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));
  EXPECT_TRUE(all.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
  EXPECT_FALSE(all.can_handle(status_of("x", DiagnosticStatus::WARN, "planner")));
}

TEST_F(HumanAssistanceRecoveryTest, WhenItStartsItSaysWhatIsInError)
{
  auto & mitigation = make();
  // In the order their names were first heard. Also what it ignores: a person should know.
  diagnostic("recovery_manager.no_path", DiagnosticStatus::ERROR, "planner", "no path");
  diagnostic("fine", DiagnosticStatus::OK, "controller", "all good");
  diagnostic("recovery_manager.graph", DiagnosticStatus::ERROR, "ros_graph", "miswired");
  diagnostic("slow", DiagnosticStatus::WARN, "controller", "late");
  diagnostic("laser", DiagnosticStatus::STALE, "sensors", "no data");

  start(mitigation, 8.0);

  ASSERT_EQ(test_.reports.size(), 1u);
  EXPECT_EQ(test_.reports[0].level, Log::ERROR);
  EXPECT_EQ(test_.reports[0].name, "human");
  EXPECT_EQ(
    test_.reports[0].msg,
    kAsking + "recovery_manager.no_path (no path), recovery_manager.graph (miswired), "
    "laser (no data)");
  EXPECT_EQ(easynav::to_time(test_.reports[0].stamp), recovery_testing::at(8.0));
  EXPECT_TRUE(test_.commands.empty()) << "it commands in its cycles";
}

TEST_F(HumanAssistanceRecoveryTest, WithNothingInErrorItAsksForHelpWithTheUnknown)
{
  auto & mitigation = make();
  start(mitigation, 1.0);
  EXPECT_EQ(reported(kAsking + "unknown"), 1);
  diagnostic("slow", DiagnosticStatus::WARN);
  diagnostic("fine", DiagnosticStatus::OK);
  start(mitigation, 2.0);
  EXPECT_EQ(reported(kAsking + "unknown"), 2);
}

TEST_F(HumanAssistanceRecoveryTest, ItRunsHoldingTheRobotWhileAnyDiagnosticIsStillInError)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 0.0);
  for (int i = 1; i <= 5; ++i) {
    EXPECT_EQ(cycle(mitigation, 0.25 * i), RecoveryStatus::RUNNING);
    EXPECT_EQ(test_.commands.size(), static_cast<std::size_t>(i));
    EXPECT_TRUE(stopped_at(0.25 * i)) << "a stop in every cycle";
  }
}

TEST_F(HumanAssistanceRecoveryTest, ItSucceedsOnceEveryDiagnosticIsOkAgain)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::OK);
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.5), RecoveryStatus::SUCCEEDED);
  EXPECT_TRUE(stopped_at(0.5));
  EXPECT_EQ(reported(kWaiting), 0);
}

TEST_F(HumanAssistanceRecoveryTest, ItSucceedsWithNoDiagnosticsAtAll)
{
  auto & mitigation = make();
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.5), RecoveryStatus::SUCCEEDED);
  EXPECT_TRUE(stopped_at(0.5));
}

TEST_F(HumanAssistanceRecoveryTest, AWarningDoesNotKeepItWaitingAStaleDiagnosticDoes)
{
  auto & mitigation = make();
  diagnostic("laser", DiagnosticStatus::STALE);
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.5), RecoveryStatus::RUNNING);
  diagnostic("laser", DiagnosticStatus::WARN);
  EXPECT_EQ(cycle(mitigation, 1.0), RecoveryStatus::SUCCEEDED);
}

TEST_F(HumanAssistanceRecoveryTest, ItWaitsForEveryErrorNotOnlyTheOneItWasStartedFor)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::ERROR, "planner");
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 1.0), RecoveryStatus::RUNNING);
  // Another thing breaks meanwhile.
  diagnostic("localizer", DiagnosticStatus::ERROR, "localizer");
  diagnostic("planner", DiagnosticStatus::OK, "planner");
  EXPECT_EQ(cycle(mitigation, 2.0), RecoveryStatus::RUNNING);
  EXPECT_TRUE(stopped_at(2.0));
  diagnostic("localizer", DiagnosticStatus::OK, "localizer");
  EXPECT_EQ(cycle(mitigation, 3.0), RecoveryStatus::SUCCEEDED);
  EXPECT_TRUE(stopped_at(3.0));
}

TEST_F(HumanAssistanceRecoveryTest, AnErrorItIgnoresDoesNotKeepItWaiting)
{
  // It is for another mitigation, which can only be selected once this one ends.
  auto & mitigation = make();
  diagnostic("graph", DiagnosticStatus::ERROR, "ros_graph");
  diagnostic("planner", DiagnosticStatus::ERROR, "planner");
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 1.0), RecoveryStatus::RUNNING);
  diagnostic("planner", DiagnosticStatus::OK, "planner");
  EXPECT_EQ(cycle(mitigation, 2.0), RecoveryStatus::SUCCEEDED);

  auto & custom = make(Parameters().set("human.ignored_hardware_ids", Names{"planner"}));
  diagnostic("planner", DiagnosticStatus::ERROR, "planner");
  start(custom, 3.0);
  EXPECT_EQ(cycle(custom, 4.0), RecoveryStatus::RUNNING) << "the graph now";
  diagnostic("graph", DiagnosticStatus::OK, "ros_graph");
  EXPECT_EQ(cycle(custom, 5.0), RecoveryStatus::SUCCEEDED);
}

TEST_F(HumanAssistanceRecoveryTest, ByDefaultItWaitsForeverHoweverLongItTakes)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 0.0);
  for (const double t : {0.06, 60.0, 3600.0, 1.0e6}) {
    EXPECT_EQ(cycle(mitigation, t), RecoveryStatus::RUNNING) << t;
  }
  // So it does with a timeout below zero.
  auto & other = make(Parameters().set("human.timeout", -5.0));
  start(other, 0.0);
  EXPECT_EQ(cycle(other, 1.0e6), RecoveryStatus::RUNNING);
}

TEST_F(HumanAssistanceRecoveryTest, WithATimeoutItGivesUpStoppedIfNobodyHelps)
{
  auto & mitigation = make(Parameters().set("human.timeout", 5.0));
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 10.0);
  EXPECT_EQ(cycle(mitigation, 10.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 14.875), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 1);
  // Exactly the timeout.
  EXPECT_EQ(cycle(mitigation, 15.0), RecoveryStatus::FAILED);
  EXPECT_TRUE(stopped_at(15.0));
  EXPECT_EQ(
    reported("HumanAssistanceRecovery [human]: no human response after 5.000000 s, giving up"),
    1);
  EXPECT_EQ(reported(kWaiting), 1) << "giving up, it does not say it is waiting";
}

TEST_F(HumanAssistanceRecoveryTest, HelpThatComesAtTheLastMomentCounts)
{
  auto & mitigation = make(Parameters().set("human.timeout", 5.0));
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 1.0), RecoveryStatus::RUNNING);
  diagnostic("planner", DiagnosticStatus::OK);
  EXPECT_EQ(cycle(mitigation, 20.0), RecoveryStatus::SUCCEEDED);
}

TEST_F(HumanAssistanceRecoveryTest, TheTimeoutCountsFromEachStart)
{
  auto & mitigation = make(Parameters().set("human.timeout", 5.0));
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 0.0);
  ASSERT_EQ(cycle(mitigation, 5.0), RecoveryStatus::FAILED);
  stop(mitigation, 5.0);
  start(mitigation, 100.0);
  EXPECT_EQ(cycle(mitigation, 104.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 105.0), RecoveryStatus::FAILED);
}

TEST_F(HumanAssistanceRecoveryTest, ItSaysItIsStillWaitingEveryTenSecondsNotInEveryCycle)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 100.0);
  EXPECT_EQ(reported(kWaiting), 0);
  EXPECT_EQ(cycle(mitigation, 100.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 1) << "in its first cycle";
  for (const double t : {100.75, 101.0, 105.0, 110.25}) {
    EXPECT_EQ(cycle(mitigation, t), RecoveryStatus::RUNNING);
    EXPECT_EQ(reported(kWaiting), 1) << t;
  }
  EXPECT_EQ(cycle(mitigation, 110.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 2) << "exactly 10 s after the last";
  EXPECT_EQ(cycle(mitigation, 120.25), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 2);
  // From the last one told, not from a fixed grid.
  EXPECT_EQ(cycle(mitigation, 125.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 3);
  EXPECT_EQ(cycle(mitigation, 134.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 3);
  EXPECT_EQ(cycle(mitigation, 135.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 4);
  EXPECT_EQ(easynav::to_time(test_.reports.back().stamp), recovery_testing::at(135.0));
}

TEST_F(HumanAssistanceRecoveryTest, ANewActivationSaysItIsWaitingInItsFirstCycleAgain)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 1.0), RecoveryStatus::RUNNING);
  stop(mitigation, 1.5);
  start(mitigation, 2.0);
  EXPECT_EQ(cycle(mitigation, 2.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 2);
  EXPECT_EQ(reported(kAsking + "planner (test)"), 2);
}

TEST_F(HumanAssistanceRecoveryTest, IfTheTimeStartsAgainItWaitsTheWholeTimeoutAgain)
{
  auto & mitigation = make(Parameters().set("human.timeout", 5.0));
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 100.0);
  ASSERT_EQ(cycle(mitigation, 101.0), RecoveryStatus::RUNNING);
  // The time started again: the robot stays held, and the wait counts from now.
  EXPECT_EQ(cycle(mitigation, 2.0), RecoveryStatus::RUNNING);
  EXPECT_TRUE(stopped_at(2.0));
  EXPECT_EQ(cycle(mitigation, 6.875), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(mitigation, 7.0), RecoveryStatus::FAILED);
  EXPECT_TRUE(stopped_at(7.0));
}

TEST_F(HumanAssistanceRecoveryTest, IfTheTimeStartsAgainItSaysItIsWaitingAtOnce)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::ERROR);
  start(mitigation, 100.0);
  ASSERT_EQ(cycle(mitigation, 101.0), RecoveryStatus::RUNNING);
  ASSERT_EQ(reported(kWaiting), 1);
  EXPECT_EQ(cycle(mitigation, 2.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 2) << "the last one was of another time";
  // And every 10 s from then.
  EXPECT_EQ(cycle(mitigation, 11.75), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 2);
  EXPECT_EQ(cycle(mitigation, 12.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(reported(kWaiting), 3);
}

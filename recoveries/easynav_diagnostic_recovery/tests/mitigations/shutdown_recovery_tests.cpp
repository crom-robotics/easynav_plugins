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
/// \brief ShutdownRecovery: it has EasyNav terminated, saying why, and holds the robot.

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/mitigations/ShutdownRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

#include "MitigationTest.hpp"

using easynav::NavState;
using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;

namespace
{

using Names = std::vector<std::string>;

class ShutdownRecoveryTest : public mitigation_testing::MitigationTest
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // A mitigation "shutdown" with these parameters.
  easynav::ShutdownRecovery & make(const Parameters & parameters = Parameters())
  {
    nodes_.push_back(
      std::make_unique<crom::Component>(
        "recovery_node_" + std::to_string(nodes_.size()), "/", parameters.arguments()));
    mitigations_.push_back(std::make_unique<easynav::ShutdownRecovery>());
    mitigations_.back()->initialize(*nodes_.back(), "shutdown");
    return *mitigations_.back();
  }

  // A diagnostic of the rest of EasyNav, with a message that says whose it is.
  void diagnostic(const std::string & name, std::uint8_t level, const std::string & hardware_id)
  {
    test_.say(status_of(name, level, hardware_id, "broken " + hardware_id));
  }

  std::vector<std::unique_ptr<crom::Component>> nodes_;
  std::vector<std::unique_ptr<easynav::ShutdownRecovery>> mitigations_;
};

}  // namespace

TEST_F(ShutdownRecoveryTest, ItCommandsTheRobot)
{
  auto & mitigation = make();
  EXPECT_TRUE(mitigation.requires_control());
}

TEST_F(ShutdownRecoveryTest, ByDefaultItHandlesOnlyErrorsOfTheGraph)
{
  auto & mitigation = make();
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::STALE, "ros_graph")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::WARN, "ros_graph")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::OK, "ros_graph")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "")));
  EXPECT_FALSE(mitigation.can_handle(status_of("ros_graph", DiagnosticStatus::ERROR)));
}

TEST_F(ShutdownRecoveryTest, WhatItHandlesIsAParameter)
{
  auto & mitigation = make(
    Parameters().set("shutdown.handled_hardware_ids", Names{"localizer.amcl"}));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "localizer.amcl")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));

  auto & several = make(
    Parameters().set("shutdown.handled_hardware_ids", Names{"drivers", "ros_graph", "power"}));
  EXPECT_TRUE(several.can_handle(status_of("x", DiagnosticStatus::ERROR, "drivers")));
  EXPECT_TRUE(several.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));
  EXPECT_TRUE(several.can_handle(status_of("x", DiagnosticStatus::STALE, "power")));
  EXPECT_FALSE(several.can_handle(status_of("x", DiagnosticStatus::WARN, "power")));
  EXPECT_FALSE(several.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));

  // Told to handle nothing, it handles nothing.
  auto & none = make(Parameters().set("shutdown.handled_hardware_ids", Names{}));
  EXPECT_FALSE(none.can_handle(status_of("x", DiagnosticStatus::ERROR, "ros_graph")));
  EXPECT_FALSE(none.can_handle(status_of("x", DiagnosticStatus::ERROR, "")));
}

TEST_F(ShutdownRecoveryTest, OnStartRequestsShutdownWithTheOffendingDiagnostics)
{
  auto & mitigation = make();
  diagnostic("graph", DiagnosticStatus::ERROR, "ros_graph");
  diagnostic("planner", DiagnosticStatus::ERROR, "planner");

  start(mitigation, 1.0);

  NavState & state = test_.recovery().begin();
  ASSERT_TRUE(state.has("system_shutdown_requested"));
  EXPECT_TRUE(state.get<bool>("system_shutdown_requested"));
  ASSERT_TRUE(state.has("system_shutdown_reason"));
  const auto & reason = state.get<std::string>("system_shutdown_reason");
  EXPECT_EQ(reason, "graph: broken ros_graph");
  // Diagnostics it does not handle are left to their own mitigations.
  EXPECT_EQ(reason.find("planner"), std::string::npos) << reason;
  // No active goal: nothing to cancel.
  EXPECT_FALSE(state.has("mission_cancel_requested"));
}

TEST_F(ShutdownRecoveryTest, OnStartCancelsTheActiveMission)
{
  auto & mitigation = make();
  diagnostic("graph", DiagnosticStatus::ERROR, "ros_graph");
  test_.set_goals(1);

  start(mitigation, 1.0);

  NavState & state = test_.recovery().begin();
  ASSERT_TRUE(state.has("mission_cancel_requested"));
  EXPECT_TRUE(state.get<bool>("mission_cancel_requested"));
  EXPECT_TRUE(state.get<bool>("system_shutdown_requested"));
}

TEST_F(ShutdownRecoveryTest, WhenItStartsItAsksForEasyNavToTerminateBecauseOfWhatItHandles)
{
  auto & mitigation = make();
  diagnostic("graph", DiagnosticStatus::ERROR, "ros_graph");
  diagnostic("planner", DiagnosticStatus::ERROR, "planner");

  start(mitigation, 6.0);

  ASSERT_EQ(test_.shutdowns.size(), 1u);
  const auto & reason = test_.shutdowns[0];
  EXPECT_EQ(reason, "graph: broken ros_graph");
  // Diagnostics it does not handle are left to their own mitigations.
  EXPECT_EQ(reason.find("planner"), std::string::npos) << reason;
  // No mission: nothing to cancel.
  EXPECT_EQ(test_.cancels, 0);
  EXPECT_TRUE(test_.commands.empty()) << "it commands in its cycles";

  ASSERT_EQ(test_.reports.size(), 1u);
  EXPECT_EQ(test_.reports[0].level, Log::FATAL);
  EXPECT_EQ(test_.reports[0].name, "shutdown");
  EXPECT_EQ(
    test_.reports[0].msg,
    "ShutdownRecovery [shutdown]: terminating EasyNav (unrecoverable: graph)");
  EXPECT_EQ(easynav::to_time(test_.reports[0].stamp), recovery_testing::at(6.0));
}

TEST_F(ShutdownRecoveryTest, TheReasonHasEveryDiagnosticItHandlesOnePerLine)
{
  auto & mitigation = make(
    Parameters().set("shutdown.handled_hardware_ids", Names{"ros_graph", "drivers"}));
  // In the order their names were first heard.
  diagnostic("recovery_manager.graph", DiagnosticStatus::ERROR, "ros_graph");
  diagnostic("fine", DiagnosticStatus::OK, "ros_graph");
  diagnostic("warned", DiagnosticStatus::WARN, "drivers");
  diagnostic("planner", DiagnosticStatus::ERROR, "planner");
  diagnostic("laser", DiagnosticStatus::STALE, "drivers");

  start(mitigation, 1.0);

  ASSERT_EQ(test_.shutdowns.size(), 1u);
  EXPECT_EQ(
    test_.shutdowns[0], "recovery_manager.graph: broken ros_graph\nlaser: broken drivers");
  ASSERT_EQ(test_.reports.size(), 1u);
  EXPECT_EQ(
    test_.reports[0].msg,
    "ShutdownRecovery [shutdown]: terminating EasyNav "
    "(unrecoverable: recovery_manager.graph, laser)");
}

TEST_F(ShutdownRecoveryTest, WithNothingItHandlesInErrorTheReasonIsAGenericOne)
{
  auto & mitigation = make();
  diagnostic("planner", DiagnosticStatus::ERROR, "planner");
  diagnostic("graph", DiagnosticStatus::WARN, "ros_graph");
  start(mitigation, 1.0);
  ASSERT_EQ(test_.shutdowns.size(), 1u);
  EXPECT_EQ(test_.shutdowns[0], "unrecoverable diagnostic");
  ASSERT_EQ(test_.reports.size(), 1u);
  EXPECT_EQ(
    test_.reports[0].msg,
    "ShutdownRecovery [shutdown]: terminating EasyNav (unrecoverable: )");
}

TEST_F(ShutdownRecoveryTest, WithNoDiagnosticsAtAllTheReasonIsAGenericOne)
{
  auto & mitigation = make();
  start(mitigation, 2.0);
  ASSERT_EQ(test_.shutdowns.size(), 1u);
  EXPECT_EQ(test_.shutdowns[0], "unrecoverable diagnostic");
  EXPECT_EQ(test_.cancels, 0);
}

TEST_F(ShutdownRecoveryTest, WhenItStartsItHasTheActiveMissionAborted)
{
  auto & mitigation = make();
  diagnostic("graph", DiagnosticStatus::ERROR, "ros_graph");
  test_.set_goals(1);
  start(mitigation, 1.0);
  EXPECT_EQ(test_.cancels, 1);
  EXPECT_TRUE(test_.cancel_requested());
  EXPECT_EQ(test_.shutdowns.size(), 1u);
}

TEST_F(ShutdownRecoveryTest, AMissionWithNoGoalsLeftIsNoMissionToAbort)
{
  auto & mitigation = make();
  diagnostic("graph", DiagnosticStatus::ERROR, "ros_graph");
  test_.set_goals(0);
  start(mitigation, 1.0);
  EXPECT_EQ(test_.cancels, 0);
  EXPECT_EQ(test_.shutdowns.size(), 1u);
  test_.set_goals(3);
  start(mitigation, 2.0);
  EXPECT_EQ(test_.cancels, 1) << "once, however many goals";
  EXPECT_EQ(test_.shutdowns.size(), 2u);
}

TEST_F(ShutdownRecoveryTest, ItHoldsTheRobotStillAndNeverFinishes)
{
  auto & mitigation = make();
  // Not even started.
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(cycle(mitigation, 1.0 + i), RecoveryStatus::RUNNING);
  }
  ASSERT_EQ(test_.commands.size(), 3u) << "a command in every cycle";
  for (std::size_t i = 0; i < 3; ++i) {
    const auto & cmd = test_.commands[i];
    EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(cmd.twist.linear.y, 0.0);
    EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
    EXPECT_EQ(cmd.header.frame_id, "base_link");
    EXPECT_EQ(easynav::to_time(cmd.header.stamp), recovery_testing::at(1.0 + i));
  }
  EXPECT_TRUE(test_.shutdowns.empty()) << "it asks when it starts, not in its cycles";
}

TEST_F(ShutdownRecoveryTest, ItGoesOnEvenIfTheDiagnosticClears)
{
  auto & mitigation = make();
  diagnostic("graph", DiagnosticStatus::ERROR, "ros_graph");
  test_.set_goals(1);
  start(mitigation, 0.0);
  EXPECT_EQ(cycle(mitigation, 0.1), RecoveryStatus::RUNNING);
  diagnostic("graph", DiagnosticStatus::OK, "ros_graph");
  test_.set_goals(0);
  for (int i = 0; i < 50; ++i) {
    ASSERT_EQ(cycle(mitigation, 1.0 + 1000.0 * i), RecoveryStatus::RUNNING);
  }
  // The time starting again changes nothing: it keeps no time.
  EXPECT_EQ(cycle(mitigation, 0.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(test_.commands.size(), 52u);
  EXPECT_EQ(test_.shutdowns.size(), 1u) << "asked once";
  EXPECT_EQ(test_.cancels, 1);
  EXPECT_EQ(test_.reports.size(), 1u);
}

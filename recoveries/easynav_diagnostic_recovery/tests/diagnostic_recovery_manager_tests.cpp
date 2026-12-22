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
/// \brief The recovery manager: what it loads, how it picks a mitigation for a diagnostic,
/// how its two loops share the work, and what it asks of the system.

#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using easynav_diagnostic_recovery::DiagnosticRecoveryManager;

namespace
{

const char kDummyEvaluator[] = "easynav_diagnostic_recovery/DummyEvaluator";
const char kDummyMitigation[] = "easynav_diagnostic_recovery/DummyMitigation";
const char kDummyReflex[] = "easynav_diagnostic_recovery/DummySafetyReflex";

using Names = std::vector<std::string>;

// Mitigations with these names, all dummies.
Parameters mitigations(const Names & names)
{
  Parameters parameters;
  parameters.set("recovery_manager.mitigation_types", names);
  for (const auto & name : names) {
    parameters.set("recovery_manager." + name + ".plugin", kDummyMitigation);
  }
  return parameters;
}

class ManagerTest : public recovery_testing::ManagerTest
{
protected:
  // Whether a text is among those of the reports since the last call.
  bool reported(const std::string & text)
  {
    for (const auto & told : report_texts()) {
      if (told.find(text) != std::string::npos) {return true;}
    }
    return false;
  }
};

}  // namespace

TEST_F(ManagerTest, WithNothingConfiguredItDoesNothing)
{
  start();
  EXPECT_EQ(manager_->get_num_safety_reflexes(), 0u);
  EXPECT_EQ(manager_->get_num_evaluators(), 0u);
  EXPECT_EQ(manager_->get_num_mitigations(), 0u);
  decide(3);
  EXPECT_FALSE(rt(3));
  EXPECT_EQ(manager_->get_active_mitigation_name(), "");
  EXPECT_EQ(status().control_owner, "controller");
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_FALSE(status().mission_held);
  EXPECT_TRUE(reports().empty());
  EXPECT_FALSE(takeover());
  EXPECT_FALSE(override_command());
  // The hold is released once, at the first update: whatever a previous manager left.
  EXPECT_EQ(system_->holds, std::vector<bool>{false});
  EXPECT_TRUE(system_->aborted.empty());
  EXPECT_TRUE(system_->shutdowns.empty());
}

TEST_F(ManagerTest, ItLoadsThePluginsItIsTold)
{
  start(
    mitigations({"a", "b"})
    .set("recovery_manager.evaluator_types", Names{"e1", "e2", "e3"})
    .set("recovery_manager.e1.plugin", kDummyEvaluator)
    .set("recovery_manager.e2.plugin", kDummyEvaluator)
    .set("recovery_manager.e3.plugin", kDummyEvaluator)
    .set("recovery_manager.safety_reflex_types", Names{"r"})
    .set("recovery_manager.r.plugin", kDummyReflex));
  EXPECT_EQ(manager_->get_num_safety_reflexes(), 1u);
  EXPECT_EQ(manager_->get_num_evaluators(), 3u);
  EXPECT_EQ(manager_->get_num_mitigations(), 2u);
}

TEST_F(ManagerTest, APluginThatIsNotThereOrDoesNotInitializeRefusesTheConfiguration)
{
  for (const std::string kind : {"evaluator_types", "mitigation_types", "safety_reflex_types"}) {
    crom::Component node(
      "recovery_node", "/", Parameters().set("recovery_manager." + kind, Names{"x"})
      .set("recovery_manager.x.plugin", "no_such_package/NoSuchPlugin").arguments());
    DiagnosticRecoveryManager manager;
    EXPECT_THROW(manager.initialize(node, "recovery_manager"), std::runtime_error) << kind;
  }
  {
    // A plugin of another kind is not one of this kind.
    crom::Component node(
      "recovery_node", "/", Parameters().set("recovery_manager.evaluator_types", Names{"x"})
      .set("recovery_manager.x.plugin", kDummyMitigation).arguments());
    DiagnosticRecoveryManager manager;
    EXPECT_THROW(manager.initialize(node, "recovery_manager"), std::runtime_error);
  }
  {
    // One that refuses its parameters.
    crom::Component node(
      "recovery_node", "/", mitigations({"x"}).set("recovery_manager.x.cycles", -1).arguments());
    DiagnosticRecoveryManager manager;
    EXPECT_THROW(manager.initialize(node, "recovery_manager"), std::runtime_error);
  }
  for (const double age : {0.0, -1.0}) {
    crom::Component node(
      "recovery_node", "/", Parameters().set("recovery_manager.command_max_age", age).arguments());
    DiagnosticRecoveryManager manager;
    EXPECT_THROW(manager.initialize(node, "recovery_manager"), std::runtime_error) << age;
  }
}

TEST_F(ManagerTest, EvaluatorsSayTheirDiagnosticsWithTheNameOfThePlugin)
{
  start(
    Parameters().set("recovery_manager.evaluator_types", Names{"fine", "broken"})
    .set("recovery_manager.fine.plugin", kDummyEvaluator)
    .set("recovery_manager.broken.plugin", kDummyEvaluator)
    .set("recovery_manager.broken.level", 2).set("recovery_manager.broken.message", "it broke")
    .set("recovery_manager.broken.hardware_id", "thing"));
  decide();
  const auto fine = said("recovery_manager.fine");
  ASSERT_TRUE(fine);
  EXPECT_EQ(fine->level, DiagnosticStatus::OK);
  EXPECT_EQ(fine->message, "dummy evaluator: nothing checked");
  const auto broken = said("recovery_manager.broken");
  ASSERT_TRUE(broken);
  EXPECT_EQ(broken->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(broken->message, "it broke");
  EXPECT_EQ(broken->hardware_id, "thing");
  // An error with no mitigation for it: nothing at work, and the mission is held.
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_TRUE(status().mission_held);
  EXPECT_EQ(system_->holds, std::vector<bool>{true});
}

TEST_F(ManagerTest, AMitigationIsSelectedForADiagnosticThatIsNotOkAndRunsUntilItEnds)
{
  start(mitigations({"fix"}));
  decide();
  EXPECT_EQ(status().active_mitigation, "");

  say("planner_state", DiagnosticStatus::ERROR, "planner", "no path");
  decide();
  // Selected and started in this cycle; it does not command the robot.
  EXPECT_EQ(status().active_mitigation, "recovery_manager.fix");
  EXPECT_EQ(status().active_diagnostic, "planner_state");
  EXPECT_EQ(status().episode, 1u);
  EXPECT_EQ(status().control_owner, "controller");
  EXPECT_TRUE(status().mission_held);
  EXPECT_EQ(manager_->get_active_mitigation_name(), "recovery_manager.fix");
  EXPECT_TRUE(reported("DummyMitigation [recovery_manager.fix]: started"));
  // The real-time loop has nothing to do with it.
  EXPECT_FALSE(rt());
  EXPECT_FALSE(takeover());

  // Its first cycle ends it. Nothing is selected in the cycle a mitigation was at work.
  decide();
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_EQ(status().episode, 1u);
  EXPECT_TRUE(reported("stopped"));
  EXPECT_TRUE(status().mission_held) << "the diagnostic is still an error";

  // The diagnostic is still not OK: the mitigation is selected again.
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.fix");
  EXPECT_EQ(status().episode, 2u);
}

TEST_F(ManagerTest, WhenTheDiagnosticIsOkAgainItIsToldAndTheMissionGoesOn)
{
  start(mitigations({"fix"}));
  say("planner_state", DiagnosticStatus::ERROR, "planner");
  decide(2);  // Selected, and ended.
  (void)reports();
  say("planner_state", DiagnosticStatus::OK, "planner");
  decide();
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_FALSE(status().mission_held);
  EXPECT_EQ(system_->holds, (std::vector<bool>{true, false}));
  // Told with a message of level DEBUG, which no report has: who shows them clears them.
  const auto told = reports();
  ASSERT_EQ(told.size(), 1u);
  EXPECT_EQ(told[0].level, Log::DEBUG);
  EXPECT_EQ(told[0].name, "recovery_node");
  EXPECT_EQ(told[0].msg, "planner_state resolved: mitigation finished");
  // Once: it has no history of mitigations any more.
  decide(3);
  EXPECT_TRUE(reports().empty());
}

TEST_F(ManagerTest, ADiagnosticNoMitigationHandledIsNotToldAsResolved)
{
  start(mitigations({"fix"}).set("recovery_manager.fix.hardware_id", "planner"));
  say("battery", DiagnosticStatus::ERROR, "power");
  decide(2);
  EXPECT_EQ(status().active_mitigation, "");
  say("battery", DiagnosticStatus::OK, "power");
  decide(2);
  EXPECT_TRUE(reports().empty());
}

TEST_F(ManagerTest, AWarningIsNotAnErrorButAMitigationMayHandleIt)
{
  start();
  say("sensors", DiagnosticStatus::WARN);
  decide();
  EXPECT_FALSE(status().mission_held) << "a warning does not hold the mission";

  // The dummy mitigation handles anything that is not OK.
  manager_.reset();
  start(mitigations({"fix"}));
  say("sensors", DiagnosticStatus::WARN);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.fix");
  EXPECT_TRUE(status().mission_held) << "held while a mitigation works";
}

TEST_F(ManagerTest, StaleIsAnErrorToo)
{
  start();
  say("sensors", DiagnosticStatus::STALE);
  decide();
  EXPECT_TRUE(status().mission_held);
}

TEST_F(ManagerTest, TheMitigationWithTheLowestPriorityNumberIsTriedFirst)
{
  start(
    mitigations({"late", "soon", "middle"})
    .set("recovery_manager.late.priority", 300).set("recovery_manager.soon.priority", 10)
    .set("recovery_manager.middle.priority", 50));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.soon");
}

TEST_F(ManagerTest, WithTheSamePriorityTheOrderOfTheListDecides)
{
  start(mitigations({"second_in_name", "first_in_name"}));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.second_in_name");
}

TEST_F(ManagerTest, OnlyAMitigationThatCanHandleTheDiagnosticIsSelected)
{
  start(
    mitigations({"for_planner", "for_localizer"})
    .set("recovery_manager.for_planner.hardware_id", "planner")
    .set("recovery_manager.for_planner.priority", 1)
    .set("recovery_manager.for_localizer.hardware_id", "localizer"));
  say("lost", DiagnosticStatus::ERROR, "localizer");
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.for_localizer");
  EXPECT_EQ(status().active_diagnostic, "lost");
}

TEST_F(ManagerTest, DiagnosticsAreLookedAtInTheOrderTheirNamesWereFirstHeard)
{
  start(mitigations({"fix"}));
  // Heard first while OK: its place is kept when it becomes an error later.
  say("first", DiagnosticStatus::OK);
  decide();
  say("second", DiagnosticStatus::ERROR);
  say("first", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_diagnostic, "first");
}

TEST_F(ManagerTest, AMitigationThatFailsIsNotTriedAgainOnThatDiagnosticAndTheNextOneIs)
{
  start(
    mitigations({"weak", "strong"}).set("recovery_manager.weak.priority", 1)
    .set("recovery_manager.weak.should_fail", true));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.weak");
  decide();  // It fails.
  EXPECT_EQ(status().active_mitigation, "");
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.strong");
  decide();  // It succeeds; the diagnostic is still an error.
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.strong") << "never the one that failed";
  EXPECT_EQ(status().episode, 3u);
}

TEST_F(ManagerTest, WhenEveryMitigationFailedNothingIsSelectedUntilTheDiagnosticIsOk)
{
  start(mitigations({"weak"}).set("recovery_manager.weak.should_fail", true));
  say("x", DiagnosticStatus::ERROR);
  decide(2);  // Selected, failed.
  decide(5);
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_EQ(status().episode, 1u);
  EXPECT_TRUE(status().mission_held);

  // OK, and an error again: it gets another chance.
  say("x", DiagnosticStatus::OK);
  decide();
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.weak");
  EXPECT_EQ(status().episode, 2u);
}

TEST_F(ManagerTest, AFailureOnOneDiagnosticDoesNotExcludeTheMitigationOnAnother)
{
  start(mitigations({"weak"}).set("recovery_manager.weak.should_fail", true));
  say("x", DiagnosticStatus::ERROR);
  decide(2);
  say("y", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.weak");
  EXPECT_EQ(status().active_diagnostic, "y");
}

TEST_F(ManagerTest, OnlyOneMitigationWorksAtATimeAndNothingPreemptsIt)
{
  start(
    mitigations({"slow", "urgent"}).set("recovery_manager.slow.cycles", 5)
    .set("recovery_manager.slow.hardware_id", "minor")
    .set("recovery_manager.urgent.hardware_id", "major")
    .set("recovery_manager.urgent.priority", 1));
  say("small", DiagnosticStatus::ERROR, "minor");
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.slow");
  say("big", DiagnosticStatus::ERROR, "major");
  decide(3);
  EXPECT_EQ(status().active_mitigation, "recovery_manager.slow") << "it is not preempted";
  EXPECT_EQ(status().episode, 1u);
  decide(3);  // It ends; nothing is selected in that cycle.
  decide();
  // "small" was heard first and is still an error: its mitigation again, not the urgent one.
  EXPECT_EQ(status().active_diagnostic, "small");
}

TEST_F(ManagerTest, AMitigationThatCommandsTheRobotIsRunByTheRealTimeLoop)
{
  start(
    mitigations({"move"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 3).set("recovery_manager.move.linear_speed", 0.2));
  say("stuck", DiagnosticStatus::ERROR);
  decide();
  // Selected by the loop that decides, which says who commands now...
  EXPECT_EQ(status().active_mitigation, "recovery_manager.move");
  EXPECT_EQ(status().control_owner, "recovery:recovery_manager.move");
  EXPECT_TRUE(reports().empty()) << "...but not started by it";
  EXPECT_FALSE(takeover());

  // Started and cycled where it commands: in real time.
  EXPECT_TRUE(rt());
  auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.2);
  EXPECT_TRUE(rt());
  ASSERT_TRUE(takeover()) << "it commands in every cycle";

  // The loop that decides goes on meanwhile, and selects nothing else.
  decide(2);
  EXPECT_EQ(status().active_mitigation, "recovery_manager.move");
  EXPECT_EQ(status().episode, 1u);
  EXPECT_TRUE(reported("started")) << "what it told in real time is written by the other loop";

  EXPECT_TRUE(rt());  // Third cycle of work.
  EXPECT_TRUE(rt());  // It ends, stopping the robot.
  command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  EXPECT_FALSE(rt()) << "it is over: nothing commands";
  EXPECT_FALSE(takeover());

  // The loop that decides learns how it ended.
  decide();
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_EQ(status().control_owner, "controller");
  EXPECT_TRUE(reported("stopped"));
}

TEST_F(ManagerTest, AMitigationInRealTimeIsStartedOnceHoweverOftenEachLoopRuns)
{
  start(
    mitigations({"move"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 1000));
  say("stuck", DiagnosticStatus::ERROR);
  decide(5);
  rt(20);
  decide(5);
  rt(20);
  decide();
  int started = 0;
  for (const auto & text : report_texts()) {
    started += text.find("started") != std::string::npos ? 1 : 0;
  }
  EXPECT_EQ(started, 1);
  EXPECT_EQ(status().episode, 1u);
  EXPECT_EQ(status().active_mitigation, "recovery_manager.move");
}

TEST_F(ManagerTest, AMitigationInRealTimeThatFailsIsExcludedAsAnyOther)
{
  start(
    mitigations({"move", "other"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.should_fail", true).set("recovery_manager.move.priority", 1));
  say("stuck", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.move");
  rt();  // Started, cycled, failed.
  decide();
  EXPECT_EQ(status().active_mitigation, "");
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.other");
  EXPECT_EQ(status().control_owner, "controller") << "this one does not command";
}

TEST_F(ManagerTest, AMitigationInRealTimeRunsAgainForTheSameDiagnostic)
{
  start(mitigations({"move"}).set("recovery_manager.move.requires_control", true));
  say("stuck", DiagnosticStatus::ERROR);
  for (std::uint64_t episode = 1; episode <= 3; ++episode) {
    decide();
    EXPECT_EQ(status().episode, episode);
    EXPECT_EQ(status().control_owner, "recovery:recovery_manager.move");
    EXPECT_TRUE(rt());
    EXPECT_FALSE(rt());
    decide();
    EXPECT_EQ(status().active_mitigation, "");
  }
}

TEST_F(ManagerTest, AMitigationWhoseCycleThrowsFailsAndTheRobotIsStopped)
{
  start(
    mitigations({"move"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.throw_in_cycle", true));
  say("stuck", DiagnosticStatus::ERROR);
  decide();
  easynav::testing::LogCapture log;
  EXPECT_TRUE(rt());
  const auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  EXPECT_EQ(log.count({"on_cycle() of mitigation [recovery_manager.move]", "failing safe"},
    "ERROR"), 1u);
  decide(3);
  EXPECT_EQ(status().active_mitigation, "") << "failed: not tried again on this diagnostic";
  EXPECT_EQ(status().episode, 1u);
}

TEST_F(ManagerTest, AMitigationThatDoesNotCommandAndThrowsFailsToo)
{
  start(mitigations({"think"}).set("recovery_manager.think.throw_in_cycle", true));
  say("x", DiagnosticStatus::ERROR);
  decide();
  easynav::testing::LogCapture log;
  decide(4);
  EXPECT_EQ(log.count({"on_cycle() of mitigation [recovery_manager.think]"}, "ERROR"), 1u);
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_EQ(status().episode, 1u);
  EXPECT_FALSE(takeover()) << "it never commanded the robot, not even to stop";
}

TEST_F(ManagerTest, TheMissionIsHeldWhileAMitigationWorksOrAnythingIsAnError)
{
  start(
    mitigations({"fix"}).set("recovery_manager.fix.cycles", 2)
    .set("recovery_manager.fix.hardware_id", "mine"));
  decide();
  EXPECT_EQ(system_->holds, std::vector<bool>{false});
  // A warning with a mitigation: held while it works, released when it ends.
  say("w", DiagnosticStatus::WARN, "mine");
  decide();
  EXPECT_EQ(system_->holds, (std::vector<bool>{false, true}));
  say("w", DiagnosticStatus::OK, "mine");
  decide(2);
  EXPECT_EQ(system_->holds, (std::vector<bool>{false, true})) << "still at work";
  decide();
  EXPECT_EQ(system_->holds, (std::vector<bool>{false, true, false}));
  // An error of somebody else, that nothing here handles: held as long as it lasts.
  say("far", DiagnosticStatus::ERROR, "theirs");
  decide(3);
  EXPECT_EQ(system_->holds, (std::vector<bool>{false, true, false, true}));
  say("far", DiagnosticStatus::OK, "theirs");
  decide();
  EXPECT_EQ(system_->holds, (std::vector<bool>{false, true, false, true, false}));
  // Told only when it changes.
  decide(5);
  EXPECT_EQ(system_->holds.size(), 5u);
}

TEST_F(ManagerTest, AMitigationCanHaveTheMissionAbortedWithTheErrorsAsTheReason)
{
  start(mitigations({"give_up"}).set("recovery_manager.give_up.cancel_mission", true));
  say("lost", DiagnosticStatus::ERROR, "localizer", "particle filter diverged");
  say("fine", DiagnosticStatus::OK);
  say("warned", DiagnosticStatus::WARN, "", "not an error");
  say("blind", DiagnosticStatus::STALE, "sensors", "no data");
  decide();
  ASSERT_EQ(system_->aborted.size(), 1u);
  // In the order their names were first heard: here, the one of the message they came in.
  EXPECT_EQ(system_->aborted[0], "blind (no data); lost (particle filter diverged)");
  // Once per request.
  decide();
  EXPECT_EQ(system_->aborted.size(), 1u);
}

TEST_F(ManagerTest, AMitigationInRealTimeCanHaveTheMissionAbortedToo)
{
  start(
    mitigations({"give_up"}).set("recovery_manager.give_up.cancel_mission", true)
    .set("recovery_manager.give_up.requires_control", true)
    .set("recovery_manager.give_up.cycles", 100));
  say("lost", DiagnosticStatus::ERROR, "localizer", "diverged");
  decide();
  EXPECT_TRUE(system_->aborted.empty()) << "it has not started yet";
  rt();
  EXPECT_TRUE(system_->aborted.empty()) << "only the loop that decides touches the mission";
  decide();
  ASSERT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->aborted[0], "lost (diverged)");
}

TEST_F(ManagerTest, AMitigationCanHaveEasyNavTerminatedOnce)
{
  start(
    mitigations({"end"}).set("recovery_manager.end.shutdown_reason", "the drivers are gone"));
  say("graph", DiagnosticStatus::ERROR);
  decide();
  ASSERT_EQ(system_->shutdowns.size(), 1u);
  EXPECT_EQ(system_->shutdowns[0], "the drivers are gone");
  decide(6);  // Selected again and again: asked for only once.
  EXPECT_EQ(system_->shutdowns.size(), 1u);
}

TEST_F(ManagerTest, AMitigationInRealTimeCanHaveEasyNavTerminatedToo)
{
  start(
    mitigations({"end"}).set("recovery_manager.end.shutdown_reason", "the drivers are gone")
    .set("recovery_manager.end.requires_control", true).set("recovery_manager.end.cycles", 100));
  say("graph", DiagnosticStatus::ERROR);
  decide();
  rt(3);
  EXPECT_TRUE(system_->shutdowns.empty());
  decide();
  ASSERT_EQ(system_->shutdowns.size(), 1u);
  EXPECT_EQ(system_->shutdowns[0], "the drivers are gone");
}

TEST_F(ManagerTest, WhatItIsDoingIsToldWhenItChangesAndAsTextForPeople)
{
  start(mitigations({"fix"}).set("recovery_manager.fix.cycles", 3));
  auto view = easynav_.connect_in<crom::std_msgs::msg::String>("recovery_status/stringview");
  decide();
  ASSERT_NE(view.get(), nullptr);
  EXPECT_EQ(view.get()->data, "Control: controller, no mitigation at work, mission not held");
  ASSERT_NE(status_in_.get(), nullptr);
  decide(3);
  EXPECT_FALSE(status_in_.updated()) << "nothing changed: nothing told";
  EXPECT_FALSE(view.updated());

  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_TRUE(status_in_.updated());
  EXPECT_EQ(
    view.get()->data,
    "Control: controller, mitigation [recovery_manager.fix] at work for [x] (#1), mission held");
  (void)status_in_.get();
  decide();
  EXPECT_FALSE(status_in_.updated());
}

TEST_F(ManagerTest, TheTextOfAStatusSaysEverything)
{
  crom::easynav_interfaces::msg::RecoveryStatus status;
  status.control_owner = "recovery:recovery_manager.advance";
  status.active_mitigation = "recovery_manager.advance";
  status.active_diagnostic = "recovery_manager.stuck";
  status.episode = 7;
  status.mission_held = true;
  status.reconfigured_parameters = {"controller_node/robot_limits.max_linear_vel", "a/b"};
  EXPECT_EQ(
    easynav_diagnostic_recovery::to_text(status),
    "Control: recovery:recovery_manager.advance, mitigation [recovery_manager.advance] at work "
    "for [recovery_manager.stuck] (#7), mission held, changed: "
    "controller_node/robot_limits.max_linear_vel a/b");
}

TEST_F(ManagerTest, ASecondManagerStartsCleanWhateverTheFirstLeft)
{
  start(mitigations({"fix"}).set("recovery_manager.fix.cycles", 100));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(status().active_mitigation, "recovery_manager.fix");
  // EasyNav is reconfigured: the plugin is made again.
  manager_.reset();
  node_.reset();
  say("x", DiagnosticStatus::OK);
  start(mitigations({"fix"}));
  decide();
  EXPECT_EQ(status().active_mitigation, "");
  EXPECT_EQ(status().control_owner, "controller");
  EXPECT_FALSE(status().mission_held);
  EXPECT_EQ(system_->holds.back(), false);
}

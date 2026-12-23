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
/// how its two loops share the work through the navigation state, and what it asks of the
/// system.

#include <algorithm>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav::NavState;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using easynav_diagnostic_recovery::ActiveMitigation;
using easynav_diagnostic_recovery::DiagnosticRecoveryManager;
using easynav_diagnostic_recovery::MitigationEnd;
namespace keys = easynav_diagnostic_recovery::keys;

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

class DiagnosticRecoveryManagerTest : public recovery_testing::ManagerTest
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

  // The key "recovery.diagnostic_manager.mitigation" as the state has it now.
  ActiveMitigation in_state()
  {
    NavState view = world_.state().view("test");
    return view.get<ActiveMitigation>(keys::kActiveMitigation);
  }
};

}  // namespace

TEST_F(DiagnosticRecoveryManagerTest, configure_no_evaluators)
{
  start();
  EXPECT_EQ(manager_->get_num_safety_reflexes(), 0u);
  EXPECT_EQ(manager_->get_num_evaluators(), 0u);
  EXPECT_EQ(manager_->get_num_mitigations(), 0u);
}

TEST_F(DiagnosticRecoveryManagerTest, WithNothingConfiguredItDoesNothing)
{
  start();
  decide(3);
  EXPECT_FALSE(rt(3));
  EXPECT_EQ(manager_->get_active_mitigation_name(), "");
  EXPECT_EQ(world_.control_owner(), "controller") << "said from its first cycle";
  EXPECT_EQ(active().mitigation, "");
  EXPECT_FALSE(manager_->is_mission_held());
  EXPECT_TRUE(reports().empty());
  EXPECT_FALSE(takeover());
  EXPECT_FALSE(override_command());
  EXPECT_TRUE(world_.said.empty());
  // The hold is released once, at the first update: whatever a previous manager left.
  EXPECT_EQ(system_->holds, std::vector<bool>{false});
  EXPECT_TRUE(system_->aborted.empty());
  EXPECT_TRUE(system_->shutdowns.empty());
}

TEST_F(DiagnosticRecoveryManagerTest, configure_loads_multiple_evaluators)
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

TEST_F(DiagnosticRecoveryManagerTest, configure_fails_with_nonexistent_plugin)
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
}

TEST_F(DiagnosticRecoveryManagerTest, cycle_runs_loaded_evaluators)
{
  start(
    Parameters().set("recovery_manager.evaluator_types", Names{"fine", "broken"})
    .set("recovery_manager.fine.plugin", kDummyEvaluator)
    .set("recovery_manager.broken.plugin", kDummyEvaluator)
    .set("recovery_manager.broken.level", 2).set("recovery_manager.broken.message", "it broke")
    .set("recovery_manager.broken.hardware_id", "thing"));
  decide();
  // In the navigation state, each under its key and in the group.
  EXPECT_EQ(
    world_.state().get_group_keys("diagnostics"),
    (Names{
    "diagnostics.recovery_manager.fine.rate", "diagnostics.recovery_manager.fine",
    "diagnostics.recovery_manager.broken.rate", "diagnostics.recovery_manager.broken"}));
  const auto fine = world_.diagnostic("recovery_manager.fine");
  ASSERT_TRUE(fine);
  EXPECT_EQ(fine->name, "recovery_manager.fine");
  EXPECT_EQ(fine->level, DiagnosticStatus::OK);
  EXPECT_EQ(fine->message, "dummy evaluator: nothing checked");
  const auto broken = world_.diagnostic("recovery_manager.broken");
  ASSERT_TRUE(broken);
  EXPECT_EQ(broken->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(broken->message, "it broke");
  EXPECT_EQ(broken->hardware_id, "thing");
  // An error with no mitigation for it: nothing at work, and the mission is held.
  EXPECT_EQ(active().mitigation, "");
  EXPECT_TRUE(manager_->is_mission_held());
  EXPECT_EQ(system_->holds, std::vector<bool>{true});
  // At their rate (10 Hz), not in every cycle of the manager.
  const std::size_t said = world_.said.size();
  EXPECT_EQ(said, 2u);
  decide(3);
  EXPECT_EQ(world_.said.size(), said);
}

TEST_F(DiagnosticRecoveryManagerTest, AnEvaluatorThatCannotKeepItsFrequencyIsOnlyAWarning)
{
  // Asked for 10 Hz, but its loop only gives it 4 (steps that are exact as numbers).
  start(
    mitigations({"for_errors"})
    .set("recovery_manager.for_errors.hardware_id", "thing")
    .set("recovery_manager.evaluator_types", Names{"slow"})
    .set("recovery_manager.slow.plugin", kDummyEvaluator));
  double time = 1.0;
  const auto run_for = [&](double seconds) {
      for (const double end = time + seconds; time < end; time += 0.25) {
        world_.at(time);
        decide();
      }
    };
  run_for(0.5);
  auto rate = world_.diagnostic("recovery_manager.slow.rate");
  ASSERT_TRUE(rate);
  EXPECT_EQ(rate->level, DiagnosticStatus::OK) << rate->message;
  run_for(10.0);
  rate = world_.diagnostic("recovery_manager.slow.rate");
  ASSERT_TRUE(rate);
  EXPECT_EQ(rate->level, DiagnosticStatus::WARN) << rate->message;
  EXPECT_NE(rate->message.find("freq 10.0 Hz not kept for"), std::string::npos) << rate->message;
  EXPECT_EQ(rate->hardware_id, "recovery_node");
  // Nothing to mitigate, no reason to hold the mission.
  EXPECT_FALSE(manager_->is_mission_held());
  EXPECT_EQ(active().mitigation, "");
  EXPECT_TRUE(system_->shutdowns.empty());

  // The time inactive is not slowness: measured afresh.
  manager_->on_deactivate();
  time += 30.0;
  manager_->on_activate();
  run_for(0.5);
  EXPECT_EQ(world_.diagnostic("recovery_manager.slow.rate")->level, DiagnosticStatus::OK);
}

TEST_F(DiagnosticRecoveryManagerTest, configure_loads_mitigations)
{
  start(mitigations({"mit_a"}));
  EXPECT_EQ(manager_->get_num_mitigations(), 1u);
  EXPECT_TRUE(manager_->get_active_mitigation_name().empty());
}

TEST_F(DiagnosticRecoveryManagerTest, cycle_selects_and_resolves_non_control_mitigation)
{
  start(mitigations({"fix"}));
  decide();
  EXPECT_EQ(active().mitigation, "");

  say("planner_state", DiagnosticStatus::ERROR, "planner", "no path");
  easynav::testing::LogCapture log;
  decide();
  // Selected and started in this cycle; it does not command the robot.
  EXPECT_EQ(manager_->get_active_mitigation_name(), "recovery_manager.fix");
  EXPECT_EQ(active().diagnostic, "planner_state");
  EXPECT_EQ(active().episode, 1u);
  EXPECT_FALSE(active().requires_control);
  EXPECT_EQ(world_.control_owner(), "controller") << "not touched by one that does not command";
  EXPECT_TRUE(manager_->is_mission_held());
  EXPECT_TRUE(reported("DummyMitigation [recovery_manager.fix]: started"));
  EXPECT_EQ(
    log.count(
      {"Selecting mitigation [recovery_manager.fix] for diagnostic [planner_state]: no path"},
      "INFO"), 1u);
  // The real-time loop has nothing to do with it.
  EXPECT_FALSE(rt());
  EXPECT_FALSE(takeover());

  // Its first cycle ends it. Nothing is selected in the cycle a mitigation was at work.
  decide();
  EXPECT_TRUE(manager_->get_active_mitigation_name().empty());
  EXPECT_EQ(active().episode, 1u);
  EXPECT_TRUE(reported("stopped"));
  EXPECT_TRUE(manager_->is_mission_held()) << "the diagnostic is still an error";

  // The diagnostic is still not OK: the mitigation is selected again.
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.fix");
  EXPECT_EQ(active().episode, 2u);
}

TEST_F(DiagnosticRecoveryManagerTest, WhenTheDiagnosticIsOkAgainItIsToldAndTheMissionGoesOn)
{
  start(mitigations({"fix"}));
  say("planner_state", DiagnosticStatus::ERROR, "planner");
  decide(2);  // Selected, and ended.
  (void)reports();
  say("planner_state", DiagnosticStatus::OK, "planner");
  decide();
  EXPECT_EQ(active().mitigation, "");
  EXPECT_FALSE(manager_->is_mission_held());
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

TEST_F(DiagnosticRecoveryManagerTest, ADiagnosticWithoutNameIsCalledByItsKey)
{
  start(mitigations({"fix"}));
  NavState other = world_.state().view("planner_node");
  DiagnosticStatus status;
  status.level = DiagnosticStatus::ERROR;
  status.message = "broken";
  other.set("diagnostics.fake", status);
  other.add_to_group("diagnostics", "diagnostics.fake");
  decide();
  EXPECT_EQ(active().diagnostic, "diagnostics.fake");
  decide();
  (void)reports();
  status.level = DiagnosticStatus::OK;
  other.set("diagnostics.fake", status);
  decide();
  EXPECT_EQ(report_texts(), Names{"diagnostics.fake resolved: mitigation finished"});
}

TEST_F(DiagnosticRecoveryManagerTest, ADiagnosticNoMitigationHandledIsNotToldAsResolved)
{
  start(mitigations({"fix"}).set("recovery_manager.fix.hardware_id", "planner"));
  say("battery", DiagnosticStatus::ERROR, "power");
  decide(2);
  EXPECT_EQ(active().mitigation, "");
  say("battery", DiagnosticStatus::OK, "power");
  decide(2);
  EXPECT_TRUE(reports().empty());
}

TEST_F(DiagnosticRecoveryManagerTest, AWarningIsNotAnErrorButAMitigationMayHandleIt)
{
  start();
  say("sensors", DiagnosticStatus::WARN);
  decide();
  EXPECT_FALSE(manager_->is_mission_held()) << "a warning does not hold the mission";

  // The dummy mitigation handles anything that is not OK.
  start(mitigations({"fix"}));
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.fix");
  EXPECT_TRUE(manager_->is_mission_held()) << "held while a mitigation works";
}

TEST_F(DiagnosticRecoveryManagerTest, StaleIsAnErrorToo)
{
  start();
  say("sensors", DiagnosticStatus::STALE);
  decide();
  EXPECT_TRUE(manager_->is_mission_held());
}

TEST_F(
  DiagnosticRecoveryManagerTest,
  lower_priority_number_is_selected_first_regardless_of_list_order)
{
  start(
    mitigations({"late", "soon", "middle"})
    .set("recovery_manager.late.priority", 300).set("recovery_manager.soon.priority", 10)
    .set("recovery_manager.middle.priority", 50));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.soon");
}

TEST_F(DiagnosticRecoveryManagerTest, equal_priority_falls_back_to_mitigation_types_list_order)
{
  start(mitigations({"second_in_name", "first_in_name"}));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.second_in_name");
}

TEST_F(DiagnosticRecoveryManagerTest, OnlyAMitigationThatCanHandleTheDiagnosticIsSelected)
{
  start(
    mitigations({"for_planner", "for_localizer"})
    .set("recovery_manager.for_planner.hardware_id", "planner")
    .set("recovery_manager.for_planner.priority", 1)
    .set("recovery_manager.for_localizer.hardware_id", "localizer"));
  say("lost", DiagnosticStatus::ERROR, "localizer");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.for_localizer");
  EXPECT_EQ(active().diagnostic, "lost");
}

TEST_F(DiagnosticRecoveryManagerTest, DiagnosticsAreLookedAtInTheOrderOfTheGroup)
{
  start(mitigations({"fix"}));
  // Said first while OK: its place is kept when it becomes an error later.
  say("first", DiagnosticStatus::OK);
  decide();
  say("second", DiagnosticStatus::ERROR);
  say("first", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().diagnostic, "first");
}

TEST_F(DiagnosticRecoveryManagerTest, failed_mitigation_is_excluded_and_next_candidate_takes_over)
{
  start(
    mitigations({"weak", "strong"}).set("recovery_manager.weak.priority", 1)
    .set("recovery_manager.weak.should_fail", true));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.weak");
  decide();  // It fails.
  EXPECT_EQ(active().mitigation, "");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.strong");
  decide();  // It succeeds; the diagnostic is still an error.
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.strong") << "never the one that failed";
  EXPECT_EQ(active().episode, 3u);
}

TEST_F(DiagnosticRecoveryManagerTest, exclusion_is_forgotten_once_diagnostic_is_ok_again)
{
  start(mitigations({"weak"}).set("recovery_manager.weak.should_fail", true));
  say("x", DiagnosticStatus::ERROR);
  decide(2);  // Selected, failed.
  decide(5);
  EXPECT_EQ(active().mitigation, "");
  EXPECT_EQ(active().episode, 1u);
  EXPECT_TRUE(manager_->is_mission_held());

  // OK, and an error again: it gets another chance.
  say("x", DiagnosticStatus::OK);
  decide();
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.weak");
  EXPECT_EQ(active().episode, 2u);
}

TEST_F(DiagnosticRecoveryManagerTest, AFailureOnOneDiagnosticDoesNotExcludeTheMitigationOnAnother)
{
  start(mitigations({"weak"}).set("recovery_manager.weak.should_fail", true));
  say("x", DiagnosticStatus::ERROR);
  decide(2);
  say("y", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.weak");
  EXPECT_EQ(active().diagnostic, "y");
}

TEST_F(DiagnosticRecoveryManagerTest, OnlyOneMitigationWorksAtATimeAndNothingPreemptsIt)
{
  start(
    mitigations({"slow", "urgent"}).set("recovery_manager.slow.cycles", 5)
    .set("recovery_manager.slow.hardware_id", "minor")
    .set("recovery_manager.urgent.hardware_id", "major")
    .set("recovery_manager.urgent.priority", 1));
  say("small", DiagnosticStatus::ERROR, "minor");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.slow");
  say("big", DiagnosticStatus::ERROR, "major");
  decide(3);
  EXPECT_EQ(active().mitigation, "recovery_manager.slow") << "it is not preempted";
  EXPECT_EQ(active().episode, 1u);
  decide(3);  // It ends; nothing is selected in that cycle.
  decide();
  // "small" was said first and is still an error: its mitigation again, not the urgent one.
  EXPECT_EQ(active().diagnostic, "small");
}

TEST_F(DiagnosticRecoveryManagerTest, cycle_rt_is_noop_without_a_control_owning_mitigation)
{
  start(mitigations({"think"}).set("recovery_manager.think.cycles", 100));
  EXPECT_FALSE(rt()) << "before the loop that decides ever ran";
  say("x", DiagnosticStatus::ERROR);
  decide();
  ASSERT_EQ(active().mitigation, "recovery_manager.think");
  EXPECT_FALSE(rt(5)) << "one that does not command is not its work";
  EXPECT_FALSE(takeover());
  EXPECT_FALSE(override_command());
  EXPECT_EQ(world_.control_owner(), "controller");
}

TEST_F(
  DiagnosticRecoveryManagerTest, cycle_rt_drives_control_owning_mitigation_and_resets_owner)
{
  start(
    mitigations({"move"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 3).set("recovery_manager.move.linear_speed", 0.2));
  say("stuck", DiagnosticStatus::ERROR);
  decide();
  // Selected by the loop that decides, which says who commands now...
  EXPECT_EQ(manager_->get_active_mitigation_name(), "recovery_manager.move");
  EXPECT_TRUE(active().requires_control);
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.move");
  EXPECT_EQ(in_state().mitigation, "recovery_manager.move") << "the order, in the state";
  EXPECT_TRUE(world_.reports.empty()) << "...but not started by it";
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
  EXPECT_EQ(active().mitigation, "recovery_manager.move");
  EXPECT_EQ(active().episode, 1u);
  EXPECT_TRUE(reported("started")) << "what it told in real time is published by the other loop";

  EXPECT_TRUE(rt());  // Third cycle of work.
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.move");
  EXPECT_TRUE(rt());  // It ends, stopping the robot.
  command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  EXPECT_EQ(world_.control_owner(), "controller") << "given back at once, in real time";
  EXPECT_FALSE(rt()) << "it is over: nothing commands";
  EXPECT_FALSE(takeover());

  // The loop that decides learns how it ended.
  EXPECT_EQ(manager_->get_active_mitigation_name(), "recovery_manager.move");
  decide();
  EXPECT_TRUE(manager_->get_active_mitigation_name().empty());
  EXPECT_EQ(in_state().mitigation, "");
  EXPECT_EQ(world_.control_owner(), "controller");
  EXPECT_TRUE(reported("stopped"));
}

TEST_F(DiagnosticRecoveryManagerTest, AMitigationInRealTimeIsStartedOnceHoweverOftenEachLoopRuns)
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
  EXPECT_EQ(world_.reports.size(), 1u);
  EXPECT_EQ(active().episode, 1u);
  EXPECT_EQ(active().mitigation, "recovery_manager.move");
  EXPECT_EQ(world_.commands.size(), 40u) << "a command in every real-time cycle";
}

TEST_F(DiagnosticRecoveryManagerTest, AMitigationInRealTimeThatFailsIsExcludedAsAnyOther)
{
  start(
    mitigations({"move", "other"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.should_fail", true).set("recovery_manager.move.priority", 1));
  say("stuck", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.move");
  rt();  // Started, cycled, failed.
  decide();
  EXPECT_EQ(active().mitigation, "");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.other");
  EXPECT_EQ(world_.control_owner(), "controller") << "this one does not command";
}

TEST_F(DiagnosticRecoveryManagerTest, AMitigationInRealTimeRunsAgainForTheSameDiagnostic)
{
  start(mitigations({"move"}).set("recovery_manager.move.requires_control", true));
  say("stuck", DiagnosticStatus::ERROR);
  for (std::uint64_t episode = 1; episode <= 3; ++episode) {
    decide();
    EXPECT_EQ(active().episode, episode);
    EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.move");
    EXPECT_TRUE(rt());
    EXPECT_EQ(world_.control_owner(), "controller");
    EXPECT_FALSE(rt());
    decide();
    EXPECT_EQ(active().mitigation, "");
  }
}

TEST_F(DiagnosticRecoveryManagerTest, TheEndOfAMitigationInRealTimeIsHeardOnceAndNeverLost)
{
  start(mitigations({"move"}).set("recovery_manager.move.requires_control", true));
  say("stuck", DiagnosticStatus::ERROR);
  decide();
  rt();  // Episode 1 starts and ends.
  // However late the loop that decides comes, the end is there: the state keeps it.
  rt(50);
  decide();
  EXPECT_EQ(active().mitigation, "");
  // The same end, still in the state, is not that of the next episode.
  decide();
  EXPECT_EQ(active().episode, 2u);
  EXPECT_EQ(active().mitigation, "recovery_manager.move");
  decide(10);
  EXPECT_EQ(active().mitigation, "recovery_manager.move") << "not ended by the end of #1";
  EXPECT_EQ(active().episode, 2u);
  rt();
  decide();
  EXPECT_EQ(active().mitigation, "");
}

TEST_F(DiagnosticRecoveryManagerTest, WhatAnotherManagerLeftInTheStateIsNotAnOrderNorAnEnd)
{
  start(
    mitigations({"move"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 100));
  // An order and an end of a manager that is gone, with the numbers this one will use.
  NavState & state = world_.recovery().main();
  ActiveMitigation stale;
  stale.instance = 0;
  stale.episode = 1;
  stale.mitigation = "recovery_manager.move";
  stale.requires_control = true;
  state.set(keys::kActiveMitigation, stale);
  state.set(keys::kMitigationEnded, MitigationEnd{0, 1, true});
  EXPECT_FALSE(rt(3)) << "not its order";
  EXPECT_TRUE(world_.reports.empty());

  say("stuck", DiagnosticStatus::ERROR);
  decide();
  ASSERT_EQ(active().episode, 1u);
  decide(3);
  EXPECT_EQ(active().mitigation, "recovery_manager.move") << "not its end";
  EXPECT_TRUE(rt());
  EXPECT_EQ(world_.reports.size(), 1u);
}

TEST_F(DiagnosticRecoveryManagerTest, AnyInterleavingOfTheTwoLoopsStartsAndEndsEachMitigationOnce)
{
  start(
    mitigations({"move"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 2));
  say("stuck", DiagnosticStatus::ERROR);
  std::mt19937 random(7);
  std::uint64_t last_episode = 0;
  for (int i = 0; i < 400; ++i) {
    if (random() % 3 == 0) {
      decide(1 + random() % 3);
    } else {
      rt(1 + random() % 4);
    }
    const std::uint64_t episode = active().episode;
    EXPECT_GE(episode, last_episode);
    EXPECT_LE(episode, last_episode + 1) << "one at a time";
    last_episode = episode;
  }
  // The diagnostic is OK at last: what is at work ends, and nothing else is selected.
  say("stuck", DiagnosticStatus::OK);
  for (int i = 0; i < 3; ++i) {
    rt(4);
    decide(2);
  }
  ASSERT_GT(last_episode, 10u);
  EXPECT_EQ(active().mitigation, "");
  int started = 0, stopped = 0;
  for (const auto & report : world_.reports) {
    started += report.msg.find("started") != std::string::npos ? 1 : 0;
    stopped += report.msg.find("stopped") != std::string::npos ? 1 : 0;
  }
  // The state keeps the last report of a cycle: a start and its stop never share one here.
  EXPECT_EQ(started, static_cast<int>(active().episode));
  EXPECT_EQ(stopped, static_cast<int>(active().episode));
  // Three commands per episode: two of work and the stop.
  EXPECT_EQ(world_.commands.size(), 3u * active().episode);
  EXPECT_EQ(world_.control_owner(), "controller");
}

TEST_F(DiagnosticRecoveryManagerTest, TheTwoLoopsRunAtOnceEachInItsThread)
{
  start(
    mitigations({"move", "think"}).set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 2).set("recovery_manager.move.hardware_id", "motion")
    .set("recovery_manager.think.hardware_id", "mind")
    .set("recovery_manager.safety_reflex_types", Names{"guard"})
    .set("recovery_manager.guard.plugin", kDummyReflex)
    .set("recovery_manager.guard.trigger", true));
  say("stuck", DiagnosticStatus::ERROR, "motion");
  say("lost", DiagnosticStatus::ERROR, "mind");
  rt();  // The component is active before the two threads run it.
  // Each loop with its own view, as in EasyNav; the controller takes in the real-time one.
  NavState controller = world_.state().view("controller_node");
  std::uint64_t commands = 0, overrides = 0;
  std::thread real_time([&] {
      easynav::testing::in_rt_cycles(
        *node_, [&](crom::Cycle & cycle) {
          manager_->internal_update_rt(cycle, world_.recovery().begin_rt());
          controller.begin_cycle();
          using easynav::VelocitySource;
          commands += easynav::velocity_command::take(controller, VelocitySource::TAKEOVER) ? 1 : 0;
          overrides += easynav::velocity_command::take(controller,
        VelocitySource::OVERRIDE) ? 1 : 0;
        }, 600);
    });
  easynav::testing::in_cycles(
    *node_, [&](crom::Cycle & cycle) {
      manager_->internal_update(cycle, world_.recovery().begin());
    }, 300);
  real_time.join();

  EXPECT_EQ(overrides, 600u) << "the reflex, in every real-time cycle";
  const std::uint64_t episodes = active().episode;
  EXPECT_GT(episodes, 5u);
  // The diagnostics are OK at last: what is at work ends, and nothing else is selected.
  say("stuck", DiagnosticStatus::OK, "motion");
  say("lost", DiagnosticStatus::OK, "mind");
  for (int i = 0; i < 3; ++i) {
    rt(4);
    decide(2);
  }
  EXPECT_EQ(active().mitigation, "");
  EXPECT_EQ(world_.control_owner(), "controller");
  EXPECT_FALSE(manager_->is_mission_held());
  // Every run of the one that commands was whole: two commands of work and the stop.
  EXPECT_EQ((commands + world_.commands.size()) % 3, 0u);
  EXPECT_GT(commands, 0u);
}

TEST_F(DiagnosticRecoveryManagerTest, AMitigationWhoseCycleThrowsFailsAndTheRobotIsStopped)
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
  EXPECT_EQ(active().mitigation, "") << "failed: not tried again on this diagnostic";
  EXPECT_EQ(active().episode, 1u);
}

TEST_F(DiagnosticRecoveryManagerTest, AMitigationThatDoesNotCommandAndThrowsFailsToo)
{
  start(mitigations({"think"}).set("recovery_manager.think.throw_in_cycle", true));
  say("x", DiagnosticStatus::ERROR);
  decide();
  easynav::testing::LogCapture log;
  decide(4);
  EXPECT_EQ(log.count({"on_cycle() of mitigation [recovery_manager.think]"}, "ERROR"), 1u);
  EXPECT_EQ(active().mitigation, "");
  EXPECT_EQ(active().episode, 1u);
  EXPECT_FALSE(takeover()) << "it never commanded the robot, not even to stop";
}

TEST_F(DiagnosticRecoveryManagerTest, TheMissionIsHeldWhileAMitigationWorksOrAnythingIsAnError)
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

TEST_F(DiagnosticRecoveryManagerTest, AMitigationCanHaveTheMissionAbortedWithTheErrorsAsTheReason)
{
  start(mitigations({"give_up"}).set("recovery_manager.give_up.cancel_mission", true));
  say("lost", DiagnosticStatus::ERROR, "localizer", "particle filter diverged");
  say("fine", DiagnosticStatus::OK);
  say("warned", DiagnosticStatus::WARN, "", "not an error");
  say("blind", DiagnosticStatus::STALE, "sensors", "no data");
  decide();
  ASSERT_EQ(system_->aborted.size(), 1u);
  // In the order of the group: that in which they were first said.
  EXPECT_EQ(system_->aborted[0], "lost (particle filter diverged); blind (no data)");
  EXPECT_FALSE(world_.cancel_requested()) << "the request is consumed";
  // Once per request.
  decide();
  EXPECT_EQ(system_->aborted.size(), 1u);
}

TEST_F(DiagnosticRecoveryManagerTest, AMitigationInRealTimeCanHaveTheMissionAbortedToo)
{
  start(
    mitigations({"give_up"}).set("recovery_manager.give_up.cancel_mission", true)
    .set("recovery_manager.give_up.requires_control", true)
    .set("recovery_manager.give_up.cycles", 100));
  say("lost", DiagnosticStatus::ERROR, "localizer", "diverged");
  decide();
  EXPECT_TRUE(system_->aborted.empty()) << "it has not started yet";
  rt();
  EXPECT_TRUE(world_.cancel_requested());
  EXPECT_TRUE(system_->aborted.empty()) << "only the loop that decides touches the mission";
  decide();
  ASSERT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->aborted[0], "lost (diverged)");
  EXPECT_FALSE(world_.cancel_requested());
}

TEST_F(DiagnosticRecoveryManagerTest, AMitigationCanHaveEasyNavTerminatedOnce)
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

TEST_F(DiagnosticRecoveryManagerTest, AMitigationInRealTimeCanHaveEasyNavTerminatedToo)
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

TEST_F(DiagnosticRecoveryManagerTest, cycle_publishes_diagnostics_group_to_diagnostics_topic)
{
  start(
    Parameters().set("recovery_manager.evaluator_types", Names{"broken"})
    .set("recovery_manager.broken.plugin", kDummyEvaluator)
    .set("recovery_manager.broken.level", 2).set("recovery_manager.broken.message", "it broke")
    .set("recovery_manager.broken.hardware_id", "thing")
    .set("recovery_manager.safety_reflex_types", Names{"guard"})
    .set("recovery_manager.guard.plugin", kDummyReflex));
  say("my_eval", DiagnosticStatus::ERROR, "planner");
  rt();
  decide();
  // Those of its plugins, as the navigation state has them.
  const auto broken = said("recovery_manager.broken");
  ASSERT_TRUE(broken);
  EXPECT_EQ(broken->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(broken->message, "it broke");
  EXPECT_EQ(broken->hardware_id, "thing");
  const auto guard = said("recovery_manager.guard");
  ASSERT_TRUE(guard);
  EXPECT_EQ(guard->hardware_id, "safety_reflex");
  // Not those of the rest of EasyNav: each part says its own on "diagnostics".
  EXPECT_FALSE(said("my_eval"));
}

TEST_F(DiagnosticRecoveryManagerTest, DiagnosticStatusIsHumanReadableInDebugString)
{
  start();
  DiagnosticStatus status;
  status.level = DiagnosticStatus::ERROR;
  status.name = "my_eval";
  status.hardware_id = "planner";
  status.message = "planner produced an empty path";
  crom::diagnostic_msgs::msg::KeyValue value;
  value.key = "attempts";
  value.value = "3";
  status.values.push_back(value);

  NavState nav_state;
  nav_state.set("diagnostics.my_eval", status);
  EXPECT_EQ(
    nav_state.debug_string(),
    "diagnostics.my_eval = ERROR [my_eval] (planner): planner produced an empty path "
    "{attempts=3}\n");
  status.level = 9;
  status.hardware_id.clear();
  status.values.clear();
  nav_state.set("diagnostics.my_eval", status);
  NavState later = nav_state.view("test");
  EXPECT_EQ(
    later.debug_string(),
    "diagnostics.my_eval = UNKNOWN(9) [my_eval]: planner produced an empty path\n");
}

TEST_F(DiagnosticRecoveryManagerTest, WhatItWorksOnIsInTheNavigationStateForPeople)
{
  start(mitigations({"fix"}).set("recovery_manager.fix.cycles", 3));
  decide();
  const auto text = [this] {
      NavState view = world_.state().view("test");
      return view.debug_string();
    };
  EXPECT_NE(text().find("control_owner = controller\n"), std::string::npos) << text();
  EXPECT_NE(
    text().find("recovery.diagnostic_manager.mitigation = no mitigation at work\n"),
    std::string::npos) << text();

  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_NE(
    text().find(
      "recovery.diagnostic_manager.mitigation = mitigation [recovery_manager.fix] at work for "
      "[x] (#1)\n"), std::string::npos) << text();
  EXPECT_NE(
    text().find("mitigation.pending_report = #"), std::string::npos) << text();
  EXPECT_NE(
    text().find("[recovery_manager.fix] DummyMitigation [recovery_manager.fix]: started\n"),
    std::string::npos) << text();

  ActiveMitigation moving;
  moving.mitigation = "recovery_manager.advance";
  moving.diagnostic = "recovery_manager.stuck";
  moving.episode = 7;
  moving.requires_control = true;
  EXPECT_EQ(
    easynav_diagnostic_recovery::to_text(moving),
    "mitigation [recovery_manager.advance] at work for [recovery_manager.stuck] (#7), "
    "commanding the robot");
}

TEST_F(DiagnosticRecoveryManagerTest, ASecondManagerStartsCleanWhateverTheFirstLeft)
{
  start(mitigations({"fix"}).set("recovery_manager.fix.cycles", 100));
  say("x", DiagnosticStatus::ERROR);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.fix");
  (void)reports();
  // EasyNav is configured again: the plugin is made again, on the same navigation state.
  say("x", DiagnosticStatus::OK);
  start(mitigations({"fix"}));
  decide();
  EXPECT_EQ(active().mitigation, "");
  EXPECT_EQ(active().episode, 0u);
  EXPECT_EQ(in_state().mitigation, "");
  EXPECT_EQ(world_.control_owner(), "controller");
  EXPECT_FALSE(manager_->is_mission_held());
  EXPECT_EQ(system_->holds.back(), false);
  EXPECT_TRUE(reports().empty()) << "what the first reported is not told again";
}

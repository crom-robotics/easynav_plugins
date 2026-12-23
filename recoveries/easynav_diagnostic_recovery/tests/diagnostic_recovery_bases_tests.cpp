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
/// \brief What plugins of the recovery system stand on: how they read the navigation
/// state, and the three base classes with their contracts.

#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav::NavState;
using easynav_diagnostic_recovery::Diagnostics;
using easynav_diagnostic_recovery::DiagnosticsReader;
using easynav_diagnostic_recovery::RecoveryStatus;
using easynav_diagnostic_recovery::value_of;
using recovery_testing::at;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;
using recovery_testing::TestState;
using recovery_testing::TwistStamped;
namespace keys = easynav_diagnostic_recovery::keys;

namespace
{

// An evaluator that does what the test says.
class TestEvaluator : public easynav_diagnostic_recovery::RecoveryEvaluatorBase
{
public:
  void on_initialize() override {++initialized;}
  void on_activate() override {++activated;}
  void on_deactivate() override {++deactivated;}

  int initialized {0};
  int activated {0};
  int deactivated {0};
  int updates {0};
  bool fail {false};
  DiagnosticStatus to_say;
  std::vector<crom::Time> times;
  // What it saw of the rest of EasyNav in its last update.
  bool goals {false};
  bool paused {false};
  std::size_t diagnostics_seen {0};
  std::size_t sensors_seen {0};
  std::string owner;

  using RecoveryPluginBase::diagnostic_key;
  using RecoveryPluginBase::tf;

protected:
  void update(NavState & nav_state) override
  {
    ++updates;
    times.push_back(now());
    goals = easynav_diagnostic_recovery::has_goals(nav_state);
    paused = easynav_diagnostic_recovery::paused(nav_state);
    diagnostics_seen = diagnostics(nav_state).size();
    sensors_seen = point_perceptions(nav_state).size();
    owner = easynav_diagnostic_recovery::control_owner(nav_state);
    if (fail) {throw std::runtime_error("evaluator broke");}
    publish_diagnostic(nav_state, to_say);
  }
};

// A mitigation that does what the test says.
class TestMitigation : public easynav_diagnostic_recovery::RecoveryMitigationBase
{
public:
  bool can_handle(const DiagnosticStatus & status) const override
  {
    return status.level >= DiagnosticStatus::ERROR;
  }
  bool requires_control() const override {return control;}

  bool control {true};
  bool fail_start {false};
  bool fail_cycle {false};
  bool fail_stop {false};
  RecoveryStatus result {RecoveryStatus::RUNNING};
  int started {0};
  int cycled {0};
  int stopped {0};
  // The transforms it was given in its last cycle.
  crom::Tf * transforms {nullptr};

  using RecoveryMitigationBase::cancel_mission;
  using RecoveryMitigationBase::command_velocity;
  using RecoveryMitigationBase::report;
  using RecoveryMitigationBase::request_shutdown;
  using RecoveryMitigationBase::stop_robot;
  using MethodBase::get_rt_tf;
  using MethodBase::get_tf;

protected:
  void on_start(NavState &) override
  {
    ++started;
    if (fail_start) {throw std::runtime_error("start broke");}
  }
  RecoveryStatus on_cycle(NavState &) override
  {
    ++cycled;
    transforms = &tf();
    if (fail_cycle) {throw std::runtime_error("cycle broke");}
    return result;
  }
  void on_stop(NavState &) override
  {
    ++stopped;
    if (fail_stop) {throw std::runtime_error("stop broke");}
  }
};

// A reflex that does what the test says.
class TestReflex : public easynav_diagnostic_recovery::SafetyReflexBase
{
public:
  bool trigger {false};
  bool fail_check {false};
  bool fail_mitigate {false};
  int checked {0};
  int mitigated {0};
  std::optional<TwistStamped> seen;

  using SafetyReflexBase::commanded_velocity;
  using SafetyReflexBase::override_velocity;

protected:
  bool check(NavState & nav_state) override
  {
    ++checked;
    seen = commanded_velocity(nav_state);
    if (fail_check) {throw std::runtime_error("check broke");}
    return trigger;
  }
  void mitigate(NavState & nav_state) override
  {
    ++mitigated;
    if (fail_mitigate) {throw std::runtime_error("mitigate broke");}
    stop_robot(nav_state);
  }
};

class RecoveryBasesTestCase : public ::testing::Test
{
protected:
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // One update of an evaluator, at the time of the test.
  void update(TestEvaluator & evaluator)
  {
    test_.run(node_, [&](NavState & nav_state) {evaluator.internal_update(nav_state);});
  }

  // One real-time cycle of a reflex; whether it commanded the robot.
  bool cycle(TestReflex & reflex)
  {
    return test_.run_rt(
      node_, [&](NavState & nav_state) {return reflex.internal_check_and_mitigate(nav_state);});
  }

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_node", "/", Parameters().set("slow.freq", 50.0).arguments()};
  TestState test_;
};

}  // namespace

// ---------------------------------------------------------------------------------------
// What plugins read of the navigation state

TEST_F(RecoveryBasesTestCase, WithNothingInTheStateThereIsNoMission)
{
  const NavState & state = test_.recovery().begin();
  EXPECT_EQ(easynav_diagnostic_recovery::robot_pose(state), nullptr);
  EXPECT_EQ(easynav_diagnostic_recovery::goals(state), nullptr);
  EXPECT_FALSE(easynav_diagnostic_recovery::has_goals(state));
  EXPECT_FALSE(easynav_diagnostic_recovery::paused(state));
  EXPECT_EQ(easynav_diagnostic_recovery::path(state), nullptr);
  EXPECT_EQ(easynav_diagnostic_recovery::controller_command(state), nullptr);
  EXPECT_EQ(easynav_diagnostic_recovery::control_owner(state), "controller");
}

TEST_F(RecoveryBasesTestCase, WhatTheRestOfEasyNavLeftIsRead)
{
  test_.at(4.0);
  test_.set_pose(1.0, -2.0, 0.5, 0.3, -0.1);
  test_.set_goals(0);
  test_.set_path(0);
  test_.set_controller_command(0.2, 0.0, 0.4);
  test_.set_control_owner("recovery:recovery_manager.advance");
  {
    const NavState & state = test_.recovery().begin();
    const auto * pose = easynav_diagnostic_recovery::robot_pose(state);
    ASSERT_NE(pose, nullptr);
    EXPECT_DOUBLE_EQ(pose->pose.pose.position.x, 1.0);
    EXPECT_DOUBLE_EQ(pose->pose.pose.position.y, -2.0);
    EXPECT_DOUBLE_EQ(pose->twist.twist.linear.x, 0.3);
    EXPECT_EQ(easynav::to_time(pose->header.stamp), at(4.0));
    ASSERT_NE(easynav_diagnostic_recovery::goals(state), nullptr);
    EXPECT_FALSE(easynav_diagnostic_recovery::has_goals(state)) << "a mission with none left";
    ASSERT_NE(easynav_diagnostic_recovery::path(state), nullptr);
    EXPECT_TRUE(easynav_diagnostic_recovery::path(state)->poses.empty());
    const auto * command = easynav_diagnostic_recovery::controller_command(state);
    ASSERT_NE(command, nullptr);
    EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.2);
    EXPECT_DOUBLE_EQ(command->twist.angular.z, 0.4);
    EXPECT_EQ(
      easynav_diagnostic_recovery::control_owner(state), "recovery:recovery_manager.advance");
  }
  test_.set_goals(2);
  test_.set_path(7);
  test_.set_paused(true);
  {
    const NavState & state = test_.recovery().begin();
    EXPECT_TRUE(easynav_diagnostic_recovery::has_goals(state));
    EXPECT_EQ(easynav_diagnostic_recovery::path(state)->poses.size(), 7u);
    EXPECT_TRUE(easynav_diagnostic_recovery::paused(state));
  }
  test_.set_paused(false);
  EXPECT_FALSE(easynav_diagnostic_recovery::paused(test_.recovery().begin()));
}

TEST_F(RecoveryBasesTestCase, ACycleKeepsStillWhatItReadAndEachLoopHasItsOwnView)
{
  test_.set_goals(1);
  const NavState & slow = test_.recovery().begin();
  const NavState & fast = test_.recovery().begin_rt();
  ASSERT_TRUE(easynav_diagnostic_recovery::has_goals(slow));
  test_.set_goals(0);
  EXPECT_TRUE(easynav_diagnostic_recovery::has_goals(slow)) << "the same for the whole cycle";
  EXPECT_FALSE(easynav_diagnostic_recovery::has_goals(fast)) << "not read before by this one";
  EXPECT_FALSE(easynav_diagnostic_recovery::has_goals(test_.recovery().begin()));
}

TEST_F(RecoveryBasesTestCase, TheDiagnosticsAreReadInTheOrderOfTheGroup)
{
  DiagnosticsReader reader;
  {
    const Diagnostics none = reader.read(test_.recovery().begin());
    EXPECT_TRUE(none.empty());
    EXPECT_EQ(none.size(), 0u);
    EXPECT_FALSE(none.any_error());
    EXPECT_EQ(none.find("x"), nullptr);
  }
  test_.say("b", DiagnosticStatus::OK, "hw", "fine");
  test_.say("a", DiagnosticStatus::WARN);
  {
    const Diagnostics two = reader.read(test_.recovery().begin());
    ASSERT_EQ(two.size(), 2u);
    std::vector<std::string> names;
    for (const DiagnosticStatus & status : two) {
      names.push_back(status.name);
    }
    EXPECT_EQ(names, (std::vector<std::string>{"b", "a"})) << "as they were first said";
    EXPECT_EQ(*two.entries()[0].key, "diagnostics.b");
    EXPECT_EQ(two.entries()[1].status->level, DiagnosticStatus::WARN);
    ASSERT_NE(two.find("b"), nullptr);
    EXPECT_EQ(two.find("b")->message, "fine");
    EXPECT_FALSE(two.any_error()) << "a warning is not an error";
  }
  // One changes, and keeps its place; another is new.
  test_.say("b", DiagnosticStatus::ERROR, "hw", "broken");
  test_.say("c", DiagnosticStatus::OK);
  {
    const Diagnostics three = reader.read(test_.recovery().begin());
    ASSERT_EQ(three.size(), 3u);
    EXPECT_EQ(three.begin()->name, "b");
    EXPECT_EQ(three.find("b")->message, "broken");
    EXPECT_TRUE(three.any_error());
  }
  test_.say("b", DiagnosticStatus::STALE);
  EXPECT_TRUE(reader.read(test_.recovery().begin()).any_error()) << "stale is an error too";
  test_.say("b", DiagnosticStatus::WARN);
  EXPECT_FALSE(reader.read(test_.recovery().begin()).any_error());
}

TEST_F(RecoveryBasesTestCase, AMemberOfTheGroupWithoutValueIsLeftOut)
{
  NavState other = test_.state().view("planner_node");
  other.add_to_group(keys::kDiagnostics, "diagnostics.late");
  test_.say("here", DiagnosticStatus::OK);
  DiagnosticsReader reader;
  EXPECT_EQ(reader.read(test_.recovery().begin()).size(), 1u);
  other.set("diagnostics.late", status_of("late", DiagnosticStatus::ERROR));
  const Diagnostics both = reader.read(test_.recovery().begin());
  ASSERT_EQ(both.size(), 2u);
  EXPECT_EQ(both.begin()->name, "late") << "its place is that of its key in the group";
}

TEST_F(RecoveryBasesTestCase, TheValuesOfAStatusAsNumbers)
{
  DiagnosticStatus status;
  const auto add = [&status](const std::string & key, const std::string & value) {
      crom::diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
  add("distance", "0.25");
  add("count", "7");
  add("negative", "-3.5e-2");
  add("text", "near");
  add("empty", "");
  add("mixed", "12 cm");
  add("infinite", "inf");
  add("distance", "9.0");  // The first with a key counts

  double value = -1.0;
  EXPECT_TRUE(value_of(status, "distance", value));
  EXPECT_DOUBLE_EQ(value, 0.25);
  EXPECT_TRUE(value_of(status, "count", value));
  EXPECT_DOUBLE_EQ(value, 7.0);
  EXPECT_TRUE(value_of(status, "negative", value));
  EXPECT_DOUBLE_EQ(value, -0.035);
  EXPECT_TRUE(value_of(status, "mixed", value)) << "a number at the start is a number";
  EXPECT_DOUBLE_EQ(value, 12.0);
  EXPECT_TRUE(value_of(status, "infinite", value));
  EXPECT_TRUE(std::isinf(value));

  value = 42.0;
  EXPECT_FALSE(value_of(status, "text", value));
  EXPECT_FALSE(value_of(status, "empty", value));
  EXPECT_FALSE(value_of(status, "missing", value));
  EXPECT_DOUBLE_EQ(value, 42.0) << "left as it was when there is no number";
}

TEST_F(RecoveryBasesTestCase, TheTimeIsThatOfTheCycleUnlessATestPutsAnother)
{
  EXPECT_THROW((void)easynav_diagnostic_recovery::cycle_now(), std::logic_error) << "no cycle";
  crom::Time in_cycle, of_cycle;
  easynav::testing::in_cycles(
    node_, [&](crom::Cycle & cycle) {
      const easynav::CycleInProgress in_progress(cycle);
      in_cycle = easynav_diagnostic_recovery::cycle_now();
      of_cycle = cycle.now();
    });
  EXPECT_EQ(in_cycle, of_cycle);
  test_.at(12.5);
  EXPECT_EQ(easynav_diagnostic_recovery::cycle_now(), at(12.5));
  EXPECT_EQ(test_.now(), at(12.5));
  test_.use_cycle_time();
  EXPECT_THROW((void)easynav_diagnostic_recovery::cycle_now(), std::logic_error);
}

// ---------------------------------------------------------------------------------------
// Evaluators

TEST_F(RecoveryBasesTestCase, EvaluatorInternalUpdateDoesNotRunTooSoon)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "slow");  // slow.freq: 50 Hz, every 20 ms
  ASSERT_DOUBLE_EQ(evaluator.get_frequency(), 50.0);
  test_.at(1.0);
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 1) << "the first cycle is its time";
  update(evaluator);
  test_.at(1.019);
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 1);
}

TEST_F(RecoveryBasesTestCase, EvaluatorInternalUpdateRunsWhenTimeElapsed)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "slow");
  for (const double t : {1.0, 1.02, 1.04, 1.05, 1.06, 1.079, 1.08}) {
    test_.at(t);
    update(evaluator);
  }
  // From its scheduled times, not from when it ran: 1.0, 1.02, 1.04, 1.06, 1.08.
  ASSERT_EQ(evaluator.updates, 5);
  EXPECT_EQ(evaluator.times.back(), at(1.08));
  EXPECT_EQ(evaluator.times[3], at(1.06));
  // More than a period behind: the missed runs are lost, not made up for.
  test_.at(2.0);
  update(evaluator);
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 6);
  test_.at(2.02);
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 7);
}

TEST_F(RecoveryBasesTestCase, AnEvaluatorRunsAtItsRateNotAtTheOneOfTheManager)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "slow");
  // 200 real cycles, a millisecond each: 0.2 s, ten updates at 50 Hz.
  NavState & state = test_.recovery().main();
  const auto report = easynav::testing::in_cycles(
    node_, [&](crom::Cycle & cycle) {
      const easynav::CycleInProgress in_progress(cycle);
      state.begin_cycle();
      evaluator.internal_update(state);
    }, 200);
  ASSERT_EQ(report.steps, 200u);
  EXPECT_GE(evaluator.updates, 9);
  EXPECT_LE(evaluator.updates, 12);
  // Never two closer than its period (but for the lateness of a cycle).
  for (std::size_t i = 1; i < evaluator.times.size(); ++i) {
    EXPECT_GE((evaluator.times[i] - evaluator.times[i - 1]).seconds(), 0.015) << i;
  }
}

TEST_F(RecoveryBasesTestCase, AnEvaluatorUpdatesAgainAfterItsScheduleRestartsOrTimeGoesBack)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "slow");
  test_.at(5.0);
  update(evaluator);
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 1);
  evaluator.restart_schedule();  // As when EasyNav is activated again.
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 2);
  // An earlier time is before its next update: it waits for it.
  test_.at(4.0);
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 2);
  evaluator.restart_schedule();
  update(evaluator);
  EXPECT_EQ(evaluator.updates, 3);
}

TEST_F(RecoveryBasesTestCase, EvaluatorUpdateExceptionDoesNotPropagate)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "recovery_manager.stuck");
  evaluator.fail = true;
  easynav::testing::LogCapture log;
  for (int i = 0; i < 5; ++i) {
    evaluator.restart_schedule();
    EXPECT_NO_THROW(update(evaluator));
  }
  EXPECT_EQ(evaluator.updates, 5);
  EXPECT_TRUE(test_.said.empty());
  EXPECT_FALSE(test_.diagnostic("recovery_manager.stuck"));
  EXPECT_EQ(
    log.count({"update() of evaluator [recovery_manager.stuck]", "evaluator broke"}, "ERROR"),
    1u) << "told once a second, not in every update";
}

TEST_F(RecoveryBasesTestCase, TwoEvaluatorsDoNotSilenceEachOther)
{
  TestEvaluator one, other;
  one.initialize(node_, "one");
  other.initialize(node_, "other");
  one.fail = other.fail = true;
  easynav::testing::LogCapture log;
  test_.run(
    node_, [&](NavState & nav_state) {
      one.internal_update(nav_state);
      other.internal_update(nav_state);
    });
  EXPECT_EQ(log.count({"evaluator [one]"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"evaluator [other]"}, "ERROR"), 1u);
}

TEST_F(RecoveryBasesTestCase, PublishDiagnosticCreatesGroupAndEntry)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "recovery_manager.stuck");
  EXPECT_EQ(evaluator.initialized, 1);
  EXPECT_EQ(evaluator.diagnostic_key(), "diagnostics.recovery_manager.stuck");
  EXPECT_FALSE(test_.state().has_group("diagnostics"));
  evaluator.to_say = status_of("whatever", DiagnosticStatus::WARN, "motion", "slow");
  test_.at(1.0);
  update(evaluator);

  EXPECT_TRUE(test_.state().has_group("diagnostics"));
  EXPECT_EQ(
    test_.state().get_group_keys("diagnostics"),
    (std::vector<std::string>{
    "diagnostics.recovery_manager.stuck.rate", "diagnostics.recovery_manager.stuck"}));
  const auto status = test_.diagnostic("recovery_manager.stuck");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->name, "recovery_manager.stuck") << "its name is that of the plugin";
  EXPECT_EQ(status->level, DiagnosticStatus::WARN);
  EXPECT_EQ(status->hardware_id, "motion");
  EXPECT_EQ(status->message, "slow");
  ASSERT_EQ(test_.said.size(), 1u);
  EXPECT_EQ(evaluator.times, std::vector<crom::Time>{at(1.0)}) << "the time of the cycle";
  // Written as the node of the recovery system: nobody else writes it.
  NavState intruder = test_.state().view("planner_node");
  EXPECT_THROW(
    intruder.set("diagnostics.recovery_manager.stuck", DiagnosticStatus()), std::runtime_error);
}

TEST_F(RecoveryBasesTestCase, PublishDiagnosticOverwritesInsteadOfDuplicating)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "recovery_manager.stuck");
  evaluator.to_say = status_of("", DiagnosticStatus::ERROR, "motion", "not moving");
  test_.at(1.0);
  update(evaluator);
  const std::uint64_t version = test_.state().keys_version();
  evaluator.to_say = status_of("", DiagnosticStatus::OK, "motion", "moving again");
  for (const double t : {2.0, 3.0, 4.0}) {
    test_.at(t);
    update(evaluator);
  }
  EXPECT_EQ(test_.state().get_group_keys("diagnostics").size(), 2u) << "it and its rate";
  EXPECT_EQ(test_.diagnostic("recovery_manager.stuck")->level, DiagnosticStatus::OK);
  EXPECT_EQ(test_.diagnostic("recovery_manager.stuck")->message, "moving again");
  EXPECT_EQ(test_.said.size(), 4u) << "said in every update, OK included";
  // Added to the group once: who reads the keys of the state does not look them up again.
  EXPECT_EQ(test_.state().keys_version(), version);
}

TEST_F(RecoveryBasesTestCase, PublishDiagnosticFromTwoEvaluatorsBothAppearInGroup)
{
  TestEvaluator one, other;
  one.initialize(node_, "recovery_manager.one");
  other.initialize(node_, "recovery_manager.other");
  one.to_say = status_of("", DiagnosticStatus::OK);
  other.to_say = status_of("", DiagnosticStatus::ERROR, "planner", "no path");
  test_.say("sensors", DiagnosticStatus::WARN);
  test_.run(
    node_, [&](NavState & nav_state) {
      other.internal_update(nav_state);
      one.internal_update(nav_state);
    });
  EXPECT_EQ(
    test_.state().get_group_keys("diagnostics"),
    (std::vector<std::string>{"diagnostics.sensors",
      "diagnostics.recovery_manager.other.rate", "diagnostics.recovery_manager.other",
      "diagnostics.recovery_manager.one.rate", "diagnostics.recovery_manager.one"}));
  EXPECT_EQ(test_.diagnostic("recovery_manager.one")->level, DiagnosticStatus::OK);
  EXPECT_EQ(test_.diagnostic("recovery_manager.other")->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(test_.diagnostic("sensors")->level, DiagnosticStatus::WARN) << "left as it was";
  // What the first wrote in this cycle the second already saw: a view sees its own writes.
  // (Each evaluator tells its rate before its update.)
  EXPECT_EQ(other.diagnostics_seen, 2u);
  EXPECT_EQ(one.diagnostics_seen, 4u);
}

TEST_F(RecoveryBasesTestCase, AnEvaluatorReadsTheStateOfItsCycle)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "slow");
  test_.at(1.0);
  update(evaluator);
  EXPECT_FALSE(evaluator.goals);
  EXPECT_FALSE(evaluator.paused);
  EXPECT_EQ(evaluator.sensors_seen, 0u);
  EXPECT_EQ(evaluator.owner, "controller");

  test_.set_goals(3);
  test_.set_paused(true);
  test_.add_points("base_link", {{1.0, 0.0, 0.0}});
  test_.add_points("base_link", {}, false);
  test_.set_control_owner("recovery:x");
  test_.at(2.0);
  update(evaluator);
  EXPECT_TRUE(evaluator.goals);
  EXPECT_TRUE(evaluator.paused);
  EXPECT_EQ(evaluator.sensors_seen, 2u) << "every sensor, with data or not";
  EXPECT_EQ(evaluator.owner, "recovery:x");
  // Its transforms are those of the loop that is not real-time.
  EXPECT_EQ(&evaluator.tf(), &evaluator.get_tf());
}

// ---------------------------------------------------------------------------------------
// Mitigations

TEST_F(RecoveryBasesTestCase, MitigationLifecycleCallsAreForwarded)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  test_.at(1.0);
  test_.run_rt(node_, [&](NavState & s) {mitigation.internal_start(s);});
  const auto cycle = [&] {
      return test_.run_rt(node_, [&](NavState & s) {return mitigation.internal_cycle(s);});
    };
  EXPECT_EQ(cycle(), RecoveryStatus::RUNNING);
  mitigation.result = RecoveryStatus::SUCCEEDED;
  EXPECT_EQ(cycle(), RecoveryStatus::SUCCEEDED);
  mitigation.result = RecoveryStatus::FAILED;
  EXPECT_EQ(cycle(), RecoveryStatus::FAILED);
  test_.run_rt(node_, [&](NavState & s) {mitigation.internal_stop(s);});
  EXPECT_EQ(mitigation.started, 1);
  EXPECT_EQ(mitigation.cycled, 3);
  EXPECT_EQ(mitigation.stopped, 1);
  EXPECT_TRUE(test_.commands.empty()) << "nothing commanded on its behalf";
  EXPECT_TRUE(test_.reports.empty());
  // One that commands the robot works with the transforms of the real-time loop.
  EXPECT_EQ(mitigation.transforms, &mitigation.get_rt_tf());
  mitigation.control = false;
  test_.run(node_, [&](NavState & s) {return mitigation.internal_cycle(s);});
  EXPECT_EQ(mitigation.transforms, &mitigation.get_tf());
}

TEST_F(RecoveryBasesTestCase, MitigationCycleExceptionFailsSafe)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.fail_cycle = true;
  easynav::testing::LogCapture log;
  test_.at(2.0);
  EXPECT_EQ(
    test_.run_rt(node_, [&](NavState & s) {return mitigation.internal_cycle(s);}),
    RecoveryStatus::FAILED);
  ASSERT_EQ(test_.commands.size(), 1u);
  EXPECT_EQ(test_.commands[0].twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(easynav::to_time(test_.commands[0].header.stamp), at(2.0));
  EXPECT_EQ(log.count({"on_cycle() of mitigation [m]", "cycle broke", "failing safe"}, "ERROR"),
    1u);
}

TEST_F(RecoveryBasesTestCase, AMitigationThatDoesNotCommandIsNotStoppedWhenItThrows)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.control = false;
  mitigation.fail_cycle = true;
  EXPECT_EQ(
    test_.run(node_, [&](NavState & s) {return mitigation.internal_cycle(s);}),
    RecoveryStatus::FAILED);
  EXPECT_TRUE(test_.commands.empty());
}

TEST_F(RecoveryBasesTestCase, AMitigationThatThrowsWhenStartedOrStoppedIsContained)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.fail_start = mitigation.fail_stop = true;
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(test_.run_rt(node_, [&](NavState & s) {mitigation.internal_start(s);}));
  EXPECT_NO_THROW(test_.run_rt(node_, [&](NavState & s) {mitigation.internal_stop(s);}));
  EXPECT_EQ(log.count({"on_start() of mitigation [m]", "start broke"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"on_stop() of mitigation [m]", "stop broke"}, "ERROR"), 1u);
}

TEST_F(RecoveryBasesTestCase, AMitigationCommandsStopsReportsAndAsksThroughItsBase)
{
  easynav::TFInfo frames;
  frames.robot_frame = "robot_base";
  easynav::set_tf_info(frames);
  TestMitigation mitigation;
  mitigation.initialize(node_, "recovery_manager.advance");

  test_.at(3.0);
  test_.run_rt(node_, [&](NavState & s) {mitigation.command_velocity(s, test_.twist(0.1));});
  ASSERT_EQ(test_.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(test_.commands[0].twist.linear.x, 0.1);

  test_.at(4.5);
  test_.run_rt(node_, [&](NavState & s) {mitigation.stop_robot(s);});
  ASSERT_EQ(test_.commands.size(), 2u);
  const auto & stop = test_.commands[1];
  EXPECT_EQ(stop.twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(stop.header.frame_id, "robot_base");
  EXPECT_EQ(easynav::to_time(stop.header.stamp), at(4.5)) << "the time of the cycle";

  test_.at(5.0);
  easynav::testing::LogCapture log;
  test_.run_rt(node_, [&](NavState & s) {mitigation.report(s, Log::WARN, "advancing 0.3 m");});
  ASSERT_EQ(test_.reports.size(), 1u);
  EXPECT_EQ(easynav::to_time(test_.reports[0].stamp), at(5.0));
  EXPECT_EQ(test_.reports[0].level, Log::WARN);
  EXPECT_EQ(test_.reports[0].name, "recovery_manager.advance");
  EXPECT_EQ(test_.reports[0].msg, "advancing 0.3 m");
  EXPECT_EQ(log.count({"advancing 0.3 m"}, "WARN"), 1u) << "in the log too, at its level";

  EXPECT_FALSE(test_.cancel_requested());
  test_.run_rt(node_, [&](NavState & s) {mitigation.cancel_mission(s);});
  EXPECT_EQ(test_.cancels, 1);
  EXPECT_TRUE(test_.cancel_requested());
  test_.run_rt(node_, [&](NavState & s) {mitigation.request_shutdown(s, "no drivers");});
  EXPECT_EQ(test_.shutdowns, std::vector<std::string>{"no drivers"});
  EXPECT_TRUE(test_.overrides.empty()) << "a mitigation never overrides";
  EXPECT_EQ(test_.commands.size(), 2u);
}

TEST_F(RecoveryBasesTestCase, TheReportsOfAMitigationAreNumberedAndTheLatestIsKept)
{
  TestMitigation mitigation, other;
  mitigation.initialize(node_, "one");
  other.initialize(node_, "other");
  easynav::testing::LogCapture log;
  test_.at(1.0);
  test_.run_rt(
    node_, [&](NavState & s) {
      mitigation.report(s, Log::INFO, "first");
      mitigation.report(s, Log::ERROR, "second");
      other.report(s, Log::FATAL, "third");
    });
  // One slot: the latest report of the cycle is what is left; the log has them all.
  ASSERT_EQ(test_.reports.size(), 1u);
  EXPECT_EQ(test_.reports[0].msg, "third");
  EXPECT_EQ(test_.reports[0].name, "other");
  EXPECT_EQ(log.count({"first"}, "INFO"), 1u);
  EXPECT_EQ(log.count({"second"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"third"}, "FATAL"), 1u);
  NavState & state = test_.recovery().begin();
  const std::uint64_t seq =
    state.get<easynav_diagnostic_recovery::MitigationReport>(keys::kPendingReport).seq;
  // The same text again is a new report: its number says so, whoever reports.
  test_.run(node_, [&](NavState & s) {other.report(s, Log::FATAL, "third");});
  EXPECT_EQ(test_.reports.size(), 2u);
  EXPECT_EQ(
    test_.recovery().begin().get<easynav_diagnostic_recovery::MitigationReport>(
      keys::kPendingReport).seq, seq + 1);
}

TEST_F(RecoveryBasesTestCase, OnlyAMitigationThatRequiresControlCommandsTheRobot)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.control = false;
  test_.at(1.0);
  EXPECT_THROW(
    test_.run(node_, [&](NavState & s) {mitigation.command_velocity(s, test_.twist(0.1));}),
    std::logic_error);
  EXPECT_THROW(
    test_.run(node_, [&](NavState & s) {mitigation.stop_robot(s);}), std::logic_error);
  EXPECT_TRUE(test_.commands.empty());
}

// ---------------------------------------------------------------------------------------
// Safety reflexes

TEST_F(RecoveryBasesTestCase, ReflexDoesNotMitigateWhenCheckReturnsFalse)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  test_.at(1.0);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(cycle(reflex));
  }
  EXPECT_EQ(reflex.checked, 3);
  EXPECT_EQ(reflex.mitigated, 0);
  EXPECT_TRUE(test_.overrides.empty());
  EXPECT_TRUE(test_.commands.empty());
}

TEST_F(RecoveryBasesTestCase, ReflexMitigatesWhenCheckReturnsTrue)
{
  easynav::TFInfo frames;
  frames.robot_frame = "robot_base";
  easynav::set_tf_info(frames);
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.trigger = true;
  test_.at(2.0);
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(cycle(reflex));
  }
  EXPECT_EQ(reflex.mitigated, 3);
  ASSERT_EQ(test_.overrides.size(), 3u) << "it overrides in every cycle it triggers";
  EXPECT_EQ(test_.overrides[0].twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(test_.overrides[0].header.frame_id, "robot_base");
  EXPECT_EQ(easynav::to_time(test_.overrides[0].header.stamp), at(2.0));
  EXPECT_TRUE(test_.commands.empty()) << "an override, never a takeover";
}

TEST_F(RecoveryBasesTestCase, ReflexFailsSafeWhenCheckThrows)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.fail_check = true;
  easynav::testing::LogCapture log;
  test_.at(7.0);
  EXPECT_TRUE(cycle(reflex));
  EXPECT_TRUE(cycle(reflex));
  ASSERT_EQ(test_.overrides.size(), 2u);
  EXPECT_EQ(test_.overrides[0].twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(easynav::to_time(test_.overrides[0].header.stamp), at(7.0));
  EXPECT_EQ(reflex.mitigated, 0);
  EXPECT_EQ(log.count({"check() of safety reflex [guard]", "failing safe"}, "ERROR"), 1u)
    << "told once a second, not in every cycle";
}

TEST_F(RecoveryBasesTestCase, ReflexFailsSafeWhenMitigateThrows)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.trigger = true;
  reflex.fail_mitigate = true;
  easynav::testing::LogCapture log;
  test_.at(8.0);
  EXPECT_TRUE(cycle(reflex));
  EXPECT_EQ(reflex.mitigated, 1);
  ASSERT_EQ(test_.overrides.size(), 1u) << "stopped all the same";
  EXPECT_EQ(test_.overrides[0].twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(log.count({"mitigate() of safety reflex [guard]", "failing safe"}, "ERROR"), 1u);
}

TEST_F(RecoveryBasesTestCase, ReflexNotTriggeredPublishesOkDiagnostic)
{
  TestReflex reflex;
  reflex.initialize(node_, "recovery_manager.collision");
  test_.at(1.0);
  cycle(reflex);
  const auto status = test_.diagnostic("recovery_manager.collision");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->name, "recovery_manager.collision");
  EXPECT_EQ(status->hardware_id, "safety_reflex");
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->message, "not triggered");
  EXPECT_EQ(
    test_.state().get_group_keys("diagnostics"),
    std::vector<std::string>{"diagnostics.recovery_manager.collision"});
}

TEST_F(RecoveryBasesTestCase, ReflexTriggeredPublishesWarnDiagnostic)
{
  TestReflex reflex;
  reflex.initialize(node_, "recovery_manager.collision");
  reflex.trigger = true;
  test_.at(1.0);
  cycle(reflex);
  const auto status = test_.diagnostic("recovery_manager.collision");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->hardware_id, "safety_reflex");
  EXPECT_EQ(status->level, DiagnosticStatus::WARN);
  EXPECT_EQ(status->message, "triggered");
}

TEST_F(RecoveryBasesTestCase, ReflexCheckThrowPublishesErrorDiagnostic)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.fail_check = true;
  test_.at(1.0);
  cycle(reflex);
  const auto status = test_.diagnostic("guard");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status->message, "check() failed: check broke");
}

TEST_F(RecoveryBasesTestCase, ReflexMitigateThrowPublishesErrorDiagnostic)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.trigger = true;
  reflex.fail_mitigate = true;
  test_.at(1.0);
  cycle(reflex);
  const auto status = test_.diagnostic("guard");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status->message, "mitigate() failed: mitigate broke");
}

TEST_F(RecoveryBasesTestCase, ReflexDiagnosticTracksLevelAcrossCycles)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  test_.at(1.0);
  for (int i = 0; i < 3; ++i) {
    cycle(reflex);
  }
  ASSERT_EQ(test_.said.size(), 1u) << "written only when its level changes";
  EXPECT_EQ(test_.said[0].level, DiagnosticStatus::OK);

  reflex.trigger = true;
  for (int i = 0; i < 3; ++i) {
    cycle(reflex);
  }
  ASSERT_EQ(test_.said.size(), 2u);
  EXPECT_EQ(test_.said[1].level, DiagnosticStatus::WARN);

  // Its check fails, then what it does about it: an error all along, said once.
  reflex.fail_check = true;
  cycle(reflex);
  reflex.fail_check = false;
  reflex.fail_mitigate = true;
  cycle(reflex);
  ASSERT_EQ(test_.said.size(), 3u);
  EXPECT_EQ(test_.said[2].level, DiagnosticStatus::ERROR);
  EXPECT_EQ(test_.said[2].message, "check() failed: check broke");

  reflex.fail_mitigate = false;
  cycle(reflex);
  reflex.trigger = false;
  cycle(reflex);
  ASSERT_EQ(test_.said.size(), 5u);
  EXPECT_EQ(test_.said[3].level, DiagnosticStatus::WARN);
  EXPECT_EQ(test_.said[4].level, DiagnosticStatus::OK);
  EXPECT_EQ(test_.state().get_group_keys("diagnostics").size(), 1u);
}

TEST_F(RecoveryBasesTestCase, AReflexWritesItsDiagnosticAgainIfSomebodyChangedIt)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.trigger = true;
  test_.at(1.0);
  cycle(reflex);
  ASSERT_EQ(test_.said.size(), 1u);
  // What a recovery manager that starts does with what the one before left.
  test_.recovery().main().set("diagnostics.guard", status_of("guard", DiagnosticStatus::OK));
  cycle(reflex);
  EXPECT_EQ(test_.diagnostic("guard")->level, DiagnosticStatus::WARN);
  EXPECT_EQ(test_.diagnostic("guard")->message, "triggered");
  const std::size_t said = test_.said.size();
  cycle(reflex);
  EXPECT_EQ(test_.said.size(), said) << "and not again once it is right";
}

TEST_F(RecoveryBasesTestCase, AReflexSeesWhatAMitigationCommandsBeforeWhatTheControllerDoes)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  test_.at(10.0);
  // Nobody commands.
  cycle(reflex);
  EXPECT_FALSE(reflex.seen);
  // The controller does, in this cycle.
  test_.propose_controller_command(0.4);
  cycle(reflex);
  ASSERT_TRUE(reflex.seen);
  EXPECT_DOUBLE_EQ(reflex.seen->twist.linear.x, 0.4);
  // It was taken when the cycle ended: it moves nothing in the next one.
  cycle(reflex);
  EXPECT_FALSE(reflex.seen);
  // A mitigation commanded in this very cycle: that is what is about to go out.
  test_.propose_controller_command(0.4);
  test_.propose_takeover(test_.twist(-0.1));
  cycle(reflex);
  ASSERT_TRUE(reflex.seen);
  EXPECT_DOUBLE_EQ(reflex.seen->twist.linear.x, -0.1);
  cycle(reflex);
  EXPECT_FALSE(reflex.seen);
}

TEST_F(RecoveryBasesTestCase, AReflexOverridesWithWhatItIsGiven)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  test_.at(1.0);
  test_.run_rt(node_, [&](NavState & s) {reflex.override_velocity(s, test_.twist(0.05));});
  ASSERT_EQ(test_.overrides.size(), 1u);
  EXPECT_DOUBLE_EQ(test_.overrides[0].twist.linear.x, 0.05);
  EXPECT_TRUE(test_.commands.empty());
}

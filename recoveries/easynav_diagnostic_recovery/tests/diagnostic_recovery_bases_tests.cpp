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
/// \brief What plugins of the recovery system stand on: the table of diagnostics, the
/// situation of a cycle, and the three base classes with their contracts.

#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav::testing::in_cycles;
using easynav_diagnostic_recovery::DiagnosticsTable;
using easynav_diagnostic_recovery::RecoveryStatus;
using easynav_diagnostic_recovery::Situation;
using easynav_diagnostic_recovery::value_of;
using recovery_testing::at;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;
using recovery_testing::TestSituation;
using recovery_testing::TwistStamped;

namespace
{

TwistStamped twist_at(double seconds, double vx)
{
  TwistStamped cmd;
  cmd.header.stamp = easynav::to_stamp(at(seconds));
  cmd.twist.linear.x = vx;
  return cmd;
}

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

protected:
  void update(Situation & situation) override
  {
    ++updates;
    times.push_back(situation.now);
    if (fail) {throw std::runtime_error("evaluator broke");}
    publish_diagnostic(situation, to_say);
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

  using RecoveryMitigationBase::cancel_mission;
  using RecoveryMitigationBase::command_velocity;
  using RecoveryMitigationBase::report;
  using RecoveryMitigationBase::request_shutdown;
  using RecoveryMitigationBase::stop_robot;

protected:
  void on_start(Situation &) override
  {
    ++started;
    if (fail_start) {throw std::runtime_error("start broke");}
  }
  RecoveryStatus on_cycle(Situation &) override
  {
    ++cycled;
    if (fail_cycle) {throw std::runtime_error("cycle broke");}
    return result;
  }
  void on_stop(Situation &) override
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
  int mitigated {0};
  std::optional<TwistStamped> seen;

  using SafetyReflexBase::commanded_velocity;
  using SafetyReflexBase::override_velocity;

protected:
  bool check(Situation & situation) override
  {
    seen = commanded_velocity(situation);
    if (fail_check) {throw std::runtime_error("check broke");}
    return trigger;
  }
  void mitigate(Situation & situation) override
  {
    ++mitigated;
    if (fail_mitigate) {throw std::runtime_error("mitigate broke");}
    stop_robot(situation);
  }
};

class BasesTest : public ::testing::Test
{
protected:
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_node", "/", Parameters().set("slow.freq", 50.0).arguments()};
  TestSituation test_;
};

}  // namespace

// ---------------------------------------------------------------------------------------
// DiagnosticsTable

TEST(DiagnosticsTableTest, EmptyItHasNothing)
{
  DiagnosticsTable table;
  EXPECT_TRUE(table.all().empty());
  EXPECT_EQ(table.find("x"), nullptr);
  EXPECT_FALSE(table.any_error());
}

TEST(DiagnosticsTableTest, AStatusTakesThePlaceOfTheOneWithItsNameAndKeepsItsPlace)
{
  DiagnosticsTable table;
  EXPECT_TRUE(table.set(status_of("b", DiagnosticStatus::OK)));
  EXPECT_TRUE(table.set(status_of("a", DiagnosticStatus::WARN)));
  EXPECT_TRUE(table.set(status_of("c", DiagnosticStatus::OK)));
  EXPECT_TRUE(table.set(status_of("b", DiagnosticStatus::ERROR, "hw", "broke")));
  ASSERT_EQ(table.all().size(), 3u);
  EXPECT_EQ(table.all()[0].name, "b");
  EXPECT_EQ(table.all()[0].level, DiagnosticStatus::ERROR);
  EXPECT_EQ(table.all()[1].name, "a");
  EXPECT_EQ(table.all()[2].name, "c");
  ASSERT_NE(table.find("b"), nullptr);
  EXPECT_EQ(table.find("b")->message, "broke");
}

TEST(DiagnosticsTableTest, TheSameStatusAgainIsNoChangeAndEveryPartCounts)
{
  DiagnosticsTable table;
  auto status = status_of("a", DiagnosticStatus::OK, "hw", "fine");
  EXPECT_TRUE(table.set(status));
  EXPECT_FALSE(table.set(status));
  status.message = "other";
  EXPECT_TRUE(table.set(status));
  status.hardware_id = "hw2";
  EXPECT_TRUE(table.set(status));
  crom::diagnostic_msgs::msg::KeyValue value;
  value.key = "k";
  value.value = "1";
  status.values.push_back(value);
  EXPECT_TRUE(table.set(status));
  EXPECT_FALSE(table.set(status));
}

TEST(DiagnosticsTableTest, AMessageBringsAllItsStatuses)
{
  DiagnosticsTable table;
  recovery_testing::DiagnosticArray array;
  array.status = {status_of("a", DiagnosticStatus::OK), status_of("b", DiagnosticStatus::WARN)};
  EXPECT_TRUE(table.merge(array));
  EXPECT_FALSE(table.merge(array));
  array.status[1].level = DiagnosticStatus::OK;
  EXPECT_TRUE(table.merge(array));
  EXPECT_FALSE(table.merge(recovery_testing::DiagnosticArray()));
  EXPECT_EQ(table.all().size(), 2u);
}

TEST(DiagnosticsTableTest, ErrorAndStaleAreErrorsWarnIsNot)
{
  DiagnosticsTable table;
  table.set(status_of("a", DiagnosticStatus::OK));
  table.set(status_of("b", DiagnosticStatus::WARN));
  EXPECT_FALSE(table.any_error());
  table.set(status_of("c", DiagnosticStatus::STALE));
  EXPECT_TRUE(table.any_error());
  table.set(status_of("c", DiagnosticStatus::ERROR));
  EXPECT_TRUE(table.any_error());
  table.set(status_of("c", DiagnosticStatus::OK));
  EXPECT_FALSE(table.any_error());
  table.clear();
  EXPECT_TRUE(table.all().empty());
  EXPECT_EQ(table.find("a"), nullptr);
  EXPECT_TRUE(table.set(status_of("a", DiagnosticStatus::OK))) << "cleared: new again";
}

TEST(DiagnosticsTableTest, TheValuesOfAStatusAsNumbers)
{
  auto status = status_of("localizer", DiagnosticStatus::OK);
  for (const auto & [key, text] : std::vector<std::pair<std::string, std::string>>{
    {"trace", "0.250000"}, {"negative", "-3"}, {"big", "1e300"}, {"text", "lost"},
    {"empty", ""}, {"inf", "inf"}})
  {
    crom::diagnostic_msgs::msg::KeyValue value;
    value.key = key;
    value.value = text;
    status.values.push_back(value);
  }
  double number = 42.0;
  EXPECT_TRUE(value_of(status, "trace", number));
  EXPECT_DOUBLE_EQ(number, 0.25);
  EXPECT_TRUE(value_of(status, "negative", number));
  EXPECT_DOUBLE_EQ(number, -3.0);
  EXPECT_TRUE(value_of(status, "big", number));
  EXPECT_DOUBLE_EQ(number, 1e300);
  EXPECT_TRUE(value_of(status, "inf", number));
  EXPECT_EQ(number, std::numeric_limits<double>::infinity());
  // What is not there, or is no number, leaves the value as it was.
  number = 42.0;
  EXPECT_FALSE(value_of(status, "text", number));
  EXPECT_FALSE(value_of(status, "empty", number));
  EXPECT_FALSE(value_of(status, "missing", number));
  EXPECT_DOUBLE_EQ(number, 42.0);
}

// ---------------------------------------------------------------------------------------
// Situation

TEST(SituationTest, WithNothingReadThereIsNoMission)
{
  Situation situation;
  EXPECT_FALSE(situation.has_goals());
  EXPECT_FALSE(situation.paused());
  EXPECT_EQ(situation.recent_controller_command(), nullptr);
  EXPECT_EQ(situation.control_owner, "controller");
}

TEST(SituationTest, GoalsAndPause)
{
  Situation situation;
  crom::nav_msgs::msg::Goals goals;
  situation.goals = &goals;
  EXPECT_FALSE(situation.has_goals()) << "a mission with no goals left is no mission";
  goals.goals.emplace_back();
  EXPECT_TRUE(situation.has_goals());
  crom::easynav_interfaces::msg::NavigationState navigation;
  situation.navigation = &navigation;
  EXPECT_FALSE(situation.paused());
  navigation.paused = true;
  EXPECT_TRUE(situation.paused());
}

TEST(SituationTest, ACommandOfTheControllerCountsOnlyWhileItIsRecent)
{
  Situation situation;
  situation.command_max_age = crom::Duration::from_seconds(0.5);
  const auto cmd = twist_at(10.0, 0.3);
  situation.controller_command = &cmd;
  situation.now = at(10.0);
  EXPECT_EQ(situation.recent_controller_command(), &cmd);
  situation.now = at(10.5);
  EXPECT_EQ(situation.recent_controller_command(), &cmd) << "at the limit, still";
  situation.now = at(10.501);
  EXPECT_EQ(situation.recent_controller_command(), nullptr);
  // The time started again: a stamp from the future is no age to trust.
  situation.now = at(2.0);
  EXPECT_EQ(situation.recent_controller_command(), nullptr);
}

// ---------------------------------------------------------------------------------------
// Evaluators

TEST_F(BasesTest, AnEvaluatorSaysItsDiagnosticWithItsPluginName)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "recovery_manager.stuck");
  EXPECT_EQ(evaluator.initialized, 1);
  evaluator.to_say = status_of("whatever", DiagnosticStatus::WARN, "motion", "slow");
  in_cycles(node_, [&](crom::Cycle & cycle) {evaluator.internal_update(cycle, test_.at(1.0));});
  ASSERT_EQ(test_.actions.said.size(), 1u);
  EXPECT_EQ(test_.actions.said[0].name, "recovery_manager.stuck");
  EXPECT_EQ(test_.actions.said[0].level, DiagnosticStatus::WARN);
  EXPECT_EQ(test_.actions.said[0].hardware_id, "motion");
  EXPECT_EQ(test_.actions.said[0].message, "slow");
}

TEST_F(BasesTest, AnEvaluatorRunsAtItsRateNotAtTheOneOfTheManager)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "slow");  // slow.freq: 50 Hz
  ASSERT_DOUBLE_EQ(evaluator.get_frequency(), 50.0);
  // 200 cycles, a millisecond each: 0.2 s, ten updates at 50 Hz.
  const auto report = in_cycles(
    node_, [&](crom::Cycle & cycle) {
      test_.situation.now = cycle.now();
      evaluator.internal_update(cycle, test_.situation);
    }, 200);
  ASSERT_EQ(report.steps, 200u);
  EXPECT_GE(evaluator.updates, 9);
  EXPECT_LE(evaluator.updates, 12);
  // Never two closer than its period (but for the lateness of a cycle).
  for (std::size_t i = 1; i < evaluator.times.size(); ++i) {
    EXPECT_GE((evaluator.times[i] - evaluator.times[i - 1]).seconds(), 0.015) << i;
  }
}

TEST_F(BasesTest, AnEvaluatorUpdatesInTheFirstCycleAndAfterItsScheduleRestarts)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "slow");
  in_cycles(node_, [&](crom::Cycle & cycle) {evaluator.internal_update(cycle, test_.at(1.0));});
  EXPECT_EQ(evaluator.updates, 1);
  in_cycles(node_, [&](crom::Cycle & cycle) {evaluator.internal_update(cycle, test_.at(1.0));});
  EXPECT_EQ(evaluator.updates, 1) << "a millisecond later is not its time";
  evaluator.restart_schedule();  // As when EasyNav is activated again.
  in_cycles(node_, [&](crom::Cycle & cycle) {evaluator.internal_update(cycle, test_.at(1.0));});
  EXPECT_EQ(evaluator.updates, 2);
}

TEST_F(BasesTest, AnEvaluatorThatThrowsIsContainedAndToldOncePerSecond)
{
  TestEvaluator evaluator;
  evaluator.initialize(node_, "recovery_manager.stuck");
  evaluator.fail = true;
  easynav::testing::LogCapture log;
  for (int i = 0; i < 5; ++i) {
    evaluator.restart_schedule();
    EXPECT_NO_THROW(
      in_cycles(
        node_, [&](crom::Cycle & cycle) {evaluator.internal_update(cycle, test_.at(1.0));}));
  }
  EXPECT_EQ(evaluator.updates, 5);
  EXPECT_TRUE(test_.actions.said.empty());
  EXPECT_EQ(
    log.count({"update() of evaluator [recovery_manager.stuck]", "evaluator broke"}, "ERROR"),
    1u);
}

TEST_F(BasesTest, TwoEvaluatorsDoNotSilenceEachOther)
{
  TestEvaluator one, other;
  one.initialize(node_, "one");
  other.initialize(node_, "other");
  one.fail = other.fail = true;
  easynav::testing::LogCapture log;
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      one.internal_update(cycle, test_.at(1.0));
      other.internal_update(cycle, test_.at(1.0));
    });
  EXPECT_EQ(log.count({"evaluator [one]"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"evaluator [other]"}, "ERROR"), 1u);
}

// ---------------------------------------------------------------------------------------
// Mitigations

TEST_F(BasesTest, AMitigationCommandsStopsReportsAndAsksThroughItsBase)
{
  easynav::TFInfo frames;
  frames.robot_frame = "robot_base";
  easynav::set_tf_info(frames);
  TestMitigation mitigation;
  mitigation.initialize(node_, "recovery_manager.advance");

  mitigation.command_velocity(test_.at(3.0), twist_at(3.0, 0.1));
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(test_.actions.commands[0].twist.linear.x, 0.1);

  mitigation.stop_robot(test_.at(4.5));
  ASSERT_EQ(test_.actions.commands.size(), 2u);
  const auto & stop = test_.actions.commands[1];
  EXPECT_EQ(stop.twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(stop.header.frame_id, "robot_base");
  EXPECT_EQ(easynav::to_time(stop.header.stamp), at(4.5)) << "the time of the cycle";

  mitigation.report(test_.at(5.0), Log::WARN, "advancing 0.3 m");
  ASSERT_EQ(test_.actions.reports.size(), 1u);
  EXPECT_EQ(test_.actions.reports[0].stamp, at(5.0));
  EXPECT_EQ(test_.actions.reports[0].level, Log::WARN);
  EXPECT_EQ(test_.actions.reports[0].name, "recovery_manager.advance");
  EXPECT_EQ(test_.actions.reports[0].text, "advancing 0.3 m");

  mitigation.cancel_mission(test_.situation);
  EXPECT_EQ(test_.actions.cancels, 1);
  mitigation.request_shutdown(test_.situation, "no drivers");
  EXPECT_EQ(test_.actions.shutdowns, std::vector<std::string>{"no drivers"});
  EXPECT_TRUE(test_.actions.overrides.empty()) << "a mitigation never overrides";
}

TEST_F(BasesTest, TheHooksOfAMitigationAreCalledAndItsResultGiven)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.internal_start(test_.at(1.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.situation), RecoveryStatus::RUNNING);
  mitigation.result = RecoveryStatus::SUCCEEDED;
  EXPECT_EQ(mitigation.internal_cycle(test_.situation), RecoveryStatus::SUCCEEDED);
  mitigation.result = RecoveryStatus::FAILED;
  EXPECT_EQ(mitigation.internal_cycle(test_.situation), RecoveryStatus::FAILED);
  mitigation.internal_stop(test_.situation);
  EXPECT_EQ(mitigation.started, 1);
  EXPECT_EQ(mitigation.cycled, 3);
  EXPECT_EQ(mitigation.stopped, 1);
  EXPECT_TRUE(test_.actions.commands.empty()) << "nothing commanded on its behalf";
}

TEST_F(BasesTest, AMitigationThatThrowsInItsCycleHasFailedAndTheRobotIsStopped)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.fail_cycle = true;
  easynav::testing::LogCapture log;
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.0)), RecoveryStatus::FAILED);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_EQ(test_.actions.commands[0].twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(log.count({"on_cycle() of mitigation [m]", "cycle broke", "failing safe"}, "ERROR"),
    1u);
}

TEST_F(BasesTest, AMitigationThatDoesNotCommandIsNotStoppedWhenItThrows)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.control = false;
  mitigation.fail_cycle = true;
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.0)), RecoveryStatus::FAILED);
  EXPECT_TRUE(test_.actions.commands.empty());
}

TEST_F(BasesTest, AMitigationThatThrowsWhenStartedOrStoppedIsContained)
{
  TestMitigation mitigation;
  mitigation.initialize(node_, "m");
  mitigation.fail_start = mitigation.fail_stop = true;
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(mitigation.internal_start(test_.at(1.0)));
  EXPECT_NO_THROW(mitigation.internal_stop(test_.situation));
  EXPECT_EQ(log.count({"on_start() of mitigation [m]", "start broke"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"on_stop() of mitigation [m]", "stop broke"}, "ERROR"), 1u);
}

// ---------------------------------------------------------------------------------------
// Safety reflexes

TEST_F(BasesTest, AReflexSaysItsDiagnosticOnlyWhenItsLevelChanges)
{
  TestReflex reflex;
  reflex.initialize(node_, "recovery_manager.collision");
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(reflex.internal_check_and_mitigate(test_.at(1.0)));
  }
  ASSERT_EQ(test_.actions.said.size(), 1u);
  EXPECT_EQ(test_.actions.said[0].name, "recovery_manager.collision");
  EXPECT_EQ(test_.actions.said[0].hardware_id, "safety_reflex");
  EXPECT_EQ(test_.actions.said[0].level, DiagnosticStatus::OK);
  EXPECT_EQ(test_.actions.said[0].message, "not triggered");

  reflex.trigger = true;
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(reflex.internal_check_and_mitigate(test_.at(2.0)));
  }
  ASSERT_EQ(test_.actions.said.size(), 2u);
  EXPECT_EQ(test_.actions.said[1].level, DiagnosticStatus::WARN);
  EXPECT_EQ(test_.actions.said[1].message, "triggered");
  EXPECT_EQ(reflex.mitigated, 3);
  EXPECT_EQ(test_.actions.overrides.size(), 3u) << "it overrides in every cycle it triggers";
  EXPECT_TRUE(test_.actions.commands.empty()) << "an override, never a takeover";

  reflex.trigger = false;
  EXPECT_FALSE(reflex.internal_check_and_mitigate(test_.at(3.0)));
  ASSERT_EQ(test_.actions.said.size(), 3u);
  EXPECT_EQ(test_.actions.said[2].level, DiagnosticStatus::OK);
}

TEST_F(BasesTest, AReflexThatFailsStopsTheRobotAndSaysWhy)
{
  easynav::TFInfo frames;
  frames.robot_frame = "robot_base";
  easynav::set_tf_info(frames);
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.fail_check = true;
  easynav::testing::LogCapture log;
  EXPECT_TRUE(reflex.internal_check_and_mitigate(test_.at(7.0)));
  EXPECT_TRUE(reflex.internal_check_and_mitigate(test_.at(7.0)));
  ASSERT_EQ(test_.actions.overrides.size(), 2u);
  EXPECT_EQ(test_.actions.overrides[0].twist, crom::geometry_msgs::msg::Twist());
  EXPECT_EQ(test_.actions.overrides[0].header.frame_id, "robot_base");
  EXPECT_EQ(easynav::to_time(test_.actions.overrides[0].header.stamp), at(7.0));
  ASSERT_EQ(test_.actions.said.size(), 1u);
  EXPECT_EQ(test_.actions.said[0].level, DiagnosticStatus::ERROR);
  EXPECT_EQ(test_.actions.said[0].message, "check() failed: check broke");
  EXPECT_EQ(reflex.mitigated, 0);
  EXPECT_EQ(log.count({"check() of safety reflex [guard]", "failing safe"}, "ERROR"), 1u);

  // Its check works again but what it does about it fails: stopped all the same.
  reflex.fail_check = false;
  reflex.trigger = true;
  reflex.fail_mitigate = true;
  EXPECT_TRUE(reflex.internal_check_and_mitigate(test_.at(8.0)));
  EXPECT_EQ(test_.actions.overrides.size(), 3u);
  // Still an error: the level did not change, so nothing new is said.
  EXPECT_EQ(test_.actions.said.size(), 1u);
  reflex.fail_mitigate = false;
  EXPECT_TRUE(reflex.internal_check_and_mitigate(test_.at(9.0)));
  ASSERT_EQ(test_.actions.said.size(), 2u);
  EXPECT_EQ(test_.actions.said[1].level, DiagnosticStatus::WARN);
}

TEST_F(BasesTest, AReflexSeesWhatAMitigationCommandsBeforeWhatTheControllerDoes)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  // Nobody commands.
  reflex.internal_check_and_mitigate(test_.at(10.0));
  EXPECT_FALSE(reflex.seen);
  // The controller does, just now.
  const auto controller = twist_at(10.0, 0.4);
  test_.situation.controller_command = &controller;
  reflex.internal_check_and_mitigate(test_.at(10.1));
  ASSERT_TRUE(reflex.seen);
  EXPECT_DOUBLE_EQ(reflex.seen->twist.linear.x, 0.4);
  // A mitigation commanded in this very cycle: that is what is about to go out.
  const auto takeover = twist_at(10.1, -0.1);
  test_.situation.takeover_command = &takeover;
  reflex.internal_check_and_mitigate(test_.at(10.1));
  ASSERT_TRUE(reflex.seen);
  EXPECT_DOUBLE_EQ(reflex.seen->twist.linear.x, -0.1);
  // An old command of the controller moves nothing any more.
  test_.situation.takeover_command = nullptr;
  reflex.internal_check_and_mitigate(test_.at(11.0));
  EXPECT_FALSE(reflex.seen);
}

TEST_F(BasesTest, AReflexOverridesWithWhatItIsGiven)
{
  TestReflex reflex;
  reflex.initialize(node_, "guard");
  reflex.override_velocity(test_.at(1.0), twist_at(1.0, 0.05));
  ASSERT_EQ(test_.actions.overrides.size(), 1u);
  EXPECT_DOUBLE_EQ(test_.actions.overrides[0].twist.linear.x, 0.05);
}

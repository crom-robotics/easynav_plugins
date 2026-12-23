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
/// \brief AmclConvergenceEvaluator alone: what it says for what the localizer leaves in the
/// navigation state.

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_costmap_localizer/AmclConvergenceEvaluator.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav::NavState;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;
using recovery_testing::TestState;

namespace
{

const char kName[] = "recovery_manager.amcl_convergence";
const char kLost[] = "scans do not match the map (lost)";
const char kDropped[] = "scan match dropped (kidnapped?)";
const char kDiverged[] = "particle filter diverged";

// What AMCLLocalizer leaves in the navigation state.
const char kTrace[] = "localizer.amcl.covariance_trace";
const char kMatch[] = "localizer.amcl.match_score";
const char kRatio[] = "localizer.amcl.quality_ratio";

std::optional<std::string> value_in(const DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {return kv.value;}
  }
  return std::nullopt;
}

class AmclConvergenceEvaluatorTest : public ::testing::Test
{
protected:
  void make(const Parameters & parameters = Parameters())
  {
    evaluator_.reset();
    node_ = std::make_unique<crom::Component>("recovery_node", "/", parameters.arguments());
    evaluator_ = std::make_unique<easynav::AmclConvergenceEvaluator>();
    evaluator_->initialize(*node_, kName);
  }

  // As make(), with a debounce of 0.3 s and this match threshold.
  void make_scored(double match_threshold)
  {
    make(
      Parameters().set(std::string(kName) + ".match_threshold", match_threshold)
      .set(std::string(kName) + ".debounce_duration", 0.3));
  }

  // What the localizer leaves from now on. A metric it once left stays: it is given again.
  void localizer(
    double trace, std::optional<double> match = std::nullopt,
    std::optional<double> ratio = std::nullopt)
  {
    metric(kTrace, trace);
    metric(kMatch, match);
    metric(kRatio, ratio);
  }

  void metric(const std::string & key, std::optional<double> value)
  {
    if (value) {
      metrics_.set(key, *value);
      left_.insert(key);
    } else {
      EXPECT_EQ(left_.count(key), 0u) << key << " cannot be taken back from the state";
    }
  }

  // One update of an evaluator at this time.
  void update(easynav::AmclConvergenceEvaluator & evaluator, double seconds)
  {
    evaluator.restart_schedule();  // Its rate is not what is tested here.
    test_.at(seconds).run(
      *node_, [&](NavState & nav_state) {evaluator.internal_update(nav_state);});
  }

  // One update at this time: what it said.
  DiagnosticStatus step(double seconds)
  {
    const std::size_t before = test_.said.size();
    update(*evaluator_, seconds);
    EXPECT_EQ(test_.said.size(), before + 1) << "one diagnostic per update";
    return test_.said.empty() ? DiagnosticStatus() : test_.said.back();
  }

  easynav::testing::Domain domain_;
  TestState test_;
  // The localizer node, which writes its metrics.
  NavState metrics_ {test_.state().view("localizer_node")};
  std::set<std::string> left_;
  std::unique_ptr<crom::Component> node_;
  std::unique_ptr<easynav::AmclConvergenceEvaluator> evaluator_;
};

}  // namespace

// ---------------------------------------------------------------------------------------
// The cases of the official tests

TEST_F(AmclConvergenceEvaluatorTest, OkWithoutCovarianceData)
{
  make();
  const auto status = step(0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no covariance data yet");
  EXPECT_EQ(status.name, kName);
  EXPECT_EQ(status.hardware_id, "localizer.amcl");
  EXPECT_TRUE(status.values.empty());
}

TEST_F(AmclConvergenceEvaluatorTest, OkWhenCovarianceBelowThreshold)
{
  make();
  localizer(0.1);
  const auto status = step(0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "converged");
  EXPECT_EQ(status.name, kName);
  EXPECT_EQ(status.hardware_id, "localizer.amcl");
}

TEST_F(AmclConvergenceEvaluatorTest, ErrorWhenCovarianceAboveThreshold)
{
  make(Parameters().set(std::string(kName) + ".covariance_threshold", 0.5));
  localizer(2.5);
  const auto status = step(0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.hardware_id, "localizer.amcl");
  ASSERT_EQ(status.values.size(), 1u);
  EXPECT_EQ(status.values[0].key, "covariance_trace");
  EXPECT_NEAR(std::stod(status.values[0].value), 2.5, 1e-3);
}

TEST_F(AmclConvergenceEvaluatorTest, ACompactCloudThatDoesNotMatchTheMapIsLost)
{
  make_scored(0.3);
  localizer(0.01, 0.05, 1.0);  // Compact, but wrong.
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK) << "not before the debounce";
  EXPECT_EQ(step(0.12).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(0.24).level, DiagnosticStatus::OK);
  const auto status = step(0.36);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kLost);
  EXPECT_TRUE(value_in(status, "match_score"));
}

TEST_F(AmclConvergenceEvaluatorTest, AGoodMatchClearsItAndRestartsTheDebounce)
{
  make_scored(0.3);
  localizer(0.01, 0.05);
  step(0.0);
  step(0.12);
  step(0.24);
  EXPECT_EQ(step(0.36).level, DiagnosticStatus::ERROR);

  localizer(0.01, 0.6);
  const auto cleared = step(0.48);
  EXPECT_EQ(cleared.level, DiagnosticStatus::OK);
  EXPECT_EQ(cleared.message, "converged");

  // A short dip is not an error.
  localizer(0.01, 0.1);
  EXPECT_EQ(step(0.6).level, DiagnosticStatus::OK);
  localizer(0.01, 0.6);
  EXPECT_EQ(step(0.72).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(0.84).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(0.96).level, DiagnosticStatus::OK);

  // Low again: it is an error only after a whole debounce, counted from now.
  localizer(0.01, 0.1);
  EXPECT_EQ(step(1.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(1.25).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(1.5).level, DiagnosticStatus::ERROR);
}

TEST_F(AmclConvergenceEvaluatorTest, AMatchThresholdOfZeroDoesNotCheckTheMatch)
{
  make_scored(0.0);
  localizer(0.01, 0.0, 1.0);
  for (int i = 0; i < 5; ++i) {
    const auto status = step(0.12 * i);
    EXPECT_EQ(status.level, DiagnosticStatus::OK) << i;
    EXPECT_TRUE(value_in(status, "match_score")) << "still told";
  }
  EXPECT_EQ(step(100.0).level, DiagnosticStatus::OK);
}

TEST_F(AmclConvergenceEvaluatorTest, ASuddenDropOfTheMatchIsAKidnapping)
{
  make_scored(0.0);
  localizer(0.01, 0.5, 0.2);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  step(0.12);
  step(0.24);
  const auto status = step(0.36);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kDropped);

  localizer(0.01, 0.5, 0.9);
  EXPECT_EQ(step(0.48).level, DiagnosticStatus::OK);
}

TEST_F(AmclConvergenceEvaluatorTest, ASpreadCloudIsStillAnErrorAtOnce)
{
  make_scored(0.3);
  localizer(5.0, 0.9, 1.0);
  const auto status = step(0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kDiverged);
}

// ---------------------------------------------------------------------------------------
// What it tells

TEST_F(AmclConvergenceEvaluatorTest, ItTellsTheNumbersItJudgedInTheOrderItReadThem)
{
  make();
  localizer(0.25, 0.75, 1.5);
  const auto status = step(0.0);
  ASSERT_EQ(status.values.size(), 3u);
  EXPECT_EQ(status.values[0].key, "covariance_trace");
  EXPECT_EQ(status.values[0].value, "0.250000");
  EXPECT_EQ(status.values[1].key, "match_score");
  EXPECT_EQ(status.values[1].value, "0.750000");
  EXPECT_EQ(status.values[2].key, "quality_ratio");
  EXPECT_EQ(status.values[2].value, "1.500000");
}

TEST_F(AmclConvergenceEvaluatorTest, ItsDiagnosticIsLeftInTheNavigationState)
{
  make();
  localizer(3.0);
  step(0.0);
  const auto status = test_.diagnostic(kName);
  ASSERT_TRUE(status);
  EXPECT_EQ(status->name, kName);
  EXPECT_EQ(status->hardware_id, "localizer.amcl");
  EXPECT_EQ(status->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(
    test_.state().get_group_keys("diagnostics"),
    (std::vector<std::string>{
    std::string("diagnostics.") + kName + ".rate", std::string("diagnostics.") + kName}));
}

TEST_F(AmclConvergenceEvaluatorTest, ItReadsTheMetricsOfTheLocalizerNotItsDiagnostic)
{
  make();
  // What the localizer says to people has the same numbers: it is not what is read.
  auto said = recovery_testing::status_of(
    "localizer", DiagnosticStatus::OK, "localizer.amcl", "Localized");
  for (const char * key : {"covariance_trace", "match_score", "quality_ratio"}) {
    crom::diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = "9.000000";
    said.values.push_back(kv);
  }
  test_.say(said);
  EXPECT_EQ(step(0.0).message, "no covariance data yet");

  localizer(9.0);
  EXPECT_EQ(step(1.0).message, kDiverged);
}

TEST_F(AmclConvergenceEvaluatorTest, ItChangesNothingOfWhatTheLocalizerLeft)
{
  make();
  localizer(0.25, 0.75, 1.5);
  const auto changes = test_.state().changes(kTrace);
  for (const double t : {0.0, 1.0, 2.0}) {
    step(t);
  }
  NavState reader = test_.state().view("test");
  EXPECT_DOUBLE_EQ(reader.get<double>(kTrace), 0.25);
  EXPECT_DOUBLE_EQ(reader.get<double>(kMatch), 0.75);
  EXPECT_DOUBLE_EQ(reader.get<double>(kRatio), 1.5);
  EXPECT_EQ(test_.state().changes(kTrace), changes);
}

// ---------------------------------------------------------------------------------------
// The covariance

TEST_F(AmclConvergenceEvaluatorTest, ByDefaultACovarianceTraceOverOneIsDiverged)
{
  make();
  localizer(1.0);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK) << "exactly at the threshold";
  localizer(1.000001);
  EXPECT_EQ(step(1.0).level, DiagnosticStatus::ERROR);
  localizer(0.999999);
  EXPECT_EQ(step(2.0).level, DiagnosticStatus::OK) << "and it clears at once";
}

TEST_F(AmclConvergenceEvaluatorTest, TheCovarianceThresholdIsAParameter)
{
  make(Parameters().set(std::string(kName) + ".covariance_threshold", 0.25));
  localizer(0.25);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK) << "exactly at the threshold";
  localizer(0.250001);
  const auto status = step(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kDiverged);
}

TEST_F(AmclConvergenceEvaluatorTest, ScoresWithoutACovarianceAreNoData)
{
  // As a localizer that weighed its particles and has not said how spread they are.
  make();
  metric(kMatch, 0.0);
  metric(kRatio, 0.0);
  for (const double t : {0.0, 5.0, 10.0}) {
    const auto said = step(t);
    EXPECT_EQ(said.level, DiagnosticStatus::OK);
    EXPECT_EQ(said.message, "no covariance data yet");
    EXPECT_TRUE(said.values.empty());
  }
}

TEST_F(AmclConvergenceEvaluatorTest, ACovarianceThatIsNotFiniteIsJudgedAsTheNumberItIs)
{
  make();
  // As the official one with these numbers: infinite is over any threshold, NaN over none.
  localizer(std::numeric_limits<double>::infinity());
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::ERROR);
  localizer(std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(step(1.0).level, DiagnosticStatus::OK);
}

// ---------------------------------------------------------------------------------------
// The match score and the quality ratio

TEST_F(AmclConvergenceEvaluatorTest, ByDefaultAMatchUnderAHalfForTwoSecondsIsLost)
{
  make();
  localizer(0.1, 0.499999, 1.0);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(1.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(1.999).level, DiagnosticStatus::OK);
  const auto status = step(2.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << "exactly at the debounce";
  EXPECT_EQ(status.message, kLost);
  EXPECT_EQ(step(50.0).level, DiagnosticStatus::ERROR) << "for as long as it is low";
}

TEST_F(AmclConvergenceEvaluatorTest, AMatchExactlyAtItsThresholdIsNotLow)
{
  make();
  localizer(0.1, 0.5, 1.0);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(10.0).level, DiagnosticStatus::OK);
}

TEST_F(AmclConvergenceEvaluatorTest, ByDefaultARatioUnderAHalfForTwoSecondsIsAKidnapping)
{
  make();
  localizer(0.1, 0.9, 0.499999);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(1.999).level, DiagnosticStatus::OK);
  const auto status = step(2.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kDropped);
}

TEST_F(AmclConvergenceEvaluatorTest, ARatioExactlyAtItsThresholdIsNotLow)
{
  make();
  localizer(0.1, 0.9, 0.5);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(10.0).level, DiagnosticStatus::OK);
}

TEST_F(AmclConvergenceEvaluatorTest, TheRatioThresholdIsAParameter)
{
  make(
    Parameters().set(std::string(kName) + ".quality_ratio_threshold", 0.75)
    .set(std::string(kName) + ".debounce_duration", 0.5));
  localizer(0.1, 0.9, 0.75);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(5.0).level, DiagnosticStatus::OK) << "exactly at the threshold";
  localizer(0.1, 0.9, 0.749999);
  EXPECT_EQ(step(6.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(6.5).level, DiagnosticStatus::ERROR);
}

TEST_F(AmclConvergenceEvaluatorTest, ARatioThresholdOfZeroNeverTriggers)
{
  make(Parameters().set(std::string(kName) + ".quality_ratio_threshold", 0.0));
  localizer(0.1, 0.9, 0.0);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(10.0).level, DiagnosticStatus::OK);
}

TEST_F(AmclConvergenceEvaluatorTest, ADebounceOfZeroIsAnErrorAtOnce)
{
  make(Parameters().set(std::string(kName) + ".debounce_duration", 0.0));
  localizer(0.1, 0.1, 1.0);
  const auto status = step(0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kLost);
}

TEST_F(AmclConvergenceEvaluatorTest, WithoutAMatchScoreOnlyTheRatioCounts)
{
  make_scored(0.3);
  localizer(0.1, std::nullopt, 0.9);
  step(0.0);
  auto status = step(10.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_FALSE(value_in(status, "match_score"));
  EXPECT_TRUE(value_in(status, "quality_ratio"));

  localizer(0.1, std::nullopt, 0.2);
  step(11.0);
  status = step(11.5);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kDropped);
}

TEST_F(AmclConvergenceEvaluatorTest, WithoutAQualityRatioOnlyTheMatchCounts)
{
  make_scored(0.3);
  localizer(0.1, 0.9);
  step(0.0);
  auto status = step(10.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_TRUE(value_in(status, "match_score"));
  EXPECT_FALSE(value_in(status, "quality_ratio"));

  localizer(0.1, 0.2);
  step(11.0);
  status = step(11.5);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kLost);
}

TEST_F(AmclConvergenceEvaluatorTest, WithoutScoresOnlyTheCovarianceCounts)
{
  make_scored(0.3);
  localizer(0.1);
  step(0.0);
  const auto status = step(10.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "converged");
  ASSERT_EQ(status.values.size(), 1u);
  EXPECT_EQ(status.values[0].key, "covariance_trace");
}

TEST_F(AmclConvergenceEvaluatorTest, ScoresThatAreNotANumberAreNeverLow)
{
  // As the official one with these numbers: NaN is under no threshold.
  make_scored(0.3);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  localizer(0.1, nan, nan);
  step(0.0);
  const auto said = step(10.0);
  EXPECT_EQ(said.level, DiagnosticStatus::OK);
  EXPECT_EQ(said.message, "converged");
  EXPECT_EQ(said.values.size(), 3u) << "told all the same";
}

TEST_F(AmclConvergenceEvaluatorTest, WhenBothAreLowItSaysTheMatch)
{
  make_scored(0.3);
  localizer(0.1, 0.1, 0.1);
  step(0.0);
  EXPECT_EQ(step(0.5).message, kLost);
}

TEST_F(AmclConvergenceEvaluatorTest, TheDebounceGoesOnWhenTheReasonChanges)
{
  make_scored(0.3);
  localizer(0.1, 0.1, 1.0);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::OK);
  // The match recovers as the ratio drops: it was never fine in between.
  localizer(0.1, 0.9, 0.1);
  EXPECT_EQ(step(0.2).level, DiagnosticStatus::OK);
  const auto status = step(0.35);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kDropped);
}

TEST_F(AmclConvergenceEvaluatorTest, ASpreadCloudIsToldBeforeALowMatch)
{
  make_scored(0.3);
  localizer(5.0, 0.1, 0.1);
  EXPECT_EQ(step(0.0).message, kDiverged);
  EXPECT_EQ(step(1.0).message, kDiverged) << "also after the debounce";
  // Compact again, and the match was low all along: no new debounce.
  localizer(0.1, 0.1, 0.1);
  const auto status = step(1.1);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kLost);
}

// ---------------------------------------------------------------------------------------
// Sequences, and the time starting again

TEST_F(AmclConvergenceEvaluatorTest, ItTriggersClearsAndTriggersAgain)
{
  make();
  localizer(3.0, 0.9, 1.0);
  EXPECT_EQ(step(0.0).level, DiagnosticStatus::ERROR);
  EXPECT_EQ(step(1.0).level, DiagnosticStatus::ERROR);
  localizer(0.2, 0.9, 1.0);
  EXPECT_EQ(step(2.0).level, DiagnosticStatus::OK);
  localizer(3.0, 0.9, 1.0);
  EXPECT_EQ(step(3.0).level, DiagnosticStatus::ERROR);
  localizer(0.2, 0.1, 1.0);
  EXPECT_EQ(step(4.0).level, DiagnosticStatus::OK) << "compact: the match is debounced";
  EXPECT_EQ(step(6.0).level, DiagnosticStatus::ERROR);
  localizer(0.2, 0.9, 1.0);
  EXPECT_EQ(step(7.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(test_.said.size(), 7u) << "one diagnostic per update, OK included";
}

TEST_F(AmclConvergenceEvaluatorTest, WhenTheTimeStartsAgainTheDebounceIsCountedAfresh)
{
  make();
  localizer(0.1, 0.1, 1.0);
  EXPECT_EQ(step(100.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(101.0).level, DiagnosticStatus::OK);
  // The time started again (a simulator, a recording): low since now.
  EXPECT_EQ(step(1.0).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(2.999).level, DiagnosticStatus::OK);
  const auto status = step(3.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, kLost);
}

TEST_F(AmclConvergenceEvaluatorTest, WhenTheTimeStartsAgainAnErrorIsNotKeptWithoutItsDebounce)
{
  make();
  localizer(0.1, 0.1, 1.0);
  step(100.0);
  EXPECT_EQ(step(102.0).level, DiagnosticStatus::ERROR);
  EXPECT_EQ(step(0.5).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(2.5).level, DiagnosticStatus::ERROR);
}

TEST_F(AmclConvergenceEvaluatorTest, TwoEvaluatorsKeepTheirOwnDebounce)
{
  make_scored(0.3);
  easynav::AmclConvergenceEvaluator other;
  other.initialize(*node_, "other");  // Default parameters: 2 s.
  localizer(0.1, 0.1, 1.0);
  for (const double t : {0.0, 0.5}) {
    step(t);
    update(other, t);
  }
  const auto mine = test_.last_said(kName);
  const auto its = test_.last_said("other");
  ASSERT_TRUE(mine);
  ASSERT_TRUE(its);
  EXPECT_EQ(mine->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(its->level, DiagnosticStatus::OK);
  EXPECT_EQ(its->hardware_id, "localizer.amcl");
}

TEST_F(AmclConvergenceEvaluatorTest, AfterAReconfigurationItJudgesWhatTheLocalizerBeforeLeft)
{
  // The metrics stay in the state until the new localizer corrects for the first time; the
  // new evaluator judges them, with a debounce of its own.
  make();
  localizer(0.1, 0.1, 1.0);
  step(100.0);
  EXPECT_EQ(step(102.0).level, DiagnosticStatus::ERROR);

  make();  // EasyNav configured again: a new evaluator on the same state.
  EXPECT_EQ(step(103.0).level, DiagnosticStatus::OK) << "low since now, for this one";
  EXPECT_EQ(step(104.9).level, DiagnosticStatus::OK);
  EXPECT_EQ(step(105.0).level, DiagnosticStatus::ERROR);

  localizer(0.1, 0.9, 1.0);  // The first correction of the new localizer.
  EXPECT_EQ(step(105.1).level, DiagnosticStatus::OK);
}

TEST_F(AmclConvergenceEvaluatorTest, AfterAReconfigurationASpreadCloudLeftBeforeIsStillDiverged)
{
  make();
  localizer(3.0);
  EXPECT_EQ(step(0.0).message, kDiverged);
  make();
  EXPECT_EQ(step(1.0).message, kDiverged) << "no debounce for the covariance";
  localizer(0.2);
  EXPECT_EQ(step(1.1).message, "converged");
}

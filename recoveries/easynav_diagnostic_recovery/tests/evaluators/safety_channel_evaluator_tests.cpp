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
/// \brief The evaluator of the protective stops of the safety channel: what it says of each
/// state, and when a stop is an error.

#include <limits>
#include <stdexcept>
#include <string>

#include "gtest/gtest.h"

#include "easynav_core/SafetyChannel.hpp"
#include "easynav_diagnostic_recovery/evaluators/SafetyChannelEvaluator.hpp"

#include "EvaluatorTest.hpp"

using evaluator_testing::DiagnosticStatus;
using evaluator_testing::Parameters;

namespace
{

class SafetyChannelEvaluatorTest
  : public evaluator_testing::EvaluatorTest<easynav::SafetyChannelEvaluator>
{
protected:
  void start_with(double max_stop_time)
  {
    start(Parameters().set("eval.max_stop_time", max_stop_time));
  }
};

class SafetyChannelManagerTest : public recovery_testing::ManagerTest {};

}  // namespace

TEST_F(SafetyChannelEvaluatorTest, OkWithoutSafetyStatus)
{
  start();
  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.hardware_id, "safety_channel");
  EXPECT_EQ(status.message, "no safety status");
}

TEST_F(SafetyChannelEvaluatorTest, OkWithoutProtectiveStop)
{
  start();
  test_->set_protective_stop(false);
  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no protective stop");
  EXPECT_TRUE(status.values.empty());
}

TEST_F(SafetyChannelEvaluatorTest, ASpeedLimitIsOkAndShown)
{
  start();
  easynav::SafetyChannelState state;
  state.max_linear_vel = 0.3;
  state.max_angular_vel = 0.5;
  test_->set_safety_channel(state);
  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no protective stop, speed limited to 0.3 m/s");
}

TEST_F(SafetyChannelEvaluatorTest, AProtectiveStopIsAWarning)
{
  start();
  test_->set_protective_stop(true);
  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "protective stop by the safety channel");
  ASSERT_EQ(status.values.size(), 1u);
  EXPECT_EQ(status.values[0].key, "stop_duration");
  EXPECT_EQ(status.values[0].value, "0.000000");
}

TEST_F(SafetyChannelEvaluatorTest, ALostStatusIsReportedAsSuch)
{
  start_with(5.0);
  test_->set_protective_stop(true, true);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "safety status lost: robot stopped");
  status = update(6.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "safety status lost: robot stopped for too long");
}

TEST_F(SafetyChannelEvaluatorTest, WithoutMaxStopTimeAStopNeverEscalates)
{
  start_with(0.0);
  test_->set_protective_stop(true);
  update(1.0);
  const auto status = update(100000.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.values.at(0).value, "99999.000000");
}

TEST_F(SafetyChannelEvaluatorTest, ALongStopEscalatesToError)
{
  start_with(2.0);
  test_->set_protective_stop(true);
  ASSERT_EQ(update(10.0).level, DiagnosticStatus::WARN) << "not yet";
  EXPECT_EQ(update(11.999).level, DiagnosticStatus::WARN);
  const auto status = update(12.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << "exactly max_stop_time";
  EXPECT_EQ(status.message, "protective stop by the safety channel for too long");
  EXPECT_EQ(status.values.at(0).value, "2.000000");
}

TEST_F(SafetyChannelEvaluatorTest, EachStopCountsFromItsOwnStart)
{
  start_with(2.0);
  test_->set_protective_stop(true);
  update(10.0);
  ASSERT_EQ(update(11.5).level, DiagnosticStatus::WARN);

  test_->set_protective_stop(false);  // Released before max_stop_time...
  EXPECT_EQ(update(11.6).level, DiagnosticStatus::OK);

  test_->set_protective_stop(true);  // ...so a new stop starts its own count.
  EXPECT_EQ(update(11.7).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(13.6).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(13.7).level, DiagnosticStatus::ERROR);

  // Released after an error: fine again.
  test_->set_protective_stop(false);
  EXPECT_EQ(update(13.8).level, DiagnosticStatus::OK);
}

TEST_F(SafetyChannelEvaluatorTest, AnInvalidMaxStopTimeFailsToInitialize)
{
  for (const double value : {-1.0, -1e-9, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_THROW(start_with(value), std::runtime_error) << value;
  }
}

TEST_F(SafetyChannelEvaluatorTest, AStopThatBecomesALostStatusIsTheSameStop)
{
  start_with(2.0);
  test_->set_protective_stop(true);
  update(10.0);
  test_->set_protective_stop(true, true);
  EXPECT_EQ(update(11.0).message, "safety status lost: robot stopped");
  EXPECT_EQ(update(12.0).level, DiagnosticStatus::ERROR) << "stopped since 10 s";
}

TEST_F(SafetyChannelEvaluatorTest, IfTheTimeStartsAgainTheStopIsCountedFromThen)
{
  start_with(2.0);
  test_->set_protective_stop(true);
  update(1000.0);
  EXPECT_EQ(update(1.0).values.at(0).value, "0.000000");
  EXPECT_EQ(update(2.9).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(3.0).level, DiagnosticStatus::ERROR);
}

TEST_F(SafetyChannelManagerTest, TheManagerLoadsItAndItsDiagnosticReachesDiagnostics)
{
  start(
    evaluator_testing::manager_with(
      "channel", "easynav_diagnostic_recovery/SafetyChannelEvaluator"));
  ASSERT_EQ(manager_->get_num_evaluators(), 1u);
  world_.set_protective_stop(true);
  decide();
  const auto status = said("recovery_manager.channel");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::WARN);
  EXPECT_EQ(status->hardware_id, "safety_channel");
}

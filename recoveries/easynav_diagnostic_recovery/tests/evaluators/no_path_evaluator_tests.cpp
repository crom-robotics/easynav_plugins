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
/// \brief The evaluator of a missing or empty path: when it warns, when it is an error, and
/// what starts its confirmation again.

#include <string>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/evaluators/NoPathEvaluator.hpp"

#include "EvaluatorTest.hpp"

using evaluator_testing::DiagnosticStatus;
using evaluator_testing::Parameters;

namespace
{

class NoPathEvaluatorTest : public evaluator_testing::EvaluatorTest<easynav::NoPathEvaluator>
{
protected:
  // The planner gave a path with this many poses.
  void set_path(std::size_t poses)
  {
    test_->path.poses.assign(poses, crom::geometry_msgs::msg::PoseStamped());
    test_->situation.path = &test_->path;
  }

  // As before the planner gave any.
  void no_path() {test_->situation.path = nullptr;}
};

class NoPathManagerTest : public recovery_testing::ManagerTest {};

}  // namespace

TEST_F(NoPathEvaluatorTest, OkWithoutAnActiveGoal)
{
  // No goals at all (before the first mission): no path is expected.
  start();
  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no active goal");
  EXPECT_EQ(status.hardware_id, "planner");
  EXPECT_TRUE(status.values.empty());
}

TEST_F(NoPathEvaluatorTest, OkWithEmptyGoalsListEvenWithNoPath)
{
  start();
  test_->set_goals(0);  // Present but empty: no active goal
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no active goal");

  // Not even an empty path that lasts is a failure then.
  set_path(0);
  update(2.0);
  status = update(10.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no active goal");
}

TEST_F(NoPathEvaluatorTest, WarnsWhenNoPathYetWithAnActiveGoal)
{
  start();
  test_->set_goals(1);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "no path published yet");
  EXPECT_EQ(status.hardware_id, "planner");

  // It stays a warning however long it lasts.
  status = update(100.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "no path published yet");
}

TEST_F(NoPathEvaluatorTest, AnEmptyPathIsAnErrorOnlyAfterTheDebounce)
{
  start(Parameters().set("eval.debounce_duration", 0.5));
  test_->set_goals(1);
  set_path(0);

  auto status = update(10.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "empty path, confirming");
  EXPECT_EQ(status.hardware_id, "planner");

  // Still within the 0.5 s
  EXPECT_EQ(update(10.2).level, DiagnosticStatus::WARN);

  // Past it, and while it lasts
  status = update(10.6);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "planner produced an empty path");
  EXPECT_EQ(status.hardware_id, "planner");
  EXPECT_EQ(update(10.72).level, DiagnosticStatus::ERROR);
  EXPECT_EQ(update(60.0).level, DiagnosticStatus::ERROR);
}

TEST_F(NoPathEvaluatorTest, TheDebounceEndsExactlyAtItsDuration)
{
  start(Parameters().set("eval.debounce_duration", 0.5));
  test_->set_goals(1);
  set_path(0);
  EXPECT_EQ(update(10.0).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(10.499).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(10.5).level, DiagnosticStatus::ERROR) << "lasted the whole duration";
}

TEST_F(NoPathEvaluatorTest, ByDefaultAnEmptyPathMustLastOneSecond)
{
  start();
  test_->set_goals(1);
  set_path(0);
  EXPECT_EQ(update(5.0).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(5.6).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(5.999).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(6.0).level, DiagnosticStatus::ERROR);
  EXPECT_EQ(update(6.1).level, DiagnosticStatus::ERROR);
}

TEST_F(NoPathEvaluatorTest, ZeroDebounceIsAnErrorAtOnce)
{
  start(Parameters().set("eval.debounce_duration", 0.0));
  test_->set_goals(1);
  set_path(0);
  const auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "planner produced an empty path");
}

TEST_F(NoPathEvaluatorTest, ANegativeDebounceIsAnErrorAtOnceToo)
{
  // Not refused, as in the reference: nothing lasts less than a negative time.
  EXPECT_NO_THROW(start(Parameters().set("eval.debounce_duration", -1.0)));
  test_->set_goals(1);
  set_path(0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::ERROR);
}

TEST_F(NoPathEvaluatorTest, APathInBetweenRestartsTheDebounce)
{
  start(Parameters().set("eval.debounce_duration", 0.4));
  test_->set_goals(1);

  // Empty, a path again (one cycle), empty: never 0.4 s in a row
  double t = 1.0;
  for (int i = 0; i < 4; ++i) {
    set_path(0);
    EXPECT_EQ(update(t += 0.15).level, DiagnosticStatus::WARN) << i;
    EXPECT_EQ(update(t += 0.15).level, DiagnosticStatus::WARN) << i;

    set_path(1);
    const auto status = update(t += 0.12);
    EXPECT_EQ(status.level, DiagnosticStatus::OK) << i;
    EXPECT_EQ(status.message, "path available") << i;
  }

  // And a full one is needed after the last path.
  set_path(0);
  const double emptied = t += 0.1;
  EXPECT_EQ(update(emptied).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(emptied + 0.39).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(emptied + 0.41).level, DiagnosticStatus::ERROR);
}

TEST_F(NoPathEvaluatorTest, ANewGoalRestartsTheDebounce)
{
  start(Parameters().set("eval.debounce_duration", 0.4));
  test_->set_goals(1);
  set_path(0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(1.45).level, DiagnosticStatus::ERROR);

  // The goal is gone (finished or cancelled), then a new one, still without a path
  test_->set_goals(0);
  auto status = update(1.52);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no active goal");

  test_->set_goals(2);
  status = update(1.64);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "empty path, confirming");
  EXPECT_EQ(update(2.03).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(2.05).level, DiagnosticStatus::ERROR) << "0.4 s from the new goal";
}

TEST_F(NoPathEvaluatorTest, LosingThePathRestartsTheDebounce)
{
  start(Parameters().set("eval.debounce_duration", 0.4));
  test_->set_goals(1);
  set_path(0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(1.5).level, DiagnosticStatus::ERROR);

  no_path();
  const auto status = update(1.6);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "no path published yet");

  set_path(0);
  EXPECT_EQ(update(1.7).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(2.2).level, DiagnosticStatus::ERROR);
}

TEST_F(NoPathEvaluatorTest, OkWhenPathHasPosesWithAnActiveGoal)
{
  start();
  test_->set_goals(1);
  set_path(1);
  auto status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "path available");
  EXPECT_EQ(status.hardware_id, "planner");

  set_path(250);
  status = update(50.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "path available");
}

TEST_F(NoPathEvaluatorTest, AnErrorClearsWithAPathAndComesBackAfterAnotherDebounce)
{
  start();
  test_->set_goals(1);
  set_path(0);
  EXPECT_EQ(update(1.0).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::ERROR);

  set_path(3);
  EXPECT_EQ(update(2.1).level, DiagnosticStatus::OK);

  set_path(0);
  EXPECT_EQ(update(2.2).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(3.1).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(3.3).level, DiagnosticStatus::ERROR);
}

TEST_F(NoPathEvaluatorTest, WhenTheTimeStartsAgainTheDebounceStartsAgain)
{
  start();
  test_->set_goals(1);
  set_path(0);
  EXPECT_EQ(update(100.0).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(100.5).level, DiagnosticStatus::WARN);

  // A simulator or a recording started again: an earlier time.
  auto status = update(3.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "empty path, confirming");
  EXPECT_EQ(update(3.9).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(4.0).level, DiagnosticStatus::ERROR) << "a second from the new time";

  // Also when it was an error already.
  status = update(1.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(1.999).level, DiagnosticStatus::WARN);
  EXPECT_EQ(update(2.0).level, DiagnosticStatus::ERROR);
}

TEST_F(NoPathManagerTest, TheManagerLoadsItAndItsDiagnosticReachesDiagnostics)
{
  start(
    evaluator_testing::manager_with("no_path", "easynav_diagnostic_recovery/NoPathEvaluator"));
  ASSERT_EQ(manager_->get_num_evaluators(), 1u);
  decide();
  const auto status = said("recovery_manager.no_path");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::OK);
  EXPECT_EQ(status->hardware_id, "planner");
  EXPECT_EQ(status->message, "no active goal");
}

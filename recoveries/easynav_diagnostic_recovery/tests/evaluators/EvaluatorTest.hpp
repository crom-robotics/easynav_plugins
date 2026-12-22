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
/// \brief What the tests of the evaluators share: one evaluator alone, updated at the times
/// the test says.

#ifndef RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__EVALUATORTEST_HPP_
#define RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__EVALUATORTEST_HPP_

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

namespace evaluator_testing
{

using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;
using recovery_testing::status_of;
using Names = std::vector<std::string>;

/// The parameters of a manager with one evaluator, "recovery_manager.<name>".
inline Parameters manager_with(const std::string & name, const std::string & plugin)
{
  return Parameters().set("recovery_manager.evaluator_types", Names{name})
         .set("recovery_manager." + name + ".plugin", plugin);
}

/// An evaluator in a component, with a situation the test fills in.
template<typename EvaluatorT>
class EvaluatorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }

  void TearDown() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
  }

  /// Makes the evaluator "eval" with these parameters ("eval.<param>").
  void start(const Parameters & parameters = Parameters())
  {
    evaluator_.reset();
    test_.reset();
    node_.reset();
    node_ = std::make_unique<crom::Component>("recovery_node", "/", parameters.arguments());
    test_ = std::make_unique<recovery_testing::TestSituation>(*node_);
    evaluator_ = std::make_unique<EvaluatorT>();
    evaluator_->initialize(*node_, "eval");
  }

  /// One update at this time, whatever its rate; the diagnostic it said.
  DiagnosticStatus update(double seconds)
  {
    const auto before = test_->actions.said.size();
    evaluator_->restart_schedule();
    easynav::testing::in_cycles(
      *node_, [&](crom::Cycle & cycle) {evaluator_->internal_update(cycle, test_->at(seconds));});
    const auto & said = test_->actions.said;
    EXPECT_EQ(said.size(), before + 1) << "one diagnostic in every update";
    if (said.size() != before + 1) {return DiagnosticStatus();}
    EXPECT_EQ(said.back().name, "eval");
    return said.back();
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> node_;
  std::unique_ptr<recovery_testing::TestSituation> test_;
  std::unique_ptr<EvaluatorT> evaluator_;
};

}  // namespace evaluator_testing

#endif  // RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__EVALUATORTEST_HPP_

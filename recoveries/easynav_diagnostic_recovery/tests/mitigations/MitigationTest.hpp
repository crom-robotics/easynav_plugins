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
/// \brief What the tests of the mitigations share: a mitigation alone, its hooks run in the
/// loop it works in (the real-time one if it commands the robot) at the times the test says.

#ifndef RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__MITIGATIONS__MITIGATIONTEST_HPP_
#define RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__MITIGATIONS__MITIGATIONTEST_HPP_

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

namespace mitigation_testing
{

using easynav::NavState;
using easynav_diagnostic_recovery::RecoveryMitigationBase;
using easynav_diagnostic_recovery::RecoveryStatus;

/// The navigation state of a test (`test_`) and how the hooks of a mitigation are run on it.
class MitigationTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
  recovery_testing::TestState test_;

private:
  recovery_testing::TestState * world_ {&test_};

  // As the manager does: in the real-time loop if it commands the robot.
  template<typename Hook>
  auto run(RecoveryMitigationBase & mitigation, Hook && hook)
  {
    auto & node = mitigation.get_component();
    return mitigation.requires_control() ?
           world_->run_rt(node, hook) : world_->run(node, hook);
  }

protected:
  /// The hooks run from now on work on `world` instead of `test_`: a navigation state never
  /// loses a key, so a test that needs one missing (no robot pose) uses another state.
  void in(recovery_testing::TestState & world) {world_ = &world;}

  /// on_start() at the time of the test, or at `seconds`.
  void start(RecoveryMitigationBase & mitigation)
  {
    run(mitigation, [&](NavState & nav_state) {mitigation.internal_start(nav_state);});
  }
  void start(RecoveryMitigationBase & mitigation, double seconds)
  {
    world_->at(seconds);
    start(mitigation);
  }

  /// One on_cycle(); what it ended in.
  RecoveryStatus cycle(RecoveryMitigationBase & mitigation)
  {
    return run(
      mitigation, [&](NavState & nav_state) {return mitigation.internal_cycle(nav_state);});
  }
  RecoveryStatus cycle(RecoveryMitigationBase & mitigation, double seconds)
  {
    world_->at(seconds);
    return cycle(mitigation);
  }

  /// on_stop().
  void stop(RecoveryMitigationBase & mitigation)
  {
    run(mitigation, [&](NavState & nav_state) {mitigation.internal_stop(nav_state);});
  }
  void stop(RecoveryMitigationBase & mitigation, double seconds)
  {
    world_->at(seconds);
    stop(mitigation);
  }
};

}  // namespace mitigation_testing

#endif  // RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__MITIGATIONS__MITIGATIONTEST_HPP_

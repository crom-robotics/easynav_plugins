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
/// \brief An evaluator that checks nothing: a reference, and for tests.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYEVALUATOR_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYEVALUATOR_HPP_

#include <cstdint>
#include <string>

#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"

namespace easynav_diagnostic_recovery
{

/**
 * @class DummyEvaluator
 * @brief Says the same diagnostic in every update: OK "dummy evaluator: nothing checked"
 * unless told otherwise ("<plugin>.level", ".message", ".hardware_id").
 */
class DummyEvaluator : public RecoveryEvaluatorBase
{
public:
  void on_initialize() override;

  /// @brief How many times it was updated.
  [[nodiscard]] std::uint64_t get_update_count() const {return updates_;}

protected:
  void update(easynav::NavState & nav_state) override;

private:
  DiagnosticStatus status_;
  std::uint64_t updates_ {0};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYEVALUATOR_HPP_

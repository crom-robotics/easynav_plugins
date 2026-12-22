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
/// \brief An evaluator: the planner gives no path, or an empty one.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__NOPATHEVALUATOR_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__NOPATHEVALUATOR_HPP_

#include <optional>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"

namespace easynav
{

/**
 * @class NoPathEvaluator
 * @brief Diagnoses a missing or empty path of the planner (hardware_id "planner").
 *
 * It only knows the path any planner gives, nothing of a specific planner.
 *
 * An empty path is an ERROR only once it has lasted "debounce_duration" seconds: a planner may
 * fail for a single cycle (e.g. with the robot inside the inflated zone) and plan again at once.
 */
class NoPathEvaluator : public easynav_diagnostic_recovery::RecoveryEvaluatorBase
{
public:
  NoPathEvaluator() = default;
  ~NoPathEvaluator() = default;

  void on_initialize() override;

protected:
  void update(NavState & nav_state) override;

private:
  /// @brief Seconds the path must stay empty before it is an ERROR.
  double debounce_duration_ {1.0};

  /// @brief Since when the path has been empty, with an active goal.
  std::optional<crom::Time> empty_since_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__NOPATHEVALUATOR_HPP_

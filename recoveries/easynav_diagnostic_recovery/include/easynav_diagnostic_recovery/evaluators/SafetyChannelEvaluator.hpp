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
/// \brief An evaluator: the safety channel keeps the robot stopped.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__SAFETYCHANNELEVALUATOR_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__SAFETYCHANNELEVALUATOR_HPP_

#include <optional>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"

namespace easynav
{

/**
 * @class SafetyChannelEvaluator
 * @brief Diagnoses protective stops of the safety channel (hardware_id "safety_channel").
 *
 * Reads "safety_status" (SafetyChannelState, see system_node's "safety.status.timeout").
 * During a protective stop (or with the safety status lost) it reports WARN; once the stop
 * lasts "max_stop_time" seconds (0: never), ERROR, so a mitigation can handle it. EasyNav
 * keeps the mission during the stop and resumes it after.
 */
class SafetyChannelEvaluator : public easynav_diagnostic_recovery::RecoveryEvaluatorBase
{
public:
  SafetyChannelEvaluator() = default;
  ~SafetyChannelEvaluator() = default;

  void on_initialize() override;

protected:
  void update(NavState & nav_state) override;

private:
  /// @brief Seconds of protective stop before it is an ERROR (0: only a WARN).
  double max_stop_time_ {0.0};

  /// @brief Since when the current protective stop lasts.
  std::optional<crom::Time> stop_start_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__SAFETYCHANNELEVALUATOR_HPP_

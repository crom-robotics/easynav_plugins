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
/// \brief Base class of the evaluators: what detects a problem and says it as a diagnostic.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYEVALUATORBASE_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYEVALUATORBASE_HPP_

#include <chrono>
#include <optional>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryPluginBase.hpp"

namespace easynav_diagnostic_recovery
{

/**
 * @class RecoveryEvaluatorBase
 * @brief An evaluator: it reads the navigation state and says a diagnostic, OK included, in
 * every update.
 *
 * It runs in the loop that is not real-time, at "<plugin>.freq" (10 Hz by default; never
 * more often than the recovery manager itself). Its diagnostic is "diagnostics.<plugin>" in
 * the navigation state, a member of the group "diagnostics", with the name of the plugin
 * ("recovery_manager.<type>"); mitigations tell which ones they handle by its hardware_id.
 * An evaluator only reads the navigation state and says its diagnostic: it never acts.
 */
class RecoveryEvaluatorBase : public RecoveryPluginBase
{
public:
  RecoveryEvaluatorBase() = default;
  virtual ~RecoveryEvaluatorBase() = default;

  /// @brief Runs update() if it is time to, without letting it escape. In a cycle.
  void internal_update(easynav::NavState & nav_state);

  /// @brief Called when EasyNav is activated.
  virtual void on_activate() {}

  /// @brief Called when EasyNav is deactivated.
  virtual void on_deactivate() {}

  /// @brief Its timings start afresh: the time it was not active is not slowness.
  void restart_schedule()
  {
    next_update_.reset();
    reset_rate_monitors();
  }

protected:
  /// @brief Whether update() runs in this cycle: by default, at "<plugin>.freq", without
  /// drift. An evaluator that measures another time (the wall clock) says its own.
  virtual bool is_time_to_update();

  /// @brief Reads the navigation state and says its diagnostic (publish_diagnostic()).
  virtual void update(easynav::NavState & nav_state) = 0;

  /// @brief Says the diagnostic of this evaluator: "diagnostics.<plugin>" in the navigation
  /// state. Its name is set to the plugin's.
  void publish_diagnostic(easynav::NavState & nav_state, const DiagnosticStatus & status)
  {
    set_diagnostic(nav_state, status);
  }

  [[nodiscard]] bool runs_in_real_time() const final {return false;}

private:
  std::optional<crom::Time> next_update_;
  // Its own: what one plugin says does not silence another.
  crom::Throttle rarely_ {std::chrono::seconds(1)};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYEVALUATORBASE_HPP_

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
/// \brief What the three kinds of plugins of the recovery system share.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYPLUGINBASE_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYPLUGINBASE_HPP_

#include <optional>
#include <string>
#include <utility>

#include "crom/crom.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "easynav_diagnostic_recovery/RecoveryState.hpp"

namespace easynav_diagnostic_recovery
{

/**
 * @class RecoveryPluginBase
 * @brief What evaluators, mitigations and safety reflexes share: how they read the navigation
 * state they are given, the time of their cycle and their transforms.
 *
 * A plugin runs in one loop of the recovery manager, with the view of the navigation state
 * of that loop: what it reads holds still for the whole cycle, reading never waits, and what
 * it writes it writes as "recovery_node". Nothing read from the navigation state is changed.
 */
class RecoveryPluginBase : public easynav::MethodBase
{
public:
  RecoveryPluginBase() = default;
  virtual ~RecoveryPluginBase() = default;

protected:
  /// @brief Whether its hooks run in the real-time loop.
  [[nodiscard]] virtual bool runs_in_real_time() const = 0;

  /// @brief The time of the cycle in progress (cycle().now()): the time of the whole hook.
  [[nodiscard]] static crom::Time now() {return cycle_now();}

  /// @brief The transforms as the loop it runs in sees them. A plugin of the real-time loop
  /// that uses them asks for them in on_initialize() too: making them allocates memory.
  [[nodiscard]] crom::Tf & tf() {return runs_in_real_time() ? get_rt_tf() : get_tf();}

  /// @brief The diagnostics of all of EasyNav (the group "diagnostics"), as this cycle sees
  /// them. Good until the hook returns.
  [[nodiscard]] Diagnostics diagnostics(const easynav::NavState & nav_state)
  {
    return diagnostics_.read(nav_state);
  }

  /// @brief The points of every sensor, one perception per sensor, as this cycle sees them.
  /// Good until the hook returns. One that is not `valid` has no usable data.
  [[nodiscard]] const easynav::PointPerceptions & point_perceptions(
    const easynav::NavState & nav_state)
  {
    return points_.read(nav_state);
  }

  /// @brief Leaves `status` as the diagnostic of this plugin: "diagnostics.<plugin>", a
  /// member of the group "diagnostics". Its name is set to the plugin's.
  void set_diagnostic(easynav::NavState & nav_state, const DiagnosticStatus & status);

  /// @brief The key of the diagnostic of this plugin: "diagnostics.<plugin>".
  [[nodiscard]] const std::string & diagnostic_key();

  /// @brief Runs `work` as a stretch of the cycle with a name of its own, which `crom trace`
  /// shows with how long it took. Outside a cycle, it just runs.
  template<typename Work>
  static auto traced(const crom::SpanName & name, Work && work)
  {
    if (!easynav::in_cycle()) {
      return work();
    }
    auto span = easynav::current_cycle().span(name);
    return work();
  }

  /// @brief "<plugin>.<what>", made the first time it is asked for: nothing copied later.
  const crom::SpanName & span_name(std::optional<crom::SpanName> & name, const char * what);

private:
  DiagnosticsReader diagnostics_;
  easynav::PointPerceptionsReader points_ {easynav::PointPerceptionsReader::by_type()};
  std::string diagnostic_key_;
  DiagnosticStatus diagnostic_;  // Keeps its room: said again without allocating.
  bool in_group_ {false};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYPLUGINBASE_HPP_

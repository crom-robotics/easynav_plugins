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
/// \brief A mitigation that does nothing: a reference, and for tests.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYMITIGATION_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYMITIGATION_HPP_

#include <cstdint>
#include <string>

#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"

namespace easynav_diagnostic_recovery
{

/**
 * @class DummyMitigation
 * @brief Accepts any diagnostic that is not OK and succeeds in its first cycle.
 *
 * Parameters ("<plugin>."): "requires_control" (false), "should_fail" (false: it ends
 * failed), "cycles" (0: how many cycles it runs before ending), "hardware_id" ("": the
 * only one it handles; any if empty), "throw_in_cycle" (false), "linear_speed" (0.0, m/s:
 * what it commands while it runs, if it requires control), "cancel_mission" (false: it asks
 * for the mission to be aborted when it starts) and "shutdown_reason" ("": if not empty, it
 * asks for EasyNav to terminate when it starts).
 */
class DummyMitigation : public RecoveryMitigationBase
{
public:
  void on_initialize() override;
  [[nodiscard]] bool can_handle(const DiagnosticStatus & status) const override;
  [[nodiscard]] bool requires_control() const override {return requires_control_;}

protected:
  void on_start(easynav::NavState & nav_state) override;
  RecoveryStatus on_cycle(easynav::NavState & nav_state) override;
  void on_stop(easynav::NavState & nav_state) override;

private:
  bool requires_control_ {false};
  bool should_fail_ {false};
  bool throw_in_cycle_ {false};
  std::int64_t cycles_ {0};
  double linear_speed_ {0.0};
  std::string hardware_id_;
  bool cancel_mission_ {false};
  std::string shutdown_reason_;
  std::int64_t done_ {0};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYMITIGATION_HPP_

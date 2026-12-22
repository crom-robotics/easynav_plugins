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
/// \brief Base class of the mitigations: what acts on a diagnostic.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYMITIGATIONBASE_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYMITIGATIONBASE_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_core/MethodBase.hpp"
#include "easynav_diagnostic_recovery/Situation.hpp"

namespace easynav_diagnostic_recovery
{

/// @brief What a cycle of a mitigation ends in.
enum class RecoveryStatus
{
  RUNNING,    ///< Still working; on_cycle() is called again in the next cycle.
  SUCCEEDED,  ///< Done; the diagnostic that started it is taken as handled.
  FAILED      ///< Gave up; the manager may try the next mitigation that applies.
};

/**
 * @class RecoveryMitigationBase
 * @brief A mitigation: started for a diagnostic it can handle, it works cycle by cycle until
 * it succeeds or gives up.
 *
 * One that requires_control() commands the robot: it is started, cycled and stopped in the
 * real-time loop, right before the velocity command is published, and must command in every
 * cycle (a command lasts one). One that does not runs in the loop that is not real-time and
 * never commands the robot. can_handle() and requires_control() are asked from the loop
 * that decides whichever the mitigation runs in: they must only read what on_initialize()
 * set. Its start, each of its cycles and its stop are traced ("<plugin>.start", ".cycle",
 * ".stop").
 */
class RecoveryMitigationBase : public easynav::MethodBase
{
public:
  RecoveryMitigationBase() = default;
  virtual ~RecoveryMitigationBase() = default;

  /// @brief Whether this mitigation handles a diagnostic (by its hardware_id and level).
  [[nodiscard]] virtual bool can_handle(const DiagnosticStatus & status) const = 0;

  /// @brief Whether it commands the robot while it works.
  [[nodiscard]] virtual bool requires_control() const {return false;}

  /// @brief Runs on_start() without letting it escape.
  void internal_start(Situation & situation);

  /// @brief Runs on_cycle(); if it throws, the robot is stopped and it has failed.
  RecoveryStatus internal_cycle(Situation & situation);

  /// @brief Runs on_stop() without letting it escape.
  void internal_stop(Situation & situation);

protected:
  /// @brief Called once when the manager selects it.
  virtual void on_start([[maybe_unused]] Situation & situation) {}

  /// @brief One cycle of work.
  virtual RecoveryStatus on_cycle(Situation & situation) = 0;

  /// @brief Called once when it ends, whatever the result.
  virtual void on_stop([[maybe_unused]] Situation & situation) {}

  /// @brief Takes over the motion of the robot in this cycle: smoothed within the robot
  /// limits, preferred over the controller. Only with requires_control().
  void command_velocity(Situation & situation, const crom::geometry_msgs::msg::TwistStamped & cmd);

  /// @brief Commands the robot to stop in this cycle. Only with requires_control().
  void stop_robot(Situation & situation);

  /// @brief Tells people what it does: in the log at \p level (rcl_interfaces/msg/Log) and
  /// on "mitigation", where the TUI shows it.
  void report(Situation & situation, std::uint8_t level, const std::string & msg);

  /// @brief Asks for the mission to be aborted, telling its client the diagnostics in error.
  void cancel_mission(Situation & situation);

  /// @brief Asks for EasyNav to terminate, because of \p reason.
  void request_shutdown(Situation & situation, const std::string & reason);

private:
  // "<plugin>.start", ".cycle" and ".stop" in `crom trace`: made once, nothing copied later.
  const crom::SpanName & span_name(std::optional<crom::SpanName> & name, const char * what);
  std::optional<crom::SpanName> start_span_;
  std::optional<crom::SpanName> cycle_span_;
  std::optional<crom::SpanName> stop_span_;
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYMITIGATIONBASE_HPP_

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
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "crom/crom.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryPluginBase.hpp"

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
 * real-time loop, with the view of the navigation state of that loop, right before the
 * velocity command is published, and must command in every cycle (a command lasts one). One
 * that does not runs in the loop that is not real-time and never commands the robot. Either
 * way all its hooks run in one loop. can_handle() and requires_control() are asked from the
 * loop that decides whichever the mitigation runs in: they must only read what
 * on_initialize() set. Its start, each of its cycles and its stop are traced
 * ("<plugin>.start", ".cycle", ".stop").
 */
class RecoveryMitigationBase : public RecoveryPluginBase
{
public:
  RecoveryMitigationBase() = default;
  virtual ~RecoveryMitigationBase() = default;

  /// @brief Where its reports go besides the navigation state: the mailbox of the manager
  /// that loaded it, so that none is lost between two looks of the loop that tells them.
  void set_reports(std::shared_ptr<crom::MailboxSender<crom::rcl_interfaces::msg::Log>> reports)
  {
    reports_ = std::move(reports);
  }

  /// @brief Whether this mitigation handles a diagnostic (by its hardware_id and level).
  [[nodiscard]] virtual bool can_handle(const DiagnosticStatus & status) const = 0;

  /// @brief Whether it commands the robot while it works.
  [[nodiscard]] virtual bool requires_control() const {return false;}

  /// @brief Runs on_start() without letting it escape.
  void internal_start(easynav::NavState & nav_state);

  /// @brief Runs on_cycle(); if it throws, the robot is stopped and it has failed.
  RecoveryStatus internal_cycle(easynav::NavState & nav_state);

  /// @brief Runs on_stop() without letting it escape.
  void internal_stop(easynav::NavState & nav_state);

protected:
  /// @brief Called once when the manager selects it.
  virtual void on_start([[maybe_unused]] easynav::NavState & nav_state) {}

  /// @brief One cycle of work.
  virtual RecoveryStatus on_cycle(easynav::NavState & nav_state) = 0;

  /// @brief Called once when it ends, whatever the result.
  virtual void on_stop([[maybe_unused]] easynav::NavState & nav_state) {}

  /// @brief Takes over the motion of the robot in this cycle ("cmd_vel.proposal.takeover"):
  /// smoothed within the robot limits, preferred over the controller.
  /// @throws std::logic_error Without requires_control().
  void command_velocity(
    easynav::NavState & nav_state, const crom::geometry_msgs::msg::TwistStamped & cmd);

  /// @brief Commands the robot to stop in this cycle. Only with requires_control().
  void stop_robot(easynav::NavState & nav_state);

  /// @brief Tells people what it does: in the log at `level` (rcl_interfaces/msg/Log), in
  /// "mitigation.pending_report" (the last one, for whoever looks at the navigation state)
  /// and on "mitigation", where the TUI shows it: every report reaches it, in order (a
  /// mailbox of CROM takes them to the manager). One that would report in every cycle must
  /// not: the mailbox has room for a burst, not for a stream.
  void report(easynav::NavState & nav_state, std::uint8_t level, const std::string & msg);

  /// @brief Asks for the mission to be aborted ("mission_cancel_requested"): the manager
  /// tells its client the diagnostics in error.
  void cancel_mission(easynav::NavState & nav_state);

  /// @brief Asks for EasyNav to terminate ("system_shutdown_requested"), because of
  /// `reason` ("system_shutdown_reason").
  void request_shutdown(easynav::NavState & nav_state, const std::string & reason);

  [[nodiscard]] bool runs_in_real_time() const final {return requires_control();}

private:
  // What it tells people, in order, for the manager to publish: sending never waits.
  std::shared_ptr<crom::MailboxSender<crom::rcl_interfaces::msg::Log>> reports_;
  // "<plugin>.start", ".cycle" and ".stop" in `crom trace`.
  std::optional<crom::SpanName> start_span_;
  std::optional<crom::SpanName> cycle_span_;
  std::optional<crom::SpanName> stop_span_;
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYMITIGATIONBASE_HPP_

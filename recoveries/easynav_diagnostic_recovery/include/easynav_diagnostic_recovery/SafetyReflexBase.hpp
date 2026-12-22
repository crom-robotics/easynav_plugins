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
/// \brief Base class of the safety reflexes: checked in every real-time cycle.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__SAFETYREFLEXBASE_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__SAFETYREFLEXBASE_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryPluginBase.hpp"

namespace easynav_diagnostic_recovery
{

/**
 * @class SafetyReflexBase
 * @brief A safety reflex: in every real-time cycle, whoever commands the robot, it checks
 * the command about to go out and overrides it if it must.
 *
 * It runs with the view of the navigation state of the real-time loop. Its diagnostic
 * ("diagnostics.<plugin>", hardware_id "safety_reflex", the name of the plugin) is written
 * when its level changes: OK "not triggered", WARN "triggered", ERROR if its code failed
 * (the robot is stopped then). Each cycle is traced: "<plugin>.reflex", and its check inside
 * it, "<plugin>.check".
 */
class SafetyReflexBase : public RecoveryPluginBase
{
public:
  static constexpr char kHardwareId[] = "safety_reflex";

  SafetyReflexBase() = default;
  virtual ~SafetyReflexBase() = default;

  /// @brief Runs check() and, if it triggers, mitigate(); failing safe if either throws.
  /// @return Whether it commanded the robot.
  bool internal_check_and_mitigate(easynav::NavState & nav_state);

protected:
  /// @brief Whether the reflex triggers in this cycle.
  virtual bool check(easynav::NavState & nav_state) = 0;

  /// @brief What it does when it triggers (override_velocity(), stop_robot()).
  virtual void mitigate(easynav::NavState & nav_state) = 0;

  /// @brief The command about to move the robot in this cycle, before any reflex: what a
  /// mitigation proposed ("cmd_vel.proposal.takeover"), or else what the controller did
  /// ("cmd_vel.proposal.controller"). None if nobody proposed in this cycle.
  [[nodiscard]] std::optional<crom::geometry_msgs::msg::TwistStamped> commanded_velocity(
    const easynav::NavState & nav_state) const;

  /// @brief Emergency override in this cycle ("cmd_vel.proposal.override"): published as it
  /// is, above everything else.
  void override_velocity(
    easynav::NavState & nav_state, const crom::geometry_msgs::msg::TwistStamped & cmd);

  /// @brief Overrides the command with a stop in this cycle.
  void stop_robot(easynav::NavState & nav_state);

  [[nodiscard]] bool runs_in_real_time() const final {return true;}

private:
  bool check_and_mitigate(easynav::NavState & nav_state);
  void report_diagnostic(
    easynav::NavState & nav_state, std::uint8_t level, const std::string & message);

  std::optional<std::uint8_t> last_reported_level_;
  // "<plugin>.reflex" (all of it) and "<plugin>.check" in `crom trace`.
  std::optional<crom::SpanName> reflex_span_;
  std::optional<crom::SpanName> check_span_;
  // Its own: what one plugin says does not silence another.
  crom::Throttle rarely_ {std::chrono::seconds(1)};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__SAFETYREFLEXBASE_HPP_

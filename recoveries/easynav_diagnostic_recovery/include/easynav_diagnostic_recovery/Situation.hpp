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
/// \brief What the recovery system knows in a cycle, and what its plugins can do about it.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__SITUATION_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__SITUATION_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "crom/crom.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/easynav_interfaces/msg/navigation_state.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav_diagnostic_recovery
{

using DiagnosticStatus = crom::diagnostic_msgs::msg::DiagnosticStatus;
using DiagnosticArray = crom::diagnostic_msgs::msg::DiagnosticArray;

/// @brief Who commands the robot when no mitigation does.
constexpr char kControllerOwner[] = "controller";

/**
 * @class DiagnosticsTable
 * @brief The diagnostics of all of EasyNav: the last status of each name, in the order the
 * names were first heard (what the group "diagnostics" of the NavState was).
 */
class DiagnosticsTable
{
public:
  /// @brief Puts a status in the place of the one with its name; at the end if it is new.
  /// @return Whether it differs from the one there was.
  bool set(const DiagnosticStatus & status)
  {
    const auto found = index_.find(status.name);
    if (found == index_.end()) {
      index_.emplace(status.name, statuses_.size());
      statuses_.push_back(status);
      return true;
    }
    if (statuses_[found->second] == status) {
      return false;
    }
    statuses_[found->second] = status;
    return true;
  }

  /// @brief Every status of a message.
  /// @return Whether any differs from what there was.
  bool merge(const DiagnosticArray & array)
  {
    bool changed = false;
    for (const auto & status : array.status) {
      changed = set(status) || changed;
    }
    return changed;
  }

  /// @brief The status with a name, or nullptr.
  [[nodiscard]] const DiagnosticStatus * find(const std::string & name) const
  {
    const auto found = index_.find(name);
    return found == index_.end() ? nullptr : &statuses_[found->second];
  }

  /// @brief All of them, in the order their names were first heard.
  [[nodiscard]] const std::vector<DiagnosticStatus> & all() const {return statuses_;}

  /// @brief Whether any is an error (ERROR or STALE).
  [[nodiscard]] bool any_error() const
  {
    for (const auto & status : statuses_) {
      if (status.level >= DiagnosticStatus::ERROR) {return true;}
    }
    return false;
  }

  void clear()
  {
    statuses_.clear();
    index_.clear();
  }

private:
  std::vector<DiagnosticStatus> statuses_;
  std::unordered_map<std::string, std::size_t> index_;
};

/// @brief The value of a diagnostic status under a key, as a number.
/// @return Whether there is such a value and it is a number.
inline bool value_of(const DiagnosticStatus & status, const std::string & key, double & value)
{
  for (const auto & kv : status.values) {
    if (kv.key != key) {continue;}
    try {
      std::size_t read = 0;
      const double number = std::stod(kv.value, &read);
      if (read == 0) {return false;}
      value = number;
      return true;
    } catch (const std::exception &) {
      return false;
    }
  }
  return false;
}

struct Situation;

/**
 * @class Actions
 * @brief What a plugin of the recovery system can do, from the loop it runs in.
 *
 * Plugins do not call it: they use the methods of their base class, which do.
 */
class Actions
{
public:
  virtual ~Actions() = default;

  /// @brief Says a diagnostic: on "diagnostics", and in the table of the next cycles.
  virtual void say(const DiagnosticStatus & status) = 0;

  /// @brief Takes over the motion of the robot in this cycle (real-time loop only).
  virtual void command_velocity(const crom::geometry_msgs::msg::TwistStamped & cmd) = 0;

  /// @brief Emergency override in this cycle (real-time loop only).
  virtual void override_velocity(const crom::geometry_msgs::msg::TwistStamped & cmd) = 0;

  /// @brief Tells people what a mitigation does: the log, and "mitigation".
  virtual void report(
    crom::Time now, std::uint8_t level, const std::string & name, const std::string & text) = 0;

  /// @brief Asks for the mission to be aborted.
  virtual void cancel_mission() = 0;

  /// @brief Asks for EasyNav to terminate, because of \p reason.
  virtual void shutdown(const std::string & reason) = 0;
};

/**
 * @struct Situation
 * @brief What the recovery system knows in a cycle: what its plugins read from the NavState,
 * now read from the topics of EasyNav, the same for the whole cycle.
 *
 * There is one for the loop that decides (evaluators, mitigations that do not command the
 * robot) and another for the real-time loop (mitigations that do, safety reflexes).
 */
struct Situation
{
  /// The time of the cycle.
  crom::Time now;

  /// The cycle itself, for what is traced in it (`crom trace`); nullptr outside one.
  crom::Cycle * cycle {nullptr};

  /// The robot pose ("odometry/filtered"); nullptr before the first.
  const crom::nav_msgs::msg::Odometry * robot_pose {nullptr};

  /// The goals of the mission ("goals"); nullptr before the first. See has_goals().
  const crom::nav_msgs::msg::Goals * goals {nullptr};

  /// The plan ("plan"); nullptr until a planner gives one.
  const crom::nav_msgs::msg::Path * path {nullptr};

  /// The state of the navigation ("navigation_state"); nullptr before the first.
  const crom::easynav_interfaces::msg::NavigationState * navigation {nullptr};

  /// What the controller commands ("cmd_vel_controller"), however old; nullptr before the
  /// first.
  const crom::geometry_msgs::msg::TwistStamped * controller_command {nullptr};

  /// The oldest a command of the controller may be to count as what moves the robot now.
  crom::Duration command_max_age;

  /// What a mitigation commanded in this very cycle; nullptr if none did.
  const crom::geometry_msgs::msg::TwistStamped * takeover_command {nullptr};

  /// The diagnostics of all of EasyNav. Never nullptr in a cycle.
  const DiagnosticsTable * diagnostics {nullptr};

  /// Who commands the robot: "controller", or "recovery:<mitigation>".
  std::string control_owner {kControllerOwner};

  /// The points of the sensors, one perception per sensor. Never nullptr in a cycle.
  const easynav::PointPerceptions * perceptions {nullptr};

  /// The transforms, as this loop sees them. Never nullptr in a cycle.
  crom::Tf * tf {nullptr};

  /// What can be done from this loop. Never nullptr in a cycle.
  Actions * actions {nullptr};

  /// @brief Whether there is a mission with goals left.
  [[nodiscard]] bool has_goals() const {return goals != nullptr && !goals->goals.empty();}

  /// @brief Whether the navigation is paused.
  [[nodiscard]] bool paused() const {return navigation != nullptr && navigation->paused;}

  /// @brief The command of the controller, if it is recent enough to be what moves the
  /// robot now; nullptr otherwise.
  [[nodiscard]] const crom::geometry_msgs::msg::TwistStamped * recent_controller_command() const
  {
    if (controller_command == nullptr) {return nullptr;}
    const crom::Time stamp = crom::Time::from_msg(controller_command->header.stamp);
    // A stamp of another time (it started again) is no age to trust.
    if (stamp > now || now - stamp > command_max_age) {return nullptr;}
    return controller_command;
  }
};

/// @brief Runs `work` as a stretch of the cycle with a name of its own, which `crom trace`
/// shows with how long it took (what a traced event of YAETS was). Without a cycle, it
/// just runs.
template<typename Work>
auto traced(Situation & situation, const crom::SpanName & name, Work && work)
{
  if (situation.cycle == nullptr) {
    return work();
  }
  auto span = situation.cycle->span(name);
  return work();
}

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__SITUATION_HPP_

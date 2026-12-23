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
/// \brief What the recovery system reads and writes in the navigation state: its keys, and
/// how its plugins read what the rest of EasyNav leaves there.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYSTATE_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYSTATE_HPP_

#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <string>
#include <vector>

#include "crom/crom.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"
#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/SafetyChannel.hpp"

namespace easynav_diagnostic_recovery
{

using DiagnosticStatus = crom::diagnostic_msgs::msg::DiagnosticStatus;
using DiagnosticArray = crom::diagnostic_msgs::msg::DiagnosticArray;

/// @brief Who commands the robot when no mitigation does (the value of "control_owner").
inline const std::string kControllerOwner {"controller"};

/// @brief The keys of the navigation state the recovery system works with. Made once: a
/// real-time step builds no text.
namespace keys
{
/// Written by the rest of EasyNav.
inline const std::string kRobotPose {"robot_pose"};              ///< nav_msgs Odometry.
inline const std::string kGoals {"goals"};                       ///< nav_msgs Goals.
inline const std::string kPath {"path"};                         ///< nav_msgs Path.
inline const std::string kNavigationPaused {"navigation_paused"};  ///< bool.
inline const std::string kCmdVel {"cmd_vel"};                    ///< TwistStamped.
inline const std::string kSafetyStatus {easynav::kSafetyStatusKey};  ///< SafetyChannelState.
/// The group of the diagnostics of all of EasyNav: its members are "diagnostics.<...>".
inline const std::string kDiagnostics {"diagnostics"};
/// Written by the recovery system (the node "recovery_node").
inline const std::string kControlOwner {"control_owner"};        ///< std::string.
inline const std::string kMissionCancelRequested {"mission_cancel_requested"};    ///< bool.
inline const std::string kSystemShutdownRequested {"system_shutdown_requested"};  ///< bool.
inline const std::string kSystemShutdownReason {"system_shutdown_reason"};  ///< std::string.
inline const std::string kPendingReport {"mitigation.pending_report"};  ///< MitigationReport.
}  // namespace keys

/**
 * @struct MitigationReport
 * @brief What a mitigation last told people ("mitigation.pending_report"), for the recovery
 * manager to publish on "mitigation".
 *
 * The navigation state holds the latest report only, not a queue: `seq`, a counter of the
 * whole process, tells a new report from the one already published. Reports made between two
 * cycles of the manager overwrite each other (all of them are in the log).
 */
struct MitigationReport
{
  std::uint64_t seq {0};
  crom::rcl_interfaces::msg::Log log;
};

/// @brief The time of the cycle in progress: `MethodBase::cycle().now()`. Plugins of the
/// recovery system ask their base (`now()`), which asks this: a test can put another time
/// (`testing::set_time()`), so that what depends on time is tested without waiting.
/// @throws std::logic_error Outside a cycle, with no time put by a test.
[[nodiscard]] crom::Time cycle_now();

namespace testing
{
/// @brief For tests only: the time cycle_now() gives from now on; none, that of the cycle.
void set_time(std::optional<crom::Time> time);
}  // namespace testing

/// @brief The robot pose ("robot_pose"); nullptr before the first.
[[nodiscard]] inline const crom::nav_msgs::msg::Odometry * robot_pose(
  const easynav::NavState & nav_state)
{
  return nav_state.has(keys::kRobotPose) ?
         &nav_state.get<crom::nav_msgs::msg::Odometry>(keys::kRobotPose) : nullptr;
}

/// @brief The goals of the mission ("goals"); nullptr before the first. See has_goals().
[[nodiscard]] inline const crom::nav_msgs::msg::Goals * goals(const easynav::NavState & nav_state)
{
  return nav_state.has(keys::kGoals) ?
         &nav_state.get<crom::nav_msgs::msg::Goals>(keys::kGoals) : nullptr;
}

/// @brief Whether there is a mission with goals left.
[[nodiscard]] inline bool has_goals(const easynav::NavState & nav_state)
{
  const auto * current = goals(nav_state);
  return current != nullptr && !current->goals.empty();
}

/// @brief Whether the navigation is paused ("navigation_paused").
[[nodiscard]] inline bool paused(const easynav::NavState & nav_state)
{
  return nav_state.has(keys::kNavigationPaused) && nav_state.get<bool>(keys::kNavigationPaused);
}

/// @brief What the safety channel imposes ("safety_status"); nullptr if nobody says it.
[[nodiscard]] inline const easynav::SafetyChannelState * safety_channel(
  const easynav::NavState & nav_state)
{
  return nav_state.has(keys::kSafetyStatus) ?
         &nav_state.get<easynav::SafetyChannelState>(keys::kSafetyStatus) : nullptr;
}

/// @brief The path of the planner ("path"); nullptr until a planner gives one.
[[nodiscard]] inline const crom::nav_msgs::msg::Path * path(const easynav::NavState & nav_state)
{
  return nav_state.has(keys::kPath) ?
         &nav_state.get<crom::nav_msgs::msg::Path>(keys::kPath) : nullptr;
}

/// @brief What the controller last commanded ("cmd_vel"), however old; nullptr before the
/// first. What is about to move the robot in a real-time cycle is another thing: see
/// SafetyReflexBase::commanded_velocity().
[[nodiscard]] inline const crom::geometry_msgs::msg::TwistStamped * controller_command(
  const easynav::NavState & nav_state)
{
  return nav_state.has(keys::kCmdVel) ?
         &nav_state.get<crom::geometry_msgs::msg::TwistStamped>(keys::kCmdVel) : nullptr;
}

/// @brief Who commands the robot ("control_owner"): "controller", or "recovery:<mitigation>".
[[nodiscard]] inline const std::string & control_owner(const easynav::NavState & nav_state)
{
  return nav_state.has(keys::kControlOwner) ?
         nav_state.get<std::string>(keys::kControlOwner) : kControllerOwner;
}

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

/// @brief A member of the group "diagnostics" that has a value: its key and its status. Good
/// until the next cycle of the view it was read with.
struct DiagnosticEntry
{
  const std::string * key {nullptr};
  const DiagnosticStatus * status {nullptr};
};

/**
 * @class Diagnostics
 * @brief The diagnostics of all of EasyNav as a cycle sees them, in the order of the group
 * (that in which their keys were first added): `for (const DiagnosticStatus & status : ...)`.
 */
class Diagnostics
{
public:
  class Iterator
  {
public:
    explicit Iterator(const DiagnosticEntry * entry)
    : entry_(entry) {}
    const DiagnosticStatus & operator*() const {return *entry_->status;}
    const DiagnosticStatus * operator->() const {return entry_->status;}
    Iterator & operator++()
    {
      ++entry_;
      return *this;
    }
    bool operator!=(const Iterator & other) const {return entry_ != other.entry_;}
    bool operator==(const Iterator & other) const {return entry_ == other.entry_;}

private:
    const DiagnosticEntry * entry_;
  };

  explicit Diagnostics(const std::vector<DiagnosticEntry> & entries)
  : entries_(&entries) {}

  [[nodiscard]] Iterator begin() const {return Iterator(entries_->data());}
  [[nodiscard]] Iterator end() const {return Iterator(entries_->data() + entries_->size());}
  [[nodiscard]] std::size_t size() const {return entries_->size();}
  [[nodiscard]] bool empty() const {return entries_->empty();}

  /// @brief Each one with its key in the navigation state.
  [[nodiscard]] const std::vector<DiagnosticEntry> & entries() const {return *entries_;}

  /// @brief The first status with a name, or nullptr.
  [[nodiscard]] const DiagnosticStatus * find(const std::string & name) const
  {
    for (const auto & entry : *entries_) {
      if (entry.status->name == name) {return entry.status;}
    }
    return nullptr;
  }

  /// @brief Whether any is an error (ERROR or STALE).
  [[nodiscard]] bool any_error() const
  {
    for (const auto & entry : *entries_) {
      if (entry.status->level >= DiagnosticStatus::ERROR) {return true;}
    }
    return false;
  }

private:
  const std::vector<DiagnosticEntry> * entries_;
};

/**
 * @class DiagnosticsReader
 * @brief What reads the group "diagnostics" of the navigation state in every cycle: kept by
 * who reads, one per loop.
 *
 * Which keys the group has (that takes the lock of the navigation state and makes a list) is
 * looked up again only when a key or a group of the state is new, so a read allocates nothing
 * while the diagnostics are the same: what a real-time step needs.
 */
class DiagnosticsReader
{
public:
  /// @brief The diagnostics as `nav_state` has them in this cycle.
  Diagnostics read(const easynav::NavState & nav_state)
  {
    // Taken before looking: a key added meanwhile is looked up again in the next read.
    const std::uint64_t version = nav_state.keys_version();
    if (!keys_version_ || *keys_version_ != version) {
      keys_ = nav_state.get_group_keys(keys::kDiagnostics);
      keys_version_ = version;
    }
    entries_.clear();
    for (const std::string & key : keys_) {
      if (nav_state.has(key)) {
        entries_.push_back({&key, &nav_state.get<DiagnosticStatus>(key)});
      }
    }
    return Diagnostics(entries_);
  }

private:
  std::vector<std::string> keys_;
  std::optional<std::uint64_t> keys_version_;
  std::vector<DiagnosticEntry> entries_;
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__RECOVERYSTATE_HPP_

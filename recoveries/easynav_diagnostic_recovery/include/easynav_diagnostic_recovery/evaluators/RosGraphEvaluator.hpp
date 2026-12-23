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
/// \file
/// \brief An evaluator: EasyNav is not wired to the rest of the robot.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPHEVALUATOR_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPHEVALUATOR_HPP_

#include <chrono>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"
#include "easynav_diagnostic_recovery/evaluators/RosGraph.hpp"

namespace easynav
{

/**
 * @class RosGraphEvaluator
 * @brief Checks EasyNav's wiring in the graph (hardware_id "ros_graph"): ERROR when
 * - a topic an EasyNav node reads has no writer of the same type (it waits for data that will
 *   never arrive), except the optional ones of "ignored_topics", or
 * - no velocity output (Twist or TwistStamped) has a reader outside EasyNav: nothing drives
 *   the robot. Tools that only watch ("ignored_consumers") do not count.
 *
 * What EasyNav reads and writes is discovered in the first look of each activation:
 * its nodes are known by their names, in the namespace of this evaluator and on this machine.
 *
 * Looking at the graph may wait for other machines, which a step must not do: a step asks CROM
 * for a view of the system and a later one takes it, at most one every kLookPeriod. When a look
 * fails or does not come in kLookTimeout, the one before is not used either: the diagnostic is
 * WARN and says so.
 *
 * WARN instead of ERROR during "startup_grace" seconds after the activation, and until a
 * problem has lasted "error_debounce" seconds. All its times are those of the wall: with a
 * simulator that is down, the time of the domain may be stopped.
 */
class RosGraphEvaluator : public easynav_diagnostic_recovery::RecoveryEvaluatorBase
{
public:
  using WallTime = std::chrono::steady_clock::time_point;

  /// @brief The least time between two looks: each costs milliseconds of a thread of CROM, and
  /// asks every machine of the domain.
  static constexpr std::chrono::milliseconds kLookPeriod {1000};
  /// @brief How long a look is waited for (a silent machine delays it).
  static constexpr std::chrono::seconds kLookTimeout {5};

  RosGraphEvaluator() = default;
  ~RosGraphEvaluator() = default;

  void on_initialize() override;

  /// @brief What EasyNav reads and writes is discovered again.
  void on_activate() override;

  /// @brief Forgets it until the next activation.
  void on_deactivate() override;

protected:
  /// @brief At "freq" by the clock of the wall.
  bool is_time_to_update() override;

  void update(NavState & nav_state) override;

private:
  /// @brief A topic an EasyNav node reads or writes.
  struct Port
  {
    std::string topic;
    std::string node;
    std::string type;
    bool operator<(const Port & other) const
    {
      return std::tie(topic, node, type) < std::tie(other.topic, other.node, other.type);
    }
  };

  /// @brief EasyNav's side of the graph, discovered in each activation.
  struct Topology
  {
    std::set<Port> subscriptions;  ///< Once, even if two plugins of a node read it.
    std::set<Port> velocity_outputs;
    std::vector<std::string> missing_nodes;
  };

  struct Report
  {
    std::vector<Port> unfed_subscriptions;
    std::optional<Port> consumed;
    std::string unseen;  ///< Why the rest of the graph is not seen; empty if it is.
  };

  void look(WallTime now);
  Topology discover(const RosGraph & graph) const;
  Report check(const Topology & topology, const RosGraph & graph) const;
  std::vector<std::string> problems_of(const Topology & topology, const Report & report) const;
  bool is_ignored(const std::string & topic) const;
  bool is_ignored_consumer(const std::string & node) const;
  std::string describe_unfed(const std::vector<Port> & unfed) const;
  std::string ignored_topics_entry(const std::string & topic) const;

  /// @brief Topics that may have no writer: a full name, or the end of one.
  std::vector<std::string> ignored_topics_ {
    "goal_pose", "initialpose", "incoming_map", "incoming_occ_map", "incoming_pc2_map"};
  /// @brief Nodes that read a velocity output without moving the robot; "*" ends a prefix.
  std::vector<std::string> ignored_consumers_ {"easynav_tui_*", "_ros2cli*"};
  double startup_grace_ {15.0};
  double error_debounce_ {2.0};

  std::string namespace_;               ///< With its last "/".
  std::set<std::string> easynav_nodes_;
  std::optional<crom::Manager> manager_;

  std::optional<WallTime> next_update_;
  std::optional<crom::AskedRequest> request_;  ///< The look in flight.
  std::optional<WallTime> asked_at_;    ///< When the last look was asked.
  std::string failure_;                 ///< Why there is no look; empty while the first comes.
  std::optional<Report> report_;        ///< What the last look says of EasyNav.

  bool active_ {false};
  WallTime activated_at_ {};
  std::optional<WallTime> problem_since_;
  std::optional<Topology> topology_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPHEVALUATOR_HPP_

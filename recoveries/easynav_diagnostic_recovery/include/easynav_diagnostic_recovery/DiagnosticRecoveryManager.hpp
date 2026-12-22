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
/// \brief The recovery system of EasyNav: evaluators, mitigations and safety reflexes.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__DIAGNOSTICRECOVERYMANAGER_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__DIAGNOSTICRECOVERYMANAGER_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "pluginlib/class_loader.hpp"

#include "crom/crom.hpp"
#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"

#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"
#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"
#include "easynav_diagnostic_recovery/RecoveryState.hpp"
#include "easynav_diagnostic_recovery/SafetyReflexBase.hpp"

namespace easynav_diagnostic_recovery
{

/// @brief Where mitigations tell people what they do (rcl_interfaces/msg/Log).
constexpr char kMitigationTopic[] = "mitigation";

namespace keys
{
/// Which recovery manager works on the navigation state (std::uint64_t): a new one finds
/// what the one before left.
inline const std::string kManagerInstance {"recovery.diagnostic_manager.instance"};
/// What the manager works on (ActiveMitigation): from the loop that decides.
inline const std::string kActiveMitigation {"recovery.diagnostic_manager.mitigation"};
/// How the mitigation that commanded the robot ended (MitigationEnd): from the real-time
/// loop.
inline const std::string kMitigationEnded {"recovery.diagnostic_manager.ended"};
}  // namespace keys

/**
 * @struct ActiveMitigation
 * @brief The mitigation at work, as the loop that decides says it in the navigation state:
 * what people see, and the order the real-time loop starts one that commands the robot by.
 */
struct ActiveMitigation
{
  std::uint64_t instance {0};  ///< The manager that says it.
  std::uint64_t episode {0};   ///< Counts the mitigations it selected: two runs are told apart.
  std::string mitigation;      ///< Its plugin name; empty: none at work.
  std::string diagnostic;      ///< The name of the diagnostic it handles.
  bool requires_control {false};  ///< Whether the real-time loop runs it.
};

/// @brief How a mitigation run by the real-time loop ended.
struct MitigationEnd
{
  std::uint64_t instance {0};
  std::uint64_t episode {0};
  bool failed {false};
};

/// @brief What an ActiveMitigation says, for people.
std::string to_text(const ActiveMitigation & active);

/**
 * @class DiagnosticRecoveryManager
 * @brief The recovery system by default: it detects problems as diagnostics and handles
 * each with the mitigations that apply, one at a time.
 *
 * Three kinds of plugins, named in "recovery_manager.safety_reflex_types",
 * ".evaluator_types" and ".mitigation_types" (each "<type>.plugin"; mitigations also
 * "<type>.priority", the lower the sooner, 100 by default):
 *
 * - Evaluators write a diagnostic in every update ("diagnostics.<plugin>"). With those of
 *   the rest of EasyNav (the group "diagnostics" of the navigation state) they are what the
 *   manager decides on.
 * - Mitigations: for the first diagnostic that is not OK, in the order of the group, the
 *   first mitigation by priority that can_handle() it and has not failed on it is started.
 *   At most one works at a time and nothing preempts it. One that fails is not tried again
 *   on that diagnostic until it is OK again.
 * - Safety reflexes run in every real-time cycle, whoever commands the robot.
 *
 * Two loops, each with its view of the navigation state, and no lock between them: what one
 * tells the other is a key of the state, read without waiting. The loop that is not
 * real-time evaluates and decides; a mitigation that commands the robot is run by the
 * real-time one, which finds which in "recovery.diagnostic_manager.mitigation" and says how
 * it ended in "recovery.diagnostic_manager.ended". Each is the latest value, told apart by
 * its episode: one mitigation works at a time, so none is waiting when the next is written.
 *
 * What mitigations ask through the navigation state becomes an action on the system:
 * "mission_cancel_requested" aborts the mission, "system_shutdown_requested" terminates
 * EasyNav. While a mitigation works, or any diagnostic is an error, the progress of the
 * mission is held. Who commands the robot is in "control_owner". The diagnostics of its
 * plugins are also said on "diagnostics", and what mitigations tell people on "mitigation",
 * with a last message of level DEBUG when the diagnostic is OK again.
 */
class DiagnosticRecoveryManager : public easynav::RecoveryManagerBase
{
public:
  DiagnosticRecoveryManager();
  ~DiagnosticRecoveryManager() override;

  void on_initialize() override;
  void on_activate() override;
  void on_deactivate() override;

  [[nodiscard]] std::size_t get_num_safety_reflexes() const {return safety_reflexes_.size();}
  [[nodiscard]] std::size_t get_num_evaluators() const {return evaluators_.size();}
  [[nodiscard]] std::size_t get_num_mitigations() const {return mitigations_.size();}

  /// @brief The mitigation at work, as the loop that decides knows it ("" for none). Not
  /// while that loop runs.
  [[nodiscard]] std::string get_active_mitigation_name() const {return active_.mitigation;}

  /// @brief What it works on, as it says it in the navigation state. Not while the loop that
  /// decides runs.
  [[nodiscard]] const ActiveMitigation & get_active() const {return active_;}

  /// @brief Whether it holds the progress of the mission. Not while the loop that decides
  /// runs.
  [[nodiscard]] bool is_mission_held() const {return mission_held_;}

protected:
  void update(easynav::NavState & nav_state) override;
  bool update_rt(easynav::NavState & nav_state) override;

private:
  using Log = crom::rcl_interfaces::msg::Log;

  void load_reflexes();
  void load_evaluators();
  void load_mitigations();

  // The loop that decides.
  void reset_shared_state_on_first_cycle(easynav::NavState & nav_state);
  void hear_the_real_time_loop(easynav::NavState & nav_state);
  void end_active_mitigation(bool failed, easynav::NavState & nav_state);
  void try_select_mitigation(easynav::NavState & nav_state);
  void handle_system_requests(easynav::NavState & nav_state);
  void update_mission_hold(easynav::NavState & nav_state);
  void publish_diagnostics(easynav::NavState & nav_state);
  void publish_mitigation_log();
  void publish_mitigation_resolved(const std::string & name);

  std::unique_ptr<pluginlib::ClassLoader<SafetyReflexBase>> safety_reflex_loader_;
  std::unique_ptr<pluginlib::ClassLoader<RecoveryEvaluatorBase>> evaluator_loader_;
  std::unique_ptr<pluginlib::ClassLoader<RecoveryMitigationBase>> mitigation_loader_;

  std::vector<std::shared_ptr<SafetyReflexBase>> safety_reflexes_;
  std::vector<std::shared_ptr<RecoveryEvaluatorBase>> evaluators_;
  // By priority.
  std::vector<std::shared_ptr<RecoveryMitigationBase>> mitigations_;

  // Which manager this is, of those of the process.
  const std::uint64_t instance_id_ {next_instance_id_++};
  static inline std::atomic<std::uint64_t> next_instance_id_ {1};

  // ---- Only the loop that decides.
  bool first_cycle_ {true};
  DiagnosticsReader diagnostics_;
  // The keys of the diagnostics of its own plugins: what it says on "diagnostics".
  std::vector<std::string> own_diagnostics_;
  std::optional<easynav::Diagnostics> said_;
  std::optional<crom::Out<Log>> mitigation_out_;
  // What the mitigations tell, from either loop, to the loop that publishes it: a mailbox,
  // so that a start and the first cycle after it are both told.
  std::optional<crom::Mailbox<Log>> reports_;
  std::shared_ptr<crom::MailboxSender<Log>> report_sender_;
  std::optional<crom::MailboxReceiver<Log>> report_receiver_;
  ActiveMitigation active_;
  std::shared_ptr<RecoveryMitigationBase> active_mitigation_;
  // The key of the diagnostic the active mitigation was selected for.
  std::string active_diagnostic_key_;
  // By key of diagnostic: a mitigation that fails on one is not tried on it again until it
  // is OK.
  std::unordered_map<std::string, std::unordered_set<std::string>> excluded_mitigations_;
  std::unordered_set<std::string> keys_with_mitigation_history_;
  bool shutdown_requested_ {false};
  bool mission_held_ {false};
  bool first_hold_update_ {true};

  // ---- Only the real-time loop.
  std::shared_ptr<RecoveryMitigationBase> running_mitigation_;
  std::uint64_t running_episode_ {0};
  std::uint64_t seen_episode_ {0};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__DIAGNOSTICRECOVERYMANAGER_HPP_

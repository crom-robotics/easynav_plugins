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

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "pluginlib/class_loader.hpp"

#include "crom/crom.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/easynav_interfaces/msg/recovery_notice.hpp"
#include "crom/easynav_interfaces/msg/recovery_status.hpp"
#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/TextView.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"

#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"
#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"
#include "easynav_diagnostic_recovery/SafetyReflexBase.hpp"
#include "easynav_diagnostic_recovery/Situation.hpp"

namespace easynav_diagnostic_recovery
{

/// @brief Where the recovery system says what it is doing (a RecoveryStatus).
constexpr char kRecoveryStatusTopic[] = "recovery_status";
/// @brief Where mitigations tell people what they do (rcl_interfaces/msg/Log).
constexpr char kMitigationTopic[] = "mitigation";

/// @brief What a RecoveryStatus says, for people.
std::string to_text(const crom::easynav_interfaces::msg::RecoveryStatus & status);

/**
 * @class DiagnosticRecoveryManager
 * @brief The recovery system by default: it detects problems as diagnostics and handles
 * each with the mitigations that apply, one at a time.
 *
 * Three kinds of plugins, named in "recovery_manager.safety_reflex_types",
 * ".evaluator_types" and ".mitigation_types" (each "<type>.plugin"; mitigations also
 * "<type>.priority", the lower the sooner, 100 by default):
 *
 * - Evaluators say a diagnostic in every update. With those of the rest of EasyNav (all on
 *   "diagnostics") they are what the manager decides on.
 * - Mitigations: for the first diagnostic that is not OK, in the order their names were
 *   first heard, the first mitigation by priority that can_handle() it and has not failed
 *   on it is started. At most one works at a time and nothing preempts it. One that fails
 *   is not tried again on that diagnostic until it is OK again.
 * - Safety reflexes run in every real-time cycle, whoever commands the robot.
 *
 * Two loops and no lock between them. The loop that is not real-time evaluates and
 * decides; a mitigation that commands the robot is run by the real-time one, which is
 * told which (a crom::Shared) and tells how it ended (a crom::Mailbox). The real-time loop
 * never waits.
 *
 * While a mitigation works, or any diagnostic is an error, the progress of the mission is
 * held. What it is doing is on "recovery_status"; what mitigations tell people, on
 * "mitigation", with a last message of level DEBUG when the diagnostic is OK again.
 *
 * Other parameters: "recovery_manager.perception_topics" (the topics with the points of the
 * sensors; ["perceptions/points"]) and ".command_max_age" (s, 0.5: the oldest a command of
 * the controller may be for a reflex to take it as what moves the robot).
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
  [[nodiscard]] std::string get_active_mitigation_name() const {return status_.active_mitigation;}

  /// @brief What it says on "recovery_status". Not while the loop that decides runs.
  [[nodiscard]] const crom::easynav_interfaces::msg::RecoveryStatus & get_status() const
  {
    return status_;
  }

protected:
  void update(crom::Cycle & cycle) override;
  bool update_rt(crom::Cycle & cycle) override;

private:
  using Notice = crom::easynav_interfaces::msg::RecoveryNotice;
  using Status = crom::easynav_interfaces::msg::RecoveryStatus;
  using Log = crom::rcl_interfaces::msg::Log;

  // What a loop reads of EasyNav: its own inputs, each read once per cycle.
  struct Inputs
  {
    Inputs(crom::Component & component, const std::vector<std::string> & perception_topics);
    void read(Situation & situation);

    crom::In<crom::nav_msgs::msg::Odometry> robot_pose;
    crom::In<crom::nav_msgs::msg::Goals> goals;
    crom::In<crom::nav_msgs::msg::Path> path;
    crom::In<crom::easynav_interfaces::msg::NavigationState> navigation;
    crom::In<crom::geometry_msgs::msg::TwistStamped> controller_command;
    std::vector<easynav::PointPerceptionsReader> perception_readers;
    easynav::PointPerceptions perceptions;
  };

  class Deciding;
  class RealTime;
  friend class Deciding;
  friend class RealTime;

  void load_reflexes();
  void load_evaluators();
  void load_mitigations();

  // The loop that decides.
  void hear_the_real_time_loop();
  void end_active_mitigation(bool failed, Situation & situation);
  void try_select_mitigation(Situation & situation);
  void handle_system_requests();
  void update_mission_hold();
  void tell(crom::Time now);
  void publish_mitigation_resolved(crom::Time now, const std::string & name);
  void log(std::uint8_t level, const std::string & text);

  // The real-time loop.
  void send_pending_end();

  std::unique_ptr<pluginlib::ClassLoader<SafetyReflexBase>> safety_reflex_loader_;
  std::unique_ptr<pluginlib::ClassLoader<RecoveryEvaluatorBase>> evaluator_loader_;
  std::unique_ptr<pluginlib::ClassLoader<RecoveryMitigationBase>> mitigation_loader_;

  std::vector<std::shared_ptr<SafetyReflexBase>> safety_reflexes_;
  std::vector<std::shared_ptr<RecoveryEvaluatorBase>> evaluators_;
  // By priority.
  std::vector<std::shared_ptr<RecoveryMitigationBase>> mitigations_;

  crom::Duration command_max_age_;

  // ---- Between the loops, without locks.
  // Which mitigation works, and who commands: from the loop that decides.
  std::optional<crom::Shared<Status>> order_;
  // The diagnostics of all of EasyNav: from the loop that decides.
  std::optional<crom::Shared<DiagnosticArray>> table_for_rt_;
  // How a mitigation ended, and what only the other loop can do: from the real-time one.
  std::optional<crom::Mailbox<Notice>> notices_;
  // What mitigations and reflexes say in real time, written by the other loop.
  std::optional<crom::Mailbox<Log>> reports_;
  std::optional<crom::Mailbox<DiagnosticStatus>> said_in_rt_;

  // ---- Only the loop that decides.
  std::unique_ptr<Deciding> deciding_;
  std::optional<Inputs> inputs_;
  std::optional<crom::In<DiagnosticArray>> diagnostics_in_;
  std::optional<easynav::Diagnostics> said_;
  DiagnosticsTable table_;
  bool table_changed_ {false};
  std::optional<crom::SharedWriter<Status>> order_writer_;
  std::optional<crom::SharedWriter<DiagnosticArray>> table_writer_;
  std::optional<crom::MailboxReceiver<Notice>> notice_receiver_;
  std::optional<crom::MailboxReceiver<Log>> report_receiver_;
  std::optional<crom::MailboxReceiver<DiagnosticStatus>> said_receiver_;
  std::optional<crom::Out<Status>> status_out_;
  std::optional<easynav::TextView> status_view_;
  std::optional<crom::Out<Log>> mitigation_out_;
  Status status_;
  std::optional<Status> told_;
  std::shared_ptr<RecoveryMitigationBase> active_mitigation_;
  // A mitigation that fails on a diagnostic is not tried on it again until it is OK.
  std::unordered_map<std::string, std::unordered_set<std::string>> excluded_mitigations_;
  std::unordered_set<std::string> names_with_mitigation_history_;
  bool cancel_requested_ {false};
  std::optional<std::string> shutdown_reason_;
  bool shutdown_requested_ {false};
  bool first_hold_update_ {true};
  crom::Throttle rarely_ {std::chrono::seconds(1)};

  // ---- Only the real-time loop.
  std::unique_ptr<RealTime> real_time_;
  std::optional<Inputs> rt_inputs_;
  std::optional<crom::SharedReader<Status>> order_reader_;
  std::optional<crom::SharedReader<DiagnosticArray>> table_reader_;
  DiagnosticsTable rt_table_;
  std::uint64_t rt_table_seq_ {0};
  std::optional<crom::MailboxSender<Notice>> notice_sender_;
  std::optional<crom::MailboxSender<Log>> report_sender_;
  std::optional<crom::MailboxSender<DiagnosticStatus>> said_sender_;
  std::shared_ptr<RecoveryMitigationBase> running_mitigation_;
  std::uint64_t running_episode_ {0};
  std::uint64_t seen_episode_ {0};
  std::optional<Notice> pending_end_;
  std::optional<crom::geometry_msgs::msg::TwistStamped> takeover_command_;
  crom::Throttle rt_rarely_ {std::chrono::seconds(1)};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__DIAGNOSTICRECOVERYMANAGER_HPP_

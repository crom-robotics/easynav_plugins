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
/// \brief What the tests of the recovery system share, here and in the packages with plugins
/// for it: who records what plugins do, and a manager with the rest of EasyNav played by
/// the test. For tests only: it needs gtest.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__TESTING__RECOVERYTESTING_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__TESTING__RECOVERYTESTING_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "pcl/point_types.h"

#include "crom/crom.hpp"
#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_diagnostic_recovery/DiagnosticRecoveryManager.hpp"
#include "easynav_diagnostic_recovery/Situation.hpp"

namespace recovery_testing
{

using easynav::testing::Parameters;
using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::DiagnosticArray;
using easynav_diagnostic_recovery::Situation;
using Log = crom::rcl_interfaces::msg::Log;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;
using RecoveryStatusMsg = crom::easynav_interfaces::msg::RecoveryStatus;

inline crom::Time at(double seconds)
{
  return crom::Time() + crom::Duration::from_seconds(seconds);
}

inline DiagnosticStatus status_of(
  const std::string & name, std::uint8_t level, const std::string & hardware_id = "",
  const std::string & message = "")
{
  DiagnosticStatus status;
  status.name = name;
  status.level = level;
  status.hardware_id = hardware_id;
  status.message = message;
  return status;
}

/// What the system was asked to do.
class RecordingSystemActions : public easynav::SystemActions
{
public:
  void abort_mission(const std::string & reason) override {aborted.push_back(reason);}
  void request_shutdown(const std::string & reason) override {shutdowns.push_back(reason);}
  void hold_mission_progress(bool hold) override {holds.push_back(hold);}

  std::vector<std::string> aborted;
  std::vector<std::string> shutdowns;
  std::vector<bool> holds;
};

/// What a plugin did, for the tests of one plugin alone.
class RecordingActions : public easynav_diagnostic_recovery::Actions
{
public:
  struct Report
  {
    crom::Time stamp;
    std::uint8_t level;
    std::string name;
    std::string text;
  };

  void say(const DiagnosticStatus & status) override {said.push_back(status);}
  void command_velocity(const TwistStamped & cmd) override {commands.push_back(cmd);}
  void override_velocity(const TwistStamped & cmd) override {overrides.push_back(cmd);}
  void report(
    crom::Time now, std::uint8_t level, const std::string & name,
    const std::string & text) override
  {
    reports.push_back({now, level, name, text});
  }
  void cancel_mission() override {++cancels;}
  void shutdown(const std::string & reason) override {shutdowns.push_back(reason);}

  std::vector<DiagnosticStatus> said;
  std::vector<TwistStamped> commands;
  std::vector<TwistStamped> overrides;
  std::vector<Report> reports;
  int cancels {0};
  std::vector<std::string> shutdowns;
};

/// A situation a test fills in, with its own tables and who records what is done.
struct TestSituation
{
  TestSituation()
  {
    situation.diagnostics = &diagnostics;
    situation.perceptions = &perceptions;
    situation.actions = &actions;
    situation.command_max_age = crom::Duration::from_seconds(0.5);
  }

  /// With the transforms of a component, which a plugin that fuses points needs.
  explicit TestSituation(crom::Component & component)
  : TestSituation()
  {
    tf.emplace(component.tf());
    situation.tf = &*tf;
  }

  Situation & at(double seconds)
  {
    situation.now = recovery_testing::at(seconds);
    return situation;
  }

  /// One more sensor with these points (x, y, z) in `frame`, stamped now.
  std::shared_ptr<easynav::PointPerception> add_points(
    const std::string & frame, const std::vector<std::array<float, 3>> & points,
    bool valid = true)
  {
    auto perception = std::make_shared<easynav::PointPerception>();
    perception->frame_id = frame;
    perception->stamp = situation.now;
    perception->valid = valid;
    for (const auto & p : points) {
      perception->data.push_back(pcl::PointXYZ(p[0], p[1], p[2]));
    }
    perceptions.push_back(perception);
    return perception;
  }

  /// The robot pose: where it is, which way it looks and how it moves.
  void set_pose(double x, double y, double yaw = 0.0, double vx = 0.0, double wz = 0.0)
  {
    robot_pose.header.stamp = easynav::to_stamp(situation.now);
    robot_pose.pose.pose.position.x = x;
    robot_pose.pose.pose.position.y = y;
    robot_pose.pose.pose.orientation.z = std::sin(yaw / 2.0);
    robot_pose.pose.pose.orientation.w = std::cos(yaw / 2.0);
    robot_pose.twist.twist.linear.x = vx;
    robot_pose.twist.twist.angular.z = wz;
    situation.robot_pose = &robot_pose;
  }

  /// A mission with this many goals left.
  void set_goals(std::size_t count)
  {
    goals.goals.assign(count, crom::geometry_msgs::msg::PoseStamped());
    situation.goals = &goals;
  }

  /// What the controller commands, stamped now.
  void set_controller_command(double vx, double vy = 0.0, double wz = 0.0)
  {
    controller_command.header.stamp = easynav::to_stamp(situation.now);
    controller_command.twist.linear.x = vx;
    controller_command.twist.linear.y = vy;
    controller_command.twist.angular.z = wz;
    situation.controller_command = &controller_command;
  }

  /// The last diagnostic said under a name, if any.
  std::optional<DiagnosticStatus> last_said(const std::string & name) const
  {
    for (auto it = actions.said.rbegin(); it != actions.said.rend(); ++it) {
      if (it->name == name) {return *it;}
    }
    return std::nullopt;
  }

  Situation situation;
  easynav_diagnostic_recovery::DiagnosticsTable diagnostics;
  easynav::PointPerceptions perceptions;
  RecordingActions actions;
  std::optional<crom::Tf> tf;
  crom::nav_msgs::msg::Odometry robot_pose;
  crom::nav_msgs::msg::Goals goals;
  crom::nav_msgs::msg::Path path;
  crom::easynav_interfaces::msg::NavigationState navigation;
  TwistStamped controller_command;
};

/**
 * A recovery manager in its component, with the rest of EasyNav played by the test: what it
 * reads is written from `easynav_`, and what it writes is read there. Its two loops are run
 * by hand, a cycle at a time: decide() the one that is not real-time, rt() the other.
 */
class ManagerTest : public ::testing::Test
{
protected:
  void TearDown() override
  {
    manager_.reset();
    easynav::set_tf_info(easynav::TFInfo());
  }

  /// Makes the manager with these parameters of "recovery_node".
  void start(const Parameters & parameters = Parameters())
  {
    node_ = std::make_unique<crom::Component>("recovery_node", "/", parameters.arguments());
    manager_ = std::make_shared<easynav_diagnostic_recovery::DiagnosticRecoveryManager>();
    manager_->set_system_actions(system_);
    manager_->initialize(*node_, "recovery_manager");
    manager_->on_activate();
  }

  /// Cycles of the loop that decides.
  void decide(std::uint64_t cycles = 1)
  {
    easynav::testing::in_cycles(
      *node_, [this](crom::Cycle & cycle) {manager_->internal_update(cycle);}, cycles);
  }

  /// Cycles of the real-time loop; whether it commanded the robot in the last one.
  bool rt(std::uint64_t cycles = 1)
  {
    bool commanded = false;
    easynav::testing::in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {commanded = manager_->internal_update_rt(cycle);},
      cycles);
    return commanded;
  }

  /// A diagnostic of another part of EasyNav.
  void say(
    const std::string & name, std::uint8_t level, const std::string & hardware_id = "",
    const std::string & message = "")
  {
    others_.report(status_of(name, level, hardware_id, message));
    others_.publish(easynav_.now());
  }

  /// What the manager says it is doing; the default one before it said anything.
  RecoveryStatusMsg status()
  {
    const auto * seen = status_in_.get();
    return seen ? *seen : RecoveryStatusMsg();
  }

  /// Every report on "mitigation" since the last call, in order.
  std::vector<Log> reports()
  {
    std::vector<Log> taken;
    mitigation_in_.drain(
      [&](const Log & entry, const crom::SampleInfo &) {taken.push_back(entry);});
    return taken;
  }

  /// The texts of reports().
  std::vector<std::string> report_texts()
  {
    std::vector<std::string> texts;
    for (const auto & entry : reports()) {
      texts.push_back(entry.msg);
    }
    return texts;
  }

  /// The diagnostics the manager says, by name.
  std::optional<DiagnosticStatus> said(const std::string & name)
  {
    diagnostics_in_.drain(
      [&](const DiagnosticArray & array, const crom::SampleInfo &) {
        for (const auto & status : array.status) {
          heard_.set(status);
        }
      });
    const auto * found = heard_.find(name);
    return found ? std::optional<DiagnosticStatus>(*found) : std::nullopt;
  }

  /// A new takeover command, if one came since the last call.
  std::optional<TwistStamped> takeover()
  {
    if (!takeover_in_.updated()) {return std::nullopt;}
    const auto * seen = takeover_in_.get();
    return seen ? std::optional<TwistStamped>(*seen) : std::nullopt;
  }

  /// A new override command, if one came since the last call.
  std::optional<TwistStamped> override_command()
  {
    if (!override_in_.updated()) {return std::nullopt;}
    const auto * seen = override_in_.get();
    return seen ? std::optional<TwistStamped>(*seen) : std::nullopt;
  }

  easynav::testing::Domain domain_;
  std::shared_ptr<RecordingSystemActions> system_ {std::make_shared<RecordingSystemActions>()};
  crom::Component easynav_ {"easynav", "/", Parameters().arguments()};
  easynav::Diagnostics others_ {easynav_};
  crom::In<RecoveryStatusMsg> status_in_ {easynav_.connect_in<RecoveryStatusMsg>(
      easynav_diagnostic_recovery::kRecoveryStatusTopic)};
  crom::In<Log> mitigation_in_ {easynav_.connect_in<Log>(
      easynav_diagnostic_recovery::kMitigationTopic)};
  crom::In<DiagnosticArray> diagnostics_in_ {easynav_.connect_in<DiagnosticArray>(
      easynav::kDiagnosticsTopic)};
  crom::In<TwistStamped> takeover_in_ {easynav_.connect_in<TwistStamped>(
      easynav::kTakeoverVelocityTopic)};
  crom::In<TwistStamped> override_in_ {easynav_.connect_in<TwistStamped>(
      easynav::kOverrideVelocityTopic)};
  easynav_diagnostic_recovery::DiagnosticsTable heard_;
  std::unique_ptr<crom::Component> node_;
  std::shared_ptr<easynav_diagnostic_recovery::DiagnosticRecoveryManager> manager_;
};

}  // namespace recovery_testing

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__TESTING__RECOVERYTESTING_HPP_

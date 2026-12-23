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
/// for it: a navigation state with the rest of EasyNav played by the test, which also
/// records what plugins do, and a whole manager on it. For tests only: it needs gtest.
///
/// How what a test did with the `TestSituation` of before is done with a `TestState`
/// (`test_`), a hook being run with
/// `test_.at(t).run(node_, [&](NavState & s) {return plugin.internal_...(s);})`
/// (`run_rt` for a hook of the real-time loop: reflexes, mitigations that require control):
///
/// - `test_.at(t)` as the argument of a hook, `situation.now = at(t)`: `test_.at(t)`.
/// - `set_pose(...)`, `set_goals(n)`, `set_controller_command(vx)` ("cmd_vel"),
///   `add_points(frame, points, valid)`: the same.
/// - `navigation.paused = true`: `set_paused(true)`.
/// - `situation.path = &path`: `set_path(n)` (n poses; 0: an empty path).
/// - `situation.controller_command = &cmd` for a reflex: `propose_controller_command(vx)`.
/// - `situation.takeover_command = &cmd`: `propose_takeover(cmd)`.
/// - `situation.control_owner = "..."`: `set_control_owner("...")`.
/// - `diagnostics.set(status)`: `say(status)`.
/// - `perceptions.clear()`: `clear_points()`.
/// - `TestSituation test_ {node_}` (for the transforms): nothing, plugins use their `tf()`.
/// - `actions.said`, `last_said(name)`: `said`, `last_said(name)`.
/// - `actions.commands`, `actions.overrides`: `commands`, `overrides`.
/// - `actions.reports[i].text`: `reports[i].msg` (a Log: `.stamp`, `.level`, `.name`). Only
///   the last report of each run() is there: the navigation state keeps the latest.
/// - `actions.cancels`, `actions.shutdowns`: `cancels`, `shutdowns`.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__TESTING__RECOVERYTESTING_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__TESTING__RECOVERYTESTING_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "pcl/point_types.h"

#include "crom/crom.hpp"
#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "easynav_diagnostic_recovery/DiagnosticRecoveryManager.hpp"
#include "easynav_diagnostic_recovery/RecoveryState.hpp"

namespace recovery_testing
{

using easynav::NavState;
using easynav::testing::Parameters;
using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::DiagnosticArray;
using easynav_diagnostic_recovery::MitigationReport;
namespace keys = easynav_diagnostic_recovery::keys;
using Log = crom::rcl_interfaces::msg::Log;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;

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

/**
 * A navigation state for a test of the recovery system: the test plays the rest of EasyNav
 * on it (each key written as the node that writes it), runs the hooks of the plugin under
 * test with the views of "recovery_node", and finds here what the plugin did. Made after
 * the easynav::testing::Domain of the test.
 */
class TestState
{
public:
  TestState()
  {
    recovery_.use(state_);
  }

  ~TestState() {easynav_diagnostic_recovery::testing::set_time(std::nullopt);}

  TestState(const TestState &) = delete;
  TestState & operator=(const TestState &) = delete;

  // ---- Time

  /// The time of the hooks run from now on, and of what the test writes: chosen, so that
  /// nothing waits. Without it, the time of the cycles.
  TestState & at(double seconds)
  {
    time_ = recovery_testing::at(seconds);
    easynav_diagnostic_recovery::testing::set_time(time_);
    return *this;
  }

  /// Back to the time of the cycles.
  void use_cycle_time()
  {
    time_.reset();
    easynav_diagnostic_recovery::testing::set_time(std::nullopt);
  }

  [[nodiscard]] crom::Time now() const {return time_ ? *time_ : crom::now();}

  // ---- The plugin under test

  /// The views of "recovery_node": what RecoveryManagerNode gives its manager.
  [[nodiscard]] easynav::NodeNavState & recovery() {return recovery_;}

  /// Any view of the state: for whoever needs to make views of its own.
  [[nodiscard]] const NavState & state() const {return state_;}

  /// Runs `hook(NavState &)` in a cycle of `node` that is not real-time, as the recovery
  /// manager would: with the view of that loop, at the start of a cycle of it. What the
  /// plugin did is recorded afterwards (collect()). Gives what the hook returns.
  template<typename Hook>
  auto run(crom::Component & node, Hook && hook)
  {
    return run_in(node, false, std::forward<Hook>(hook));
  }

  /// The same in a real-time cycle of `node`, with the view of the real-time loop.
  template<typename Hook>
  auto run_rt(crom::Component & node, Hook && hook)
  {
    return run_in(node, true, std::forward<Hook>(hook));
  }

  // ---- What the rest of EasyNav leaves

  /// The robot pose ("robot_pose", as the localizer): where it is, which way it looks and
  /// how it moves. Stamped now().
  void set_pose(double x, double y, double yaw = 0.0, double vx = 0.0, double wz = 0.0)
  {
    crom::nav_msgs::msg::Odometry pose;
    pose.header.stamp = easynav::to_stamp(now());
    pose.pose.pose.position.x = x;
    pose.pose.pose.position.y = y;
    pose.pose.pose.orientation.z = std::sin(yaw / 2.0);
    pose.pose.pose.orientation.w = std::cos(yaw / 2.0);
    pose.twist.twist.linear.x = vx;
    pose.twist.twist.angular.z = wz;
    localizer_.set(keys::kRobotPose, pose);
  }

  /// A mission with this many goals left ("goals", as the goal manager).
  void set_goals(std::size_t count)
  {
    crom::nav_msgs::msg::Goals goals;
    goals.goals.assign(count, crom::geometry_msgs::msg::PoseStamped());
    system_.set(keys::kGoals, goals);
  }

  /// Whether the navigation is paused ("navigation_paused", as the goal manager).
  void set_paused(bool paused) {system_.set(keys::kNavigationPaused, paused);}

  /// What the safety channel imposes ("safety_status", as the system): a protective stop or
  /// not, by losing its status or not.
  void set_protective_stop(bool stop, bool lost = false)
  {
    easynav::SafetyChannelState state;
    state.protective_stop = stop;
    state.status_lost = lost;
    set_safety_channel(state);
  }

  void set_safety_channel(const easynav::SafetyChannelState & state)
  {
    system_.set(keys::kSafetyStatus, state);
  }

  /// A path of this many poses ("path", as the planner): 0, an empty one.
  void set_path(std::size_t poses)
  {
    crom::nav_msgs::msg::Path path;
    path.header.stamp = easynav::to_stamp(now());
    path.poses.assign(poses, crom::geometry_msgs::msg::PoseStamped());
    planner_.set(keys::kPath, path);
  }

  /// What the controller commands ("cmd_vel", as the controller), stamped now().
  void set_controller_command(double vx, double vy = 0.0, double wz = 0.0)
  {
    controller_.set(keys::kCmdVel, twist(vx, vy, wz));
  }

  /// What the controller proposes in this real-time cycle ("cmd_vel.proposal.controller"):
  /// what a safety reflex sees as about to go out, until collect() takes it.
  void propose_controller_command(double vx, double vy = 0.0, double wz = 0.0)
  {
    easynav::velocity_command::propose(
      controller_, easynav::VelocitySource::CONTROLLER, twist(vx, vy, wz));
  }

  /// What a mitigation proposes in this real-time cycle ("cmd_vel.proposal.takeover").
  void propose_takeover(const TwistStamped & cmd)
  {
    easynav::velocity_command::propose(recovery_.rt(), easynav::VelocitySource::TAKEOVER, cmd);
  }

  /// Who commands the robot ("control_owner", as the recovery manager).
  void set_control_owner(const std::string & owner)
  {
    recovery_.main().set(keys::kControlOwner, owner);
  }

  /// A command stamped now().
  [[nodiscard]] TwistStamped twist(double vx, double vy = 0.0, double wz = 0.0) const
  {
    TwistStamped cmd;
    cmd.header.stamp = easynav::to_stamp(now());
    cmd.twist.linear.x = vx;
    cmd.twist.linear.y = vy;
    cmd.twist.angular.z = wz;
    return cmd;
  }

  /// One more sensor with these points (x, y, z) in `frame`, stamped now(): "sensor_<n>",
  /// as the sensors node.
  void add_points(
    const std::string & frame, const std::vector<std::array<float, 3>> & points,
    bool valid = true)
  {
    set_points("sensor_" + std::to_string(sensors_used_++), frame, points, valid);
  }

  /// The points of the sensor `sensor` from now on.
  void set_points(
    const std::string & sensor, const std::string & frame,
    const std::vector<std::array<float, 3>> & points, bool valid = true)
  {
    easynav::PointPerception perception;
    perception.frame_id = frame;
    perception.stamp = now();
    perception.valid = valid;
    for (const auto & p : points) {
      perception.data.push_back(pcl::PointXYZ(p[0], p[1], p[2]));
    }
    sensors_.tell(sensor, perception);
    sensor_names_.insert(sensor);
  }

  /// No sensor has data any more (a key of the state is never taken back: each is left
  /// without points and not valid), and add_points() starts with the first again.
  void clear_points()
  {
    for (const auto & sensor : sensor_names_) {
      easynav::PointPerception none;
      none.stamp = now();
      sensors_.tell(sensor, none);
    }
    sensors_used_ = 0;
  }

  /// A diagnostic of another part of EasyNav: "diagnostics.<name>", in the group.
  void say(const DiagnosticStatus & status)
  {
    const std::string key = keys::kDiagnostics + "." + status.name;
    others_.set(key, status);
    if (told_.insert(key).second) {
      others_.add_to_group(keys::kDiagnostics, key);
    }
  }

  void say(
    const std::string & name, std::uint8_t level, const std::string & hardware_id = "",
    const std::string & message = "")
  {
    say(status_of(name, level, hardware_id, message));
  }

  // ---- What the plugin under test did

  /// Records what the recovery system wrote in the state since the last time, and takes its
  /// proposals as the controller node does in every real-time cycle. Called by run() and
  /// run_rt(), and by ManagerTest after every cycle.
  void collect()
  {
    reader_.begin_cycle();
    controller_.begin_cycle();
    if (auto cmd = easynav::velocity_command::take(
        controller_, easynav::VelocitySource::TAKEOVER))
    {
      commands.push_back(*cmd);
    }
    if (auto cmd = easynav::velocity_command::take(
        controller_, easynav::VelocitySource::OVERRIDE))
    {
      overrides.push_back(*cmd);
    }
    (void)easynav::velocity_command::take(controller_, easynav::VelocitySource::CONTROLLER);

    for (const std::string & key : reader_.get_group_keys(keys::kDiagnostics)) {
      // (Whether an evaluator keeps its rate is not what it says.)
      if (told_.count(key) == 0 && !key.ends_with(".rate") && changed(key)) {
        said.push_back(reader_.get<DiagnosticStatus>(key));
      }
    }
    if (changed(keys::kPendingReport)) {
      reports.push_back(reader_.get<MitigationReport>(keys::kPendingReport).log);
    }
    if (changed(keys::kMissionCancelRequested) &&
      reader_.get<bool>(keys::kMissionCancelRequested))
    {
      ++cancels;
    }
    if (changed(keys::kSystemShutdownRequested) &&
      reader_.get<bool>(keys::kSystemShutdownRequested))
    {
      shutdowns.push_back(
        reader_.has(keys::kSystemShutdownReason) ?
        reader_.get<std::string>(keys::kSystemShutdownReason) : std::string());
    }
  }

  /// The diagnostic "diagnostics.<name>" as the state has it now, if any.
  [[nodiscard]] std::optional<DiagnosticStatus> diagnostic(const std::string & name)
  {
    reader_.begin_cycle();
    const std::string key = keys::kDiagnostics + "." + name;
    return reader_.has(key) ?
           std::optional<DiagnosticStatus>(reader_.get<DiagnosticStatus>(key)) : std::nullopt;
  }

  /// The last diagnostic the recovery system wrote under a name, if any.
  [[nodiscard]] std::optional<DiagnosticStatus> last_said(const std::string & name) const
  {
    for (auto it = said.rbegin(); it != said.rend(); ++it) {
      if (it->name == name) {return *it;}
    }
    return std::nullopt;
  }

  /// Who commands the robot ("control_owner"); empty if nobody said.
  [[nodiscard]] std::string control_owner()
  {
    reader_.begin_cycle();
    return reader_.has(keys::kControlOwner) ?
           reader_.get<std::string>(keys::kControlOwner) : std::string();
  }

  /// Whether a request to abort the mission waits to be served ("mission_cancel_requested").
  [[nodiscard]] bool cancel_requested()
  {
    reader_.begin_cycle();
    return reader_.has(keys::kMissionCancelRequested) &&
           reader_.get<bool>(keys::kMissionCancelRequested);
  }

  /// The last takeover command, if one was collected since the last call.
  [[nodiscard]] std::optional<TwistStamped> takeover() {return fresh(commands, commands_seen_);}

  /// The last override command, if one was collected since the last call.
  [[nodiscard]] std::optional<TwistStamped> override_command()
  {
    return fresh(overrides, overrides_seen_);
  }

  /// Every diagnostic the recovery system wrote, in order (one per run() that wrote it).
  std::vector<DiagnosticStatus> said;
  /// Every takeover and override command it proposed, in order.
  std::vector<TwistStamped> commands;
  std::vector<TwistStamped> overrides;
  /// What mitigations reported: the last report of each run().
  std::vector<Log> reports;
  /// How many times collect() found a new request to abort the mission waiting (a manager
  /// serves it in the cycle it is made), and why EasyNav was asked to terminate.
  int cancels {0};
  std::vector<std::string> shutdowns;

private:
  template<typename Hook>
  auto run_in(crom::Component & node, bool real_time, Hook && hook)
  {
    using Result = std::invoke_result_t<Hook, NavState &>;
    const auto step = [&](crom::Cycle & cycle, auto && work) {
        const easynav::CycleInProgress in_progress(cycle);
        work(real_time ? recovery_.begin_rt() : recovery_.begin());
        collect();
      };
    if constexpr (std::is_void_v<Result>) {
      cycles(node, real_time, [&](crom::Cycle & c) {step(c, [&](NavState & s) {hook(s);});});
    } else {
      std::optional<Result> result;
      cycles(
        node, real_time,
        [&](crom::Cycle & c) {step(c, [&](NavState & s) {result.emplace(hook(s));});});
      return *result;
    }
  }

  template<typename Step>
  static void cycles(crom::Component & node, bool real_time, Step && step)
  {
    if (real_time) {
      easynav::testing::in_rt_cycles(node, step);
    } else {
      easynav::testing::in_cycles(node, step);
    }
  }

  // Whether `key` was set since the last time this was asked.
  bool changed(const std::string & key)
  {
    const std::uint64_t changes = reader_.changes(key);
    std::uint64_t & seen = changes_seen_[key];
    const bool is_new = changes != seen;
    seen = changes;
    return is_new && reader_.has(key);
  }

  static std::optional<TwistStamped> fresh(
    const std::vector<TwistStamped> & all, std::size_t & seen)
  {
    if (all.size() == seen) {return std::nullopt;}
    seen = all.size();
    return all.back();
  }

  NavState state_;
  easynav::NodeNavState recovery_ {"recovery_node"};
  NavState localizer_ {state_.view("localizer_node")};
  NavState planner_ {state_.view("planner_node")};
  NavState system_ {state_.view("system_node")};
  NavState controller_ {state_.view("controller_node")};
  NavState others_ {state_.view("easynav")};
  NavState reader_ {state_.view("test")};
  easynav::testing::Sensors sensors_ {state_};
  std::optional<crom::Time> time_;
  std::size_t sensors_used_ {0};
  std::set<std::string> sensor_names_;
  std::set<std::string> told_;
  std::unordered_map<std::string, std::uint64_t> changes_seen_;
  std::size_t commands_seen_ {0};
  std::size_t overrides_seen_ {0};
};

/**
 * A recovery manager in its component, with the rest of EasyNav played by the test on the
 * navigation state (`world_`). Its two loops are run by hand, a cycle at a time, each with
 * its view of "recovery_node": decide() the one that is not real-time, rt() the other. What
 * it proposes is taken after every cycle, as the controller node does.
 */
class ManagerTest : public ::testing::Test
{
protected:
  void TearDown() override
  {
    manager_.reset();
    easynav::set_tf_info(easynav::TFInfo());
  }

  /// Makes the manager with these parameters of "recovery_node". Again, it is a new manager
  /// on the same navigation state: what happens when EasyNav is configured again.
  void start(const Parameters & parameters = Parameters())
  {
    manager_.reset();
    node_.reset();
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
      *node_, [this](crom::Cycle & cycle) {
        manager_->internal_update(cycle, world_.recovery().begin());
        world_.collect();
      }, cycles);
  }

  /// Cycles of the real-time loop; whether it commanded the robot in the last one.
  bool rt(std::uint64_t cycles = 1)
  {
    bool commanded = false;
    easynav::testing::in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {
        commanded = manager_->internal_update_rt(cycle, world_.recovery().begin_rt());
        world_.collect();
      }, cycles);
    return commanded;
  }

  /// A diagnostic of another part of EasyNav, in the navigation state.
  void say(
    const std::string & name, std::uint8_t level, const std::string & hardware_id = "",
    const std::string & message = "")
  {
    world_.say(name, level, hardware_id, message);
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

  /// What the manager says on the topic "diagnostics", by name.
  std::optional<DiagnosticStatus> said(const std::string & name)
  {
    diagnostics_in_.drain(
      [&](const DiagnosticArray & array, const crom::SampleInfo &) {
        for (const auto & status : array.status) {
          heard_[status.name] = status;
        }
      });
    const auto found = heard_.find(name);
    return found != heard_.end() ? std::optional<DiagnosticStatus>(found->second) : std::nullopt;
  }

  /// A new takeover command, if one came since the last call.
  std::optional<TwistStamped> takeover() {return world_.takeover();}

  /// A new override command, if one came since the last call.
  std::optional<TwistStamped> override_command() {return world_.override_command();}

  /// What the manager says it works on.
  const easynav_diagnostic_recovery::ActiveMitigation & active() {return manager_->get_active();}

  easynav::testing::Domain domain_;
  std::shared_ptr<RecordingSystemActions> system_ {std::make_shared<RecordingSystemActions>()};
  crom::Component easynav_ {"easynav", "/", Parameters().arguments()};
  crom::In<Log> mitigation_in_ {easynav_.connect_in<Log>(
      easynav_diagnostic_recovery::kMitigationTopic)};
  crom::In<DiagnosticArray> diagnostics_in_ {easynav_.connect_in<DiagnosticArray>(
      easynav::kDiagnosticsTopic)};
  std::unordered_map<std::string, DiagnosticStatus> heard_;
  TestState world_;
  std::unique_ptr<crom::Component> node_;
  std::shared_ptr<easynav_diagnostic_recovery::DiagnosticRecoveryManager> manager_;
};

}  // namespace recovery_testing

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__TESTING__RECOVERYTESTING_HPP_

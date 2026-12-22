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

#include "easynav_diagnostic_recovery/DummyMitigation.hpp"

#include <stdexcept>
#include <string>

#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

namespace easynav_diagnostic_recovery
{

using Log = crom::rcl_interfaces::msg::Log;

void DummyMitigation::on_initialize()
{
  requires_control_ = parameter("requires_control", false);
  should_fail_ = parameter("should_fail", false);
  throw_in_cycle_ = parameter("throw_in_cycle", false);
  cycles_ = parameter("cycles", 0);
  linear_speed_ = parameter("linear_speed", 0.0);
  hardware_id_ = parameter("hardware_id", "");
  cancel_mission_ = parameter("cancel_mission", false);
  shutdown_reason_ = parameter("shutdown_reason", "");
  if (cycles_ < 0) {
    throw std::runtime_error(
            "Invalid parameter: " + get_plugin_name() + ".cycles = " + std::to_string(cycles_) +
            " (>= 0)");
  }
}

bool DummyMitigation::can_handle(const DiagnosticStatus & status) const
{
  return status.level != DiagnosticStatus::OK &&
         (hardware_id_.empty() || status.hardware_id == hardware_id_);
}

void DummyMitigation::on_start(Situation & situation)
{
  done_ = 0;
  report(situation, Log::WARN, "DummyMitigation [" + get_plugin_name() + "]: started");
  if (cancel_mission_) {
    cancel_mission(situation);
  }
  if (!shutdown_reason_.empty()) {
    request_shutdown(situation, shutdown_reason_);
  }
}

RecoveryStatus DummyMitigation::on_cycle(Situation & situation)
{
  if (throw_in_cycle_) {
    throw std::runtime_error("dummy mitigation told to throw");
  }
  if (done_++ < cycles_) {
    if (requires_control_) {
      crom::geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = easynav::to_stamp(situation.now);
      cmd.header.frame_id = easynav::get_tf_info().robot_frame;
      cmd.twist.linear.x = linear_speed_;
      command_velocity(situation, cmd);
    }
    return RecoveryStatus::RUNNING;
  }
  if (requires_control_) {
    stop_robot(situation);
  }
  return should_fail_ ? RecoveryStatus::FAILED : RecoveryStatus::SUCCEEDED;
}

void DummyMitigation::on_stop(Situation & situation)
{
  report(situation, Log::INFO, "DummyMitigation [" + get_plugin_name() + "]: stopped");
}

}  // namespace easynav_diagnostic_recovery

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav_diagnostic_recovery::DummyMitigation,
  easynav_diagnostic_recovery::RecoveryMitigationBase)

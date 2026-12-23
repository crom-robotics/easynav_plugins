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
/// \brief Implementation of the SafetyChannelEvaluator class.

#include "easynav_diagnostic_recovery/evaluators/SafetyChannelEvaluator.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

#include "crom/diagnostic_msgs/msg/key_value.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::safety_channel;

void SafetyChannelEvaluator::on_initialize()
{
  max_stop_time_ = parameter("max_stop_time", max_stop_time_);
  if (!std::isfinite(max_stop_time_) || max_stop_time_ < 0.0) {
    throw std::runtime_error(
            get_plugin_name() + ".max_stop_time = " + std::to_string(max_stop_time_) +
            " (>= 0)");
  }
}

void SafetyChannelEvaluator::update(NavState & nav_state)
{
  DiagnosticStatus status;
  status.name = get_plugin_name();
  status.hardware_id = "safety_channel";
  status.level = DiagnosticStatus::OK;

  const auto * channel = safety_channel(nav_state);
  if (channel == nullptr || !channel->protective_stop) {
    if (channel == nullptr) {
      status.message = "no safety status";
    } else {
      std::ostringstream message;
      message << "no protective stop";
      if (std::isfinite(channel->max_linear_vel)) {
        message << ", speed limited to " << channel->max_linear_vel << " m/s";
      }
      status.message = message.str();
    }
    stop_start_.reset();
    publish_diagnostic(nav_state, status);
    return;
  }

  const crom::Time now = this->now();
  // The time started again: the stop is counted from now.
  if (!stop_start_ || now < *stop_start_) {
    stop_start_ = now;
  }
  const double stopped_for = (now - *stop_start_).seconds();

  status.level = DiagnosticStatus::WARN;
  status.message = channel->status_lost ? "safety status lost: robot stopped" :
    "protective stop by the safety channel";
  if (max_stop_time_ > 0.0 && stopped_for >= max_stop_time_) {
    status.level = DiagnosticStatus::ERROR;
    status.message += " for too long";
  }

  crom::diagnostic_msgs::msg::KeyValue duration;
  duration.key = "stop_duration";
  duration.value = std::to_string(stopped_for);
  status.values.push_back(duration);
  publish_diagnostic(nav_state, status);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::SafetyChannelEvaluator,
  easynav_diagnostic_recovery::RecoveryEvaluatorBase)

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
/// \brief Implementation of the NoPathEvaluator class.

#include "easynav_diagnostic_recovery/evaluators/NoPathEvaluator.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::Situation;

void NoPathEvaluator::on_initialize()
{
  debounce_duration_ = parameter("debounce_duration", debounce_duration_);
}

void NoPathEvaluator::update(Situation & situation)
{
  DiagnosticStatus status;
  status.name = get_plugin_name();
  status.hardware_id = "planner";

  // Without an active goal there is nothing to plan toward: no path is expected.
  const bool has_active_goal = situation.has_goals();

  if (!has_active_goal || situation.path == nullptr || !situation.path->poses.empty()) {
    empty_since_.reset();
  }

  if (!has_active_goal) {
    status.level = DiagnosticStatus::OK;
    status.message = "no active goal";
  } else if (situation.path == nullptr) {
    status.level = DiagnosticStatus::WARN;
    status.message = "no path published yet";
  } else if (situation.path->poses.empty()) {
    // The time started again: the path is empty since now.
    if (!empty_since_.has_value() || situation.now < *empty_since_) {
      empty_since_ = situation.now;
    }
    if ((situation.now - *empty_since_).seconds() < debounce_duration_) {
      // A planner may fail for one cycle and plan again at once: not an error yet
      status.level = DiagnosticStatus::WARN;
      status.message = "empty path, confirming";
    } else {
      status.level = DiagnosticStatus::ERROR;
      status.message = "planner produced an empty path";
    }
  } else {
    status.level = DiagnosticStatus::OK;
    status.message = "path available";
  }

  publish_diagnostic(situation, status);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(easynav::NoPathEvaluator, easynav_diagnostic_recovery::RecoveryEvaluatorBase)

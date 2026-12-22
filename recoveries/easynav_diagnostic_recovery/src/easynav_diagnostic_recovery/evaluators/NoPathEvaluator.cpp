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
using easynav_diagnostic_recovery::has_goals;

void NoPathEvaluator::on_initialize()
{
  debounce_duration_ = parameter("debounce_duration", debounce_duration_);
}

void NoPathEvaluator::update(NavState & nav_state)
{
  DiagnosticStatus status;
  status.name = get_plugin_name();
  status.hardware_id = "planner";

  // Without an active goal there is nothing to plan toward: no path is expected.
  const bool has_active_goal = has_goals(nav_state);
  const auto * path = easynav_diagnostic_recovery::path(nav_state);
  const crom::Time now = this->now();

  if (!has_active_goal || path == nullptr || !path->poses.empty()) {
    empty_since_.reset();
  }

  if (!has_active_goal) {
    status.level = DiagnosticStatus::OK;
    status.message = "no active goal";
  } else if (path == nullptr) {
    status.level = DiagnosticStatus::WARN;
    status.message = "no path published yet";
  } else if (path->poses.empty()) {
    // The time started again: the path is empty since now.
    if (!empty_since_.has_value() || now < *empty_since_) {
      empty_since_ = now;
    }
    if ((now - *empty_since_).seconds() < debounce_duration_) {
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

  publish_diagnostic(nav_state, status);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(easynav::NoPathEvaluator, easynav_diagnostic_recovery::RecoveryEvaluatorBase)

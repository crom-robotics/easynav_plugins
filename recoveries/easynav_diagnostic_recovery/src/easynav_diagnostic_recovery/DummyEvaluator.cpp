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

#include "easynav_diagnostic_recovery/DummyEvaluator.hpp"

#include <stdexcept>
#include <string>

namespace easynav_diagnostic_recovery
{

void DummyEvaluator::on_initialize()
{
  const std::int64_t level = parameter("level", static_cast<int>(DiagnosticStatus::OK));
  if (level < DiagnosticStatus::OK || level > DiagnosticStatus::STALE) {
    throw std::runtime_error(
            "Invalid parameter: " + get_plugin_name() + ".level = " + std::to_string(level) +
            " (0: OK, 1: WARN, 2: ERROR, 3: STALE)");
  }
  status_.level = static_cast<std::uint8_t>(level);
  status_.message = parameter("message", "dummy evaluator: nothing checked");
  status_.hardware_id = parameter("hardware_id", "");
}

void DummyEvaluator::update(easynav::NavState & nav_state)
{
  ++updates_;
  publish_diagnostic(nav_state, status_);
}

}  // namespace easynav_diagnostic_recovery

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav_diagnostic_recovery::DummyEvaluator,
  easynav_diagnostic_recovery::RecoveryEvaluatorBase)

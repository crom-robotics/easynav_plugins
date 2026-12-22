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
/// \brief Implementation of the AmclConvergenceEvaluator class.

#include "easynav_costmap_localizer/AmclConvergenceEvaluator.hpp"

#include <string>

#include "crom/diagnostic_msgs/msg/key_value.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;

namespace
{

// What AMCLLocalizer leaves in the navigation state (double), once it has computed it.
// Made once: no string is made in a cycle.
struct Keys
{
  std::string covariance_trace {"localizer.amcl.covariance_trace"};
  std::string match_score {"localizer.amcl.match_score"};
  std::string quality_ratio {"localizer.amcl.quality_ratio"};
};
const Keys kKeys;

}  // namespace

void AmclConvergenceEvaluator::on_initialize()
{
  covariance_threshold_ = parameter("covariance_threshold", covariance_threshold_);
  match_threshold_ = parameter("match_threshold", match_threshold_);
  quality_ratio_threshold_ = parameter("quality_ratio_threshold", quality_ratio_threshold_);
  debounce_duration_ = parameter("debounce_duration", debounce_duration_);
}

void AmclConvergenceEvaluator::update(NavState & nav_state)
{
  DiagnosticStatus status;
  status.name = get_plugin_name();
  status.hardware_id = "localizer.amcl";
  status.level = DiagnosticStatus::OK;
  status.message = "converged";

  if (!nav_state.has(kKeys.covariance_trace)) {
    status.message = "no covariance data yet";
    publish_diagnostic(nav_state, status);
    return;
  }
  const double trace = nav_state.get<double>(kKeys.covariance_trace);

  auto add_value = [&status](const std::string & key, double value) {
      crom::diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = std::to_string(value);
      status.values.push_back(kv);
    };

  add_value("covariance_trace", trace);

  // The scores, if the localizer reports them.
  std::string low_reason;
  if (nav_state.has(kKeys.match_score)) {
    const double match = nav_state.get<double>(kKeys.match_score);
    add_value("match_score", match);
    if (match_threshold_ > 0.0 && match < match_threshold_) {
      low_reason = "scans do not match the map (lost)";
    }
  }
  if (nav_state.has(kKeys.quality_ratio)) {
    const double ratio = nav_state.get<double>(kKeys.quality_ratio);
    add_value("quality_ratio", ratio);
    if (low_reason.empty() && ratio < quality_ratio_threshold_) {
      low_reason = "scan match dropped (kidnapped?)";
    }
  }

  const crom::Time now = this->now();
  if (low_reason.empty()) {
    low_since_.reset();
  } else if (!low_since_ || now < *low_since_) {
    // Also when the time started again: the debounce is counted afresh.
    low_since_ = now;
  }

  if (trace > covariance_threshold_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "particle filter diverged";
  } else if (low_since_ && (now - *low_since_).seconds() >= debounce_duration_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = low_reason;
  }

  publish_diagnostic(nav_state, status);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::AmclConvergenceEvaluator,
  easynav_diagnostic_recovery::RecoveryEvaluatorBase)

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

#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"

#include <exception>

namespace easynav_diagnostic_recovery
{

bool
RecoveryEvaluatorBase::is_time_to_update()
{
  const crom::Time now = this->now();
  // The time started again (a simulator, a recording): what was timed is timed afresh.
  if ((easynav::in_cycle() && cycle().time_reset()) || !next_update_) {
    next_update_ = now;
  }
  if (now < *next_update_) {
    return false;
  }
  const crom::Duration period = crom::Duration::from_seconds(1.0 / get_frequency());
  // From the scheduled time, not from now: a late check does not lower the rate.
  *next_update_ += period;
  if (*next_update_ <= now) {
    *next_update_ = now + period;  // More than a period behind: the missed runs are lost.
  }
  return true;
}

void
RecoveryEvaluatorBase::internal_update(easynav::NavState & nav_state)
{
  if (!is_time_to_update()) {
    return;
  }
  count_run(now(), nav_state);
  try {
    traced(update_span(), [&] {update(nav_state);});
  } catch (const std::exception & e) {
    if (rarely_()) {
      get_component().error(
        "Exception in update() of evaluator [%s]: %s", get_plugin_name().c_str(), e.what());
    }
  }
}

}  // namespace easynav_diagnostic_recovery

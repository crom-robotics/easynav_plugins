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

#include "easynav_diagnostic_recovery/RecoveryPluginBase.hpp"

#include <atomic>
#include <cstdint>
#include <optional>
#include <string>

namespace easynav_diagnostic_recovery
{

namespace
{
// The time a test put, if any: read by whichever thread runs the hooks.
std::atomic<bool> time_is_set {false};
std::atomic<std::int64_t> time_set_ns {0};
}  // namespace

crom::Time cycle_now()
{
  if (time_is_set.load()) {
    return crom::Time::from_nanoseconds(time_set_ns.load());
  }
  return easynav::current_cycle().now();
}

namespace testing
{
void set_time(std::optional<crom::Time> time)
{
  if (time) {
    time_set_ns.store(time->nanoseconds());
  }
  time_is_set.store(time.has_value());
}
}  // namespace testing

const std::string &
RecoveryPluginBase::diagnostic_key()
{
  if (diagnostic_key_.empty()) {
    diagnostic_key_ = keys::kDiagnostics + "." + get_plugin_name();
  }
  return diagnostic_key_;
}

void
RecoveryPluginBase::set_diagnostic(easynav::NavState & nav_state, const DiagnosticStatus & status)
{
  diagnostic_ = status;
  diagnostic_.name = get_plugin_name();
  nav_state.set(diagnostic_key(), diagnostic_);
  // Once: a change in a group makes every reader of the state look its keys up again.
  if (!in_group_) {
    nav_state.add_to_group(keys::kDiagnostics, diagnostic_key());
    in_group_ = true;
  }
}

const crom::SpanName &
RecoveryPluginBase::span_name(std::optional<crom::SpanName> & name, const char * what)
{
  if (!name) {
    name.emplace(get_plugin_name() + "." + what);
  }
  return *name;
}

}  // namespace easynav_diagnostic_recovery

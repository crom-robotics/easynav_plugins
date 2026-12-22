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

#include "easynav_diagnostic_recovery/DummySafetyReflex.hpp"

#include <stdexcept>

namespace easynav_diagnostic_recovery
{

void DummySafetyReflex::on_initialize()
{
  trigger_ = parameter("trigger", false);
  throw_in_check_ = parameter("throw_in_check", false);
}

bool DummySafetyReflex::check([[maybe_unused]] easynav::NavState & nav_state)
{
  if (throw_in_check_) {
    throw std::runtime_error("dummy reflex told to throw");
  }
  return trigger_;
}

void DummySafetyReflex::mitigate(easynav::NavState & nav_state)
{
  stop_robot(nav_state);
}

}  // namespace easynav_diagnostic_recovery

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav_diagnostic_recovery::DummySafetyReflex,
  easynav_diagnostic_recovery::SafetyReflexBase)

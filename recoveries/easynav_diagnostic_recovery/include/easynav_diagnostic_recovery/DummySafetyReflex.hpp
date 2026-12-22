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
/// \brief A safety reflex that never triggers unless told to: a reference, and for tests.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYSAFETYREFLEX_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYSAFETYREFLEX_HPP_

#include "easynav_diagnostic_recovery/SafetyReflexBase.hpp"

namespace easynav_diagnostic_recovery
{

/**
 * @class DummySafetyReflex
 * @brief Stops the robot in every real-time cycle if "<plugin>.trigger" is true (false by
 * default); "<plugin>.throw_in_check" (false) makes its check fail.
 */
class DummySafetyReflex : public SafetyReflexBase
{
public:
  void on_initialize() override;

protected:
  bool check(easynav::NavState & nav_state) override;
  void mitigate(easynav::NavState & nav_state) override;

private:
  bool trigger_ {false};
  bool throw_in_check_ {false};
};

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__DUMMYSAFETYREFLEX_HPP_

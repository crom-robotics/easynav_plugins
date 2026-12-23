# Copyright 2026 Intelligent Robotics Lab
#
# This file is part of the project Easy Navigation (EasyNav in short)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# The evaluators: what detects a problem and says it as a diagnostic.
add_library(recovery_evaluators SHARED
  src/easynav_diagnostic_recovery/evaluators/ControllerStuckEvaluator.cpp
  src/easynav_diagnostic_recovery/evaluators/NoPathEvaluator.cpp
  src/easynav_diagnostic_recovery/evaluators/ObstacleTooCloseEvaluator.cpp
  src/easynav_diagnostic_recovery/evaluators/RosGraph.cpp
  src/easynav_diagnostic_recovery/evaluators/RosGraphEvaluator.cpp
  src/easynav_diagnostic_recovery/evaluators/SafetyChannelEvaluator.cpp
)
target_link_libraries(recovery_evaluators PUBLIC ${PROJECT_NAME})

# What CROM tells of the system is JSON (RosGraphEvaluator).
find_package(nlohmann_json REQUIRED)
target_link_libraries(recovery_evaluators PRIVATE nlohmann_json::nlohmann_json)

list(APPEND recovery_plugin_libraries recovery_evaluators)

pluginlib_export_plugin_description_file(
  ${PROJECT_NAME} easynav_diagnostic_recovery_evaluators_plugins.xml)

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

# What looks at the graph for RosGraphEvaluator, in a program of its own.
find_package(crom_std_srvs REQUIRED)
find_package(nlohmann_json REQUIRED)
target_link_libraries(recovery_evaluators PUBLIC crom::std_srvs PRIVATE nlohmann_json::nlohmann_json)
add_executable(ros_graph_watcher
  src/easynav_diagnostic_recovery/evaluators/ros_graph_watcher.cpp
)
target_link_libraries(ros_graph_watcher PRIVATE recovery_evaluators)
install(TARGETS ros_graph_watcher RUNTIME DESTINATION lib/${PROJECT_NAME})

list(APPEND recovery_plugin_libraries recovery_evaluators)

pluginlib_export_plugin_description_file(
  ${PROJECT_NAME} easynav_diagnostic_recovery_evaluators_plugins.xml)

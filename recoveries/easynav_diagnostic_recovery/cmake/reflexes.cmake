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

# The safety reflexes of the recovery system, in one library of plugins.
find_package(crom_visualization_msgs REQUIRED)

add_library(recovery_reflexes SHARED
  src/easynav_diagnostic_recovery/reflexes/CollisionSafetyReflex.cpp
)
target_link_libraries(recovery_reflexes PUBLIC ${PROJECT_NAME} crom::visualization_msgs)

list(APPEND recovery_plugin_libraries recovery_reflexes)

pluginlib_export_plugin_description_file(
  ${PROJECT_NAME} easynav_diagnostic_recovery_reflexes_plugins.xml)

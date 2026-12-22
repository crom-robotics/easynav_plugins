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
# The mitigations, each alone and then all in the manager.
foreach(test
    advance_recovery_tests
    cancel_mission_recovery_tests
    human_assistance_recovery_tests
    rotate_recovery_tests
    safe_retreat_recovery_tests
    shutdown_recovery_tests
    mitigations_in_the_manager_tests
    mitigations_rt_allocation_tests)
  ament_add_gtest(${test} ${test}.cpp)
  target_link_libraries(${test} recovery_mitigations)
endforeach()

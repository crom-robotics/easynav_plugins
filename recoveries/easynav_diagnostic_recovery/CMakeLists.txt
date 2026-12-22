cmake_minimum_required(VERSION 3.20)
project(easynav_diagnostic_recovery)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(easynav_common REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_interfaces REQUIRED)
find_package(easynav_sensors REQUIRED)
find_package(pluginlib REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(crom_diagnostic_msgs REQUIRED)
find_package(crom_geometry_msgs REQUIRED)
find_package(crom_nav_msgs REQUIRED)
find_package(crom_rcl_interfaces REQUIRED)

# The manager and the interfaces of its plugins.
add_library(${PROJECT_NAME} SHARED
  src/easynav_diagnostic_recovery/DiagnosticRecoveryManager.cpp
  src/easynav_diagnostic_recovery/ObstacleProximity.cpp
  src/easynav_diagnostic_recovery/RecoveryEvaluatorBase.cpp
  src/easynav_diagnostic_recovery/RecoveryPluginBase.cpp
  src/easynav_diagnostic_recovery/RecoveryMitigationBase.cpp
  src/easynav_diagnostic_recovery/SafetyReflexBase.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  easynav_common::easynav_common
  easynav_core::easynav_core
  easynav_sensors::easynav_sensors
  pluginlib::pluginlib
  crom::crom
  crom::diagnostic_msgs
  crom::geometry_msgs
  crom::nav_msgs
  crom::rcl_interfaces
  crom::easynav_interfaces
)

# Reference plugins, also used by the tests.
add_library(dummy_evaluator SHARED
  src/easynav_diagnostic_recovery/DummyEvaluator.cpp
)
target_link_libraries(dummy_evaluator PUBLIC ${PROJECT_NAME})

add_library(dummy_mitigation SHARED
  src/easynav_diagnostic_recovery/DummyMitigation.cpp
)
target_link_libraries(dummy_mitigation PUBLIC ${PROJECT_NAME})

add_library(dummy_safety_reflex SHARED
  src/easynav_diagnostic_recovery/DummySafetyReflex.cpp
)
target_link_libraries(dummy_safety_reflex PUBLIC ${PROJECT_NAME})

# The evaluators, mitigations and safety reflexes, each kind in a library of its own
# (cmake/<kind>.cmake) with its tests (tests/<kind>). A kind is built when it is listed here.
# Not yet on the navigation state, so left out: reflexes
set(recovery_plugin_kinds evaluators mitigations)
set(recovery_plugin_libraries)
foreach(kind ${recovery_plugin_kinds})
  include(cmake/${kind}.cmake)
endforeach()

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}
  dummy_evaluator
  dummy_mitigation
  dummy_safety_reflex
  ${recovery_plugin_libraries}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Humble's ament_copyright does not recognize the license with the EasyNav line in the header
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)
  endif()
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  add_subdirectory(tests)
endif()

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(
  ${PROJECT_NAME} dummy_evaluator dummy_mitigation dummy_safety_reflex
  ${recovery_plugin_libraries})
ament_export_targets(export_${PROJECT_NAME})

# A recovery system for EasyNav...
pluginlib_export_plugin_description_file(easynav_core easynav_diagnostic_recovery_plugins.xml)
# ...made of plugins of its own interfaces (reference and test implementations here).
pluginlib_export_plugin_description_file(
  ${PROJECT_NAME} easynav_diagnostic_recovery_components_plugins.xml)

ament_export_dependencies(
  easynav_common
  easynav_core
  easynav_interfaces
  easynav_sensors
  pluginlib
  crom_cpp
  crom_diagnostic_msgs
  crom_geometry_msgs
  crom_nav_msgs
  crom_rcl_interfaces
  crom_visualization_msgs
)
ament_package()

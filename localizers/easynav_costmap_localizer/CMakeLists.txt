cmake_minimum_required(VERSION 3.20)
project(easynav_costmap_localizer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(easynav_common REQUIRED)
find_package(easynav_costmap_common REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_sensors REQUIRED)
find_package(pluginlib REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(crom_geometry_msgs REQUIRED)
find_package(crom_nav_msgs REQUIRED)
find_package(crom_diagnostic_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# The recovery of the AMCL (AmclConvergenceEvaluator, AmclRelocalizeMitigation) waits for the
# bases of easynav_diagnostic_recovery on the NavState: OFF until they are ported.
option(EASYNAV_AMCL_RECOVERY "Build the recovery plugins of the AMCL" OFF)
if(EASYNAV_AMCL_RECOVERY)
  find_package(easynav_diagnostic_recovery REQUIRED)
  find_package(crom_rcl_interfaces REQUIRED)
endif()


# Unoptimized, the particle filter does not fit in a real-time cycle
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(${PROJECT_NAME} SHARED
  src/easynav_costmap_localizer/AMCLLocalizer.cpp
  src/easynav_costmap_localizer/LocalizationQuality.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  easynav_common::easynav_common
  easynav_core::easynav_core
  easynav_costmap_common::easynav_costmap_common
  easynav_sensors::easynav_sensors
  pluginlib::pluginlib
  crom::crom
  crom::geometry_msgs
  crom::nav_msgs
  crom::diagnostic_msgs
  Eigen3::Eigen
)

if(EASYNAV_AMCL_RECOVERY)
  # The recovery of the AMCL, for the diagnostic recovery system
  add_library(amcl_convergence_evaluator SHARED
    src/easynav_costmap_localizer/AmclConvergenceEvaluator.cpp
  )
  target_include_directories(amcl_convergence_evaluator PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(amcl_convergence_evaluator PUBLIC
    easynav_core::easynav_core
    easynav_diagnostic_recovery::easynav_diagnostic_recovery
    pluginlib::pluginlib
    crom::crom
    crom::diagnostic_msgs
  )

  add_library(amcl_relocalize_mitigation SHARED
    src/easynav_costmap_localizer/AmclRelocalizeMitigation.cpp
  )
  target_include_directories(amcl_relocalize_mitigation PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(amcl_relocalize_mitigation PUBLIC
    easynav_common::easynav_common
    easynav_core::easynav_core
    easynav_diagnostic_recovery::easynav_diagnostic_recovery
    pluginlib::pluginlib
    crom::crom
    crom::diagnostic_msgs
    crom::geometry_msgs
    crom::nav_msgs
    crom::rcl_interfaces
  )
  set(AMCL_RECOVERY_LIBRARIES amcl_convergence_evaluator amcl_relocalize_mitigation)
endif()

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}
  ${AMCL_RECOVERY_LIBRARIES}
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
  ${PROJECT_NAME}
  ${AMCL_RECOVERY_LIBRARIES}
)
ament_export_targets(export_${PROJECT_NAME})

# Register the planning plugins
pluginlib_export_plugin_description_file(easynav_core easynav_costmap_localizer_plugins.xml)
# AMCL-specific recovery for the diagnostic recovery system (easynav_diagnostic_recovery)
if(EASYNAV_AMCL_RECOVERY)
  pluginlib_export_plugin_description_file(
    easynav_diagnostic_recovery easynav_costmap_localizer_recovery_plugins.xml)
  ament_export_dependencies(easynav_diagnostic_recovery crom_rcl_interfaces)
endif()

ament_export_dependencies(
  easynav_common
  easynav_costmap_common
  easynav_core
  easynav_sensors
  pluginlib
  crom_cpp
  crom_geometry_msgs
  crom_nav_msgs
  Eigen3
  crom_diagnostic_msgs
)
ament_package()

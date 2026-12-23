cmake_minimum_required(VERSION 3.20)
project(easynav_mpc_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(easynav_common REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_sensors REQUIRED)
find_package(easynav_system REQUIRED)
find_package(pluginlib REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(crom_geometry_msgs REQUIRED)
find_package(crom_nav_msgs REQUIRED)
find_package(crom_sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED COMPONENTS common)

# OSQP: 0.6 (Humble, Jazzy, Kilted) or 1.0 (Lyrical, Rolling), both handled in QPSolver.cpp
find_package(osqp_vendor REQUIRED)
find_package(osqp REQUIRED)

# Unoptimized, the QP does not fit in a control cycle
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(${PROJECT_NAME} SHARED
  src/easynav_mpc_controller/MPCController.cpp
  src/easynav_mpc_controller/MPCOptimizer.cpp
  src/easynav_mpc_controller/MotionModel.cpp
  src/easynav_mpc_controller/Obstacles.cpp
  src/easynav_mpc_controller/QPMemory.cpp
  src/easynav_mpc_controller/QPSolver.cpp
  src/easynav_mpc_controller/Reference.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PUBLIC
  easynav_common::easynav_common
  easynav_core::easynav_core
  easynav_sensors::easynav_sensors
  easynav_system::easynav_system
  pluginlib::pluginlib
  crom::crom
  crom::geometry_msgs
  crom::nav_msgs
  crom::sensor_msgs
  Eigen3::Eigen
  ${PCL_LIBRARIES}
)
# OSQP makes its workspace for every problem, in the real-time cycle, and takes no allocator:
# its static library, private to this one, is given the memory of QPMemory.cpp. Without it
# (or in a system whose linker has no --wrap) the shared one, which allocates.
if(TARGET osqp::osqpstatic AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_libraries(${PROJECT_NAME} PRIVATE osqp::osqpstatic)
  target_link_options(${PROJECT_NAME} PRIVATE
    "LINKER:--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=free"
    "LINKER:--exclude-libs,libosqpstatic.a")
  target_compile_definitions(${PROJECT_NAME} PRIVATE EASYNAV_MPC_QP_MEMORY)
else()
  target_link_libraries(${PROJECT_NAME} PRIVATE osqp::osqp)
endif()

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}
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
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})

# Register the planning plugins
pluginlib_export_plugin_description_file(easynav_core easynav_mpc_controller_plugins.xml)

ament_export_dependencies(
  easynav_common
  easynav_core
  easynav_sensors
  easynav_system
  pluginlib
  crom_cpp
  crom_geometry_msgs
  crom_nav_msgs
  crom_sensor_msgs
  Eigen3
  PCL
  osqp_vendor
)

ament_package()

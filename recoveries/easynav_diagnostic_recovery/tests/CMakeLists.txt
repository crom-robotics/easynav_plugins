# The plugins are found through the index of the build tree of this package.
ament_add_gtest(diagnostic_recovery_manager_tests diagnostic_recovery_manager_tests.cpp)
target_link_libraries(diagnostic_recovery_manager_tests ${PROJECT_NAME})

ament_add_gtest(diagnostic_recovery_manager_reflex_tests
  diagnostic_recovery_manager_reflex_tests.cpp)
target_link_libraries(diagnostic_recovery_manager_reflex_tests ${PROJECT_NAME})

ament_add_gtest(diagnostic_recovery_bases_tests diagnostic_recovery_bases_tests.cpp)
target_link_libraries(diagnostic_recovery_bases_tests ${PROJECT_NAME})

ament_add_gtest(obstacle_proximity_tests obstacle_proximity_tests.cpp)
target_link_libraries(obstacle_proximity_tests ${PROJECT_NAME})

# The tests of each kind of plugin, next to them.
foreach(kind evaluators mitigations reflexes)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${kind}/CMakeLists.txt)
    add_subdirectory(${kind})
  endif()
endforeach()

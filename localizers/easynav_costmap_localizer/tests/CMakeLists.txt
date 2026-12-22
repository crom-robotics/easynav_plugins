# The tests share localizer_test_utils.hpp
foreach(test_name
  costmap_localizer_tests
  costmap_localizer_reconfigure_tests
  costmap_localizer_last_known_pose_tests
  costmap_localizer_min_height_tests
  costmap_localizer_nav_state_tests
  costmap_localizer_quality_tests
  costmap_localizer_rt_allocation_tests
  costmap_localizer_velocity_tests
  costmap_localizer_transforms_tests
)
  ament_add_gtest(${test_name} ${test_name}.cpp)
  target_link_libraries(${test_name} ${PROJECT_NAME})
endforeach()

ament_add_gtest(costmap_localizer_reseed_tests costmap_localizer_reseed_tests.cpp
  TIMEOUT 120)
target_link_libraries(costmap_localizer_reseed_tests ${PROJECT_NAME})

if(EASYNAV_AMCL_RECOVERY)
  # The recovery plugins of the AMCL, each one alone...
  ament_add_gtest(amcl_convergence_evaluator_tests amcl_convergence_evaluator_tests.cpp)
  target_link_libraries(amcl_convergence_evaluator_tests amcl_convergence_evaluator)

  ament_add_gtest(amcl_relocalize_mitigation_tests amcl_relocalize_mitigation_tests.cpp)
  target_link_libraries(amcl_relocalize_mitigation_tests amcl_relocalize_mitigation)

  # ...and loaded by the recovery manager, by their pluginlib names
  ament_add_gtest(amcl_recovery_in_the_manager_tests amcl_recovery_in_the_manager_tests.cpp)
  target_link_libraries(amcl_recovery_in_the_manager_tests
    easynav_diagnostic_recovery::easynav_diagnostic_recovery
    crom::nav_msgs
  )
endif()

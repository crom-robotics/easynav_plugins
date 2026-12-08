# The tests share localizer_test_utils.hpp
foreach(test_name
  costmap_localizer_tests
  costmap_localizer_reconfigure_tests
  costmap_localizer_last_known_pose_tests
  costmap_localizer_min_height_tests
  costmap_localizer_quality_tests
  costmap_localizer_velocity_tests
  costmap_localizer_transforms_tests
)
  ament_add_gtest(${test_name} ${test_name}.cpp)
  target_link_libraries(${test_name} ${PROJECT_NAME})
endforeach()

ament_add_gtest(costmap_localizer_reseed_tests costmap_localizer_reseed_tests.cpp
  TIMEOUT 120)
target_link_libraries(costmap_localizer_reseed_tests ${PROJECT_NAME})

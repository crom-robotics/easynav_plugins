foreach(test
    controller_stuck_evaluator_tests
    no_path_evaluator_tests
    no_path_faulty_planner_tests
    obstacle_too_close_evaluator_tests
    safety_channel_evaluator_tests)
  ament_add_gtest(${test} ${test}.cpp)
  target_link_libraries(${test} recovery_evaluators)
endforeach()

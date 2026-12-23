foreach(test
    controller_stuck_evaluator_tests
    no_path_evaluator_tests
    no_path_faulty_planner_tests
    obstacle_too_close_evaluator_tests
    safety_channel_evaluator_tests)
  ament_add_gtest(${test} ${test}.cpp)
  target_link_libraries(${test} recovery_evaluators)
endforeach()

# RosGraphEvaluator: what looks at the graph for it, and processes that come and go.
add_executable(graph_test_node graph_test_node.cpp)
target_link_libraries(graph_test_node ${PROJECT_NAME})
find_package(crom_rosgraph_msgs REQUIRED)
foreach(test ros_graph_tests ros_graph_evaluator_tests ros_graph_ros2_tests)
  ament_add_gtest(${test} ${test}.cpp TIMEOUT 400)
  target_link_libraries(${test} recovery_evaluators crom::rosgraph_msgs)
  target_compile_definitions(${test} PRIVATE
    ROS_GRAPH_WATCHER="$<TARGET_FILE:ros_graph_watcher>"
    GRAPH_TEST_NODE="$<TARGET_FILE:graph_test_node>"
    GRAPH_TEST_ROS2_NODE="${CMAKE_CURRENT_SOURCE_DIR}/graph_test_ros2_node.py")
  add_dependencies(${test} ros_graph_watcher graph_test_node)
endforeach()

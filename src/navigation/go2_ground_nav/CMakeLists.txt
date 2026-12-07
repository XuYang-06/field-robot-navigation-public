cmake_minimum_required(VERSION 3.5)
project(go2_ground_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(unitree_api REQUIRED)
find_package(go2_sport_api REQUIRED)

add_library(ground_grid src/ground_grid.cpp)
target_include_directories(ground_grid PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(go2_grid_planner src/go2_grid_planner.cpp)
target_link_libraries(go2_grid_planner ground_grid)
ament_target_dependencies(go2_grid_planner rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs)
add_executable(go2_grid_planner_local_priority src/go2_grid_planner.cpp)
target_link_libraries(go2_grid_planner_local_priority ground_grid)
ament_target_dependencies(go2_grid_planner_local_priority rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs)
add_executable(go2_grid_planner_unified src/go2_grid_planner.cpp)
target_link_libraries(go2_grid_planner_unified ground_grid)
ament_target_dependencies(go2_grid_planner_unified rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs)

add_executable(go2_map_goal_bridge src/go2_map_goal_bridge.cpp)
ament_target_dependencies(go2_map_goal_bridge rclcpp nav_msgs geometry_msgs std_msgs)

add_executable(go2_sport_command_gate src/go2_sport_command_gate.cpp)
ament_target_dependencies(go2_sport_command_gate
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs unitree_api go2_sport_api)
foreach(_exported_dir ${go2_sport_api_INCLUDE_DIRS})
  # go2_sport_api installs its headers as include/include/common/*.h.
  target_include_directories(go2_sport_command_gate PRIVATE "${_exported_dir}/include")
endforeach()

install(TARGETS ground_grid go2_grid_planner go2_grid_planner_local_priority go2_grid_planner_unified go2_map_goal_bridge go2_sport_command_gate
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/pcd_navigation_interactive_sim.py
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/pcd_sim_obstacles.py
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/pcd_far_sim_bridge.py
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/pcd_far_real_bridge.py
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/pcd_far_real_visualizer.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/pcd_far_real_bridge.py
  DESTINATION lib/${PROJECT_NAME} RENAME pcd_far_unified_bridge.py)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/shared_obstacle_contract.py
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/far_navigation_visualization.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  foreach(_test control_continuity dynamic_obstacles timed_pose_buffer local_obstacle_grid turn_progress
      route_segment_diagnostics route_task_progress wheeled_high_speed live_floor_mask)
    add_executable(test_${_test} test/test_${_test}.cpp)
    target_link_libraries(test_${_test} ground_grid)
    target_compile_options(test_${_test} PRIVATE -UNDEBUG)
    add_test(NAME test_${_test} COMMAND test_${_test})
  endforeach()
  add_executable(test_ground_grid test/test_ground_grid.cpp)
  target_link_libraries(test_ground_grid ground_grid)
  add_test(NAME test_ground_grid COMMAND test_ground_grid)
  add_executable(test_raw_near_field test/test_raw_near_field.cpp)
  target_link_libraries(test_raw_near_field ground_grid)
  add_test(NAME test_raw_near_field COMMAND test_raw_near_field)
  add_executable(test_route_tracking test/test_route_tracking.cpp)
  target_link_libraries(test_route_tracking ground_grid)
  add_test(NAME test_route_tracking COMMAND test_route_tracking)
  add_executable(test_slope_support test/test_slope_support.cpp)
  target_link_libraries(test_slope_support ground_grid)
  add_test(NAME test_slope_support COMMAND test_slope_support)
  # User-scene CSV reproduction is an explicit offline test, not a CTest that
  # assumes private maps/results are present in every checkout.
  add_executable(test_ground_snapshot test/test_ground_snapshot.cpp)
  target_link_libraries(test_ground_snapshot ground_grid)
  # Offline CSV geometry comparison only: no ROS interfaces or motion output.
  add_executable(analyze_grid_snapshot test/analyze_grid_snapshot.cpp)
  target_link_libraries(analyze_grid_snapshot ground_grid)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_wheeled_parameters_ros COMMAND ${CMAKE_COMMAND} -E env
    GO2_GRID_PLANNER_EXEC=$<TARGET_FILE:go2_grid_planner_unified>
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_wheeled_parameters_ros.py)
  set_tests_properties(test_wheeled_parameters_ros PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
endif()

ament_package()

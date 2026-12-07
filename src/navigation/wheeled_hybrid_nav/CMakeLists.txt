cmake_minimum_required(VERSION 3.5)
project(wheeled_hybrid_nav)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ompl REQUIRED)
find_package(OpenMP REQUIRED)
set(SMAC_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/third_party/smac_planner)
add_library(wheeled_smac_core
  ${SMAC_ROOT}/src/a_star.cpp ${SMAC_ROOT}/src/node_se2.cpp ${SMAC_ROOT}/src/node_2d.cpp
  src/planner_core.cpp src/astar2d_core.cpp)
target_include_directories(wheeled_smac_core PUBLIC include ${SMAC_ROOT}/include ${OMPL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(wheeled_smac_core ${OMPL_LIBRARIES} OpenMP::OpenMP_CXX)
ament_target_dependencies(wheeled_smac_core nav2_costmap_2d)
add_executable(hybrid_planner src/hybrid_planner.cpp)
# Header-only source-time interpolation is shared with the existing obstacle producer.
target_include_directories(hybrid_planner PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../go2_ground_nav/include)
target_link_libraries(hybrid_planner wheeled_smac_core)
ament_target_dependencies(hybrid_planner rclcpp nav_msgs sensor_msgs geometry_msgs std_msgs visualization_msgs)
add_executable(hybrid_plan_csv src/hybrid_plan_csv.cpp)
target_link_libraries(hybrid_plan_csv wheeled_smac_core)
install(TARGETS wheeled_smac_core hybrid_planner hybrid_plan_csv
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/hybrid_follower.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/follower_core.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES third_party/smac_planner/LICENSE third_party/smac_planner/UPSTREAM.md
  DESTINATION share/${PROJECT_NAME}/third_party/smac_planner)
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_hybrid_core test/test_hybrid_core.cpp)
  target_link_libraries(test_hybrid_core wheeled_smac_core)
  target_compile_options(test_hybrid_core PRIVATE -UNDEBUG)
  add_test(NAME test_hybrid_core COMMAND test_hybrid_core)
  add_executable(test_astar2d_core test/test_astar2d_core.cpp)
  target_link_libraries(test_astar2d_core wheeled_smac_core)
  target_compile_options(test_astar2d_core PRIVATE -UNDEBUG)
  add_test(NAME test_astar2d_core COMMAND test_astar2d_core)
  add_executable(test_route_retention test/test_route_retention.cpp)
  target_link_libraries(test_route_retention wheeled_smac_core)
  target_compile_options(test_route_retention PRIVATE -UNDEBUG)
  add_test(NAME test_route_retention COMMAND test_route_retention)
  add_executable(test_visibility_fusion test/test_visibility_fusion.cpp)
  target_include_directories(test_visibility_fusion PRIVATE include)
  target_compile_options(test_visibility_fusion PRIVATE -UNDEBUG)
  add_test(NAME test_visibility_fusion COMMAND test_visibility_fusion)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_terrain_evidence COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/../wheeled_nav/test/test_terrain_evidence.py)
  add_test(NAME test_terrain_hazards_ros COMMAND ${CMAKE_COMMAND} -E env
    HYBRID_PLANNER_EXEC=$<TARGET_FILE:hybrid_planner>
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../wheeled_nav/test/test_terrain_hazards_ros.py)
  set_tests_properties(test_terrain_hazards_ros PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
  add_test(NAME test_hybrid_follower COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_follower.py)
  add_test(NAME test_astar2d_follower COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_astar2d_follower.py)
  add_test(NAME test_hybrid_collision_snapshot COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_collision_snapshot.py)
  add_test(NAME test_visibility_ros COMMAND ${CMAKE_COMMAND} -E env
    HYBRID_PLANNER_EXEC=$<TARGET_FILE:hybrid_planner>
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_visibility_ros.py)
  set_tests_properties(test_visibility_ros PROPERTIES TIMEOUT 180 RUN_SERIAL TRUE)
  add_test(NAME test_static_map_ros COMMAND ${CMAKE_COMMAND} -E env
    HYBRID_PLANNER_EXEC=$<TARGET_FILE:hybrid_planner>
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_static_map_ros.py)
  set_tests_properties(test_static_map_ros PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
  add_test(NAME test_astar2d_ros COMMAND ${CMAKE_COMMAND} -E env
    TEST_PLANNING_ALGORITHM=astar2d HYBRID_PLANNER_EXEC=$<TARGET_FILE:hybrid_planner>
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_static_map_ros.py)
  set_tests_properties(test_astar2d_ros PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
  add_test(NAME test_route_retention_ros COMMAND ${CMAKE_COMMAND} -E env
    HYBRID_PLANNER_EXEC=$<TARGET_FILE:hybrid_planner>
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_route_retention_ros.py)
  set_tests_properties(test_route_retention_ros PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
endif()
ament_package()

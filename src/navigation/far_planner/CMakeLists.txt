cmake_minimum_required(VERSION 3.5)
project(far_planner)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_BUILD_TYPE Release)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(visibility_graph_msg REQUIRED)

# Directories
include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${nav_msgs_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

link_directories(
  ${PCL_LIBRARY_DIRS}
  ${OpenCV_LIBRARY_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

# Build
set(SOURCES ${SOURCES}
  src/dynamic_graph.cpp
  src/planner_visualizer.cpp
  src/utility.cpp
  src/graph_planner.cpp
  src/contour_detector.cpp
  src/contour_graph.cpp
  src/map_handler.cpp
  src/scan_handler.cpp
  src/graph_msger.cpp
  src/terrain_planner.cpp
)

add_executable(${PROJECT_NAME} src/far_planner.cpp ${SOURCES})

ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs std_srvs sensor_msgs nav_msgs visualization_msgs pcl_conversions visibility_graph_msg tf2 tf2_ros tf2_geometry_msgs tf2_sensor_msgs)

target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES} ${OpenCV_LIBS})

# A separate executable allows the deployed FAR version to remain available.
add_executable(far_planner_unified src/far_planner.cpp ${SOURCES})
ament_target_dependencies(far_planner_unified rclcpp std_msgs std_srvs sensor_msgs nav_msgs
  visualization_msgs pcl_conversions visibility_graph_msg tf2 tf2_ros tf2_geometry_msgs tf2_sensor_msgs)
target_link_libraries(far_planner_unified ${PCL_LIBRARIES} ${OpenCV_LIBS})

install(TARGETS ${PROJECT_NAME} far_planner_unified DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})


if(BUILD_TESTING)
  # Runs the real contour replacement/rematching code with no ROS context or
  # DDS participants. The fixture supplies executable-owned static storage.
  enable_testing()
  add_executable(test_initial_heading_cost test/test_initial_heading_cost.cpp)
  target_compile_options(test_initial_heading_cost PRIVATE -UNDEBUG)
  add_test(NAME initial_heading_cost COMMAND test_initial_heading_cost)
  add_executable(test_route_diagnostics test/test_route_diagnostics.cpp)
  target_compile_options(test_route_diagnostics PRIVATE -UNDEBUG)
  add_test(NAME route_diagnostics COMMAND test_route_diagnostics)
  add_executable(test_snapshot_freshness test/test_snapshot_freshness.cpp)
  target_compile_options(test_snapshot_freshness PRIVATE -UNDEBUG)
  add_test(NAME snapshot_freshness COMMAND test_snapshot_freshness)
  add_executable(test_contour_lifetime
    test/test_contour_lifetime.cpp src/contour_graph.cpp src/utility.cpp)
  ament_target_dependencies(test_contour_lifetime rclcpp std_msgs sensor_msgs nav_msgs
    visualization_msgs pcl_conversions visibility_graph_msg tf2 tf2_ros tf2_geometry_msgs tf2_sensor_msgs)
  target_link_libraries(test_contour_lifetime ${PCL_LIBRARIES} ${OpenCV_LIBS})
  add_test(NAME contour_lifetime COMMAND test_contour_lifetime)
  add_executable(test_goal_odometry test/test_goal_odometry.cpp
    src/graph_planner.cpp src/contour_graph.cpp src/utility.cpp)
  ament_target_dependencies(test_goal_odometry rclcpp std_msgs sensor_msgs nav_msgs
    visualization_msgs pcl_conversions visibility_graph_msg tf2 tf2_ros tf2_geometry_msgs tf2_sensor_msgs)
  # Link only exercised GraphPlanner methods; graph-search transport and map
  # ownership remain in the production executable.
  target_compile_options(test_goal_odometry PRIVATE -ffunction-sections -fdata-sections)
  target_link_libraries(test_goal_odometry ${PCL_LIBRARIES} ${OpenCV_LIBS} -Wl,--gc-sections)
  add_test(NAME goal_odometry COMMAND test_goal_odometry)
endif()

ament_package()

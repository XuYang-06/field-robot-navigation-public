cmake_minimum_required(VERSION 3.5)
project(ndt_initial_localizer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features registration)
find_package(ndt_omp REQUIRED)

# TEASER++ is an optional robust global-registration frontend.  The project
# build script installs a pinned copy under .deps/teaserpp, but keeping the
# dependency optional preserves the historical grid-search fallback on hosts
# where the library has not been built yet.
find_package(teaserpp QUIET CONFIG)
if(teaserpp_FOUND)
  add_compile_definitions(HAVE_TEASERPP)
  message(STATUS "TEASER++ frontend enabled")
else()
  message(WARNING "TEASER++ not found; robust FPFH frontend will fall back to grid matching")
endif()

set(SMALL_GICP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/small_gicp")
if(EXISTS "${SMALL_GICP_DIR}/CMakeLists.txt")
  set(BUILD_HELPER ON CACHE BOOL "Build small_gicp helper library" FORCE)
  set(BUILD_TESTS OFF CACHE BOOL "Disable small_gicp tests" FORCE)
  set(BUILD_EXAMPLES OFF CACHE BOOL "Disable small_gicp examples" FORCE)
  set(BUILD_BENCHMARKS OFF CACHE BOOL "Disable small_gicp benchmarks" FORCE)
  set(BUILD_PYTHON_BINDINGS OFF CACHE BOOL "Disable small_gicp python bindings" FORCE)
  set(BUILD_WITH_PCL OFF CACHE BOOL "Disable small_gicp PCL interface" FORCE)
  add_subdirectory("${SMALL_GICP_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/small_gicp")
  add_compile_definitions(HAVE_SMALL_GICP)
endif()

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${ndt_omp_INCLUDE_DIRS}
)
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(initial_localizer_node src/initial_localizer_node.cpp)
target_link_libraries(initial_localizer_node ${ndt_omp_LIBRARIES} ${PCL_LIBRARIES})
if(teaserpp_FOUND)
  target_link_libraries(initial_localizer_node teaserpp::teaser_registration)
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
  # GCC 9 can ICE while optimizing this PCL/Eigen-heavy translation unit at -O3.
  target_compile_options(initial_localizer_node PRIVATE -O1)
endif()
if(TARGET small_gicp)
  target_link_libraries(initial_localizer_node small_gicp)
endif()
ament_target_dependencies(
  initial_localizer_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
)

add_executable(localization_command_gate src/localization_command_gate.cpp)
ament_target_dependencies(
  localization_command_gate
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
)

add_executable(navigation_chain_monitor src/navigation_chain_monitor.cpp)
ament_target_dependencies(
  navigation_chain_monitor
  rclcpp
  sensor_msgs
  nav_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
)

add_executable(pcd_map_inspector src/pcd_map_inspector.cpp)
target_link_libraries(pcd_map_inspector ${PCL_LIBRARIES})

add_executable(synthetic_localization_feeder src/synthetic_localization_feeder.cpp)
target_link_libraries(synthetic_localization_feeder ${PCL_LIBRARIES})
ament_target_dependencies(
  synthetic_localization_feeder
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  pcl_conversions
)

install(TARGETS
  initial_localizer_node
  localization_command_gate
  navigation_chain_monitor
  pcd_map_inspector
  synthetic_localization_feeder
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_robot_ground_support test/test_robot_ground_support.cpp)
  target_include_directories(test_robot_ground_support PRIVATE include)
  add_test(NAME robot_ground_support COMMAND test_robot_ground_support)
  add_executable(test_candidate_consistency test/test_candidate_consistency.cpp)
  target_include_directories(test_candidate_consistency PRIVATE include)
  add_test(NAME candidate_consistency COMMAND test_candidate_consistency)
endif()

ament_package()

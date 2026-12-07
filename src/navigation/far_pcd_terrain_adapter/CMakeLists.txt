cmake_minimum_required(VERSION 3.5)
project(far_pcd_terrain_adapter)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(far_pcd_terrain_adapter_node src/far_pcd_terrain_adapter_node.cpp)
target_include_directories(far_pcd_terrain_adapter_node PRIVATE include)
target_link_libraries(far_pcd_terrain_adapter_node ${PCL_LIBRARIES})
ament_target_dependencies(
  far_pcd_terrain_adapter_node
  geometry_msgs
  nav_msgs
  pcl_conversions
  rclcpp
  sensor_msgs
  std_msgs
)

install(TARGETS far_pcd_terrain_adapter_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README_CN.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_surface_height test/test_surface_height.cpp)
  target_include_directories(test_surface_height PRIVATE include)
  target_compile_options(test_surface_height PRIVATE -UNDEBUG)
  add_test(NAME test_surface_height COMMAND test_surface_height)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_stable_terrain_ros COMMAND ${CMAKE_COMMAND} -E env
    TERRAIN_ADAPTER_EXEC=$<TARGET_FILE:far_pcd_terrain_adapter_node>
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_stable_terrain_ros.py)
  set_tests_properties(test_stable_terrain_ros PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
endif()

ament_package()

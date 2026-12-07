cmake_minimum_required(VERSION 3.5)
project(local_route_repair)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(local_route_repair_grid_astar_plugin SHARED
  src/grid_astar_rejoin_plugin.cpp
)
target_include_directories(local_route_repair_grid_astar_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(local_route_repair_grid_astar_plugin pluginlib)

pluginlib_export_plugin_description_file(local_route_repair plugins.xml)

add_executable(local_route_repair_node src/local_route_repair_node.cpp)
target_include_directories(local_route_repair_node PRIVATE include)
ament_target_dependencies(local_route_repair_node
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  visualization_msgs
)

add_executable(local_route_repair_plugin_probe src/plugin_probe.cpp)
target_include_directories(local_route_repair_plugin_probe PRIVATE include)
ament_target_dependencies(local_route_repair_plugin_probe pluginlib)

install(
  TARGETS
    local_route_repair_grid_astar_plugin
    local_route_repair_node
    local_route_repair_plugin_probe
  EXPORT export_local_route_repair
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
install(FILES plugins.xml README_CN.md LICENSE DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(local_route_repair_grid_astar_plugin)
ament_export_dependencies(pluginlib)
ament_export_targets(export_local_route_repair HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grid_astar_rejoin test/test_grid_astar_rejoin.cpp)
  if(TARGET test_grid_astar_rejoin)
    target_include_directories(test_grid_astar_rejoin PRIVATE include)
    target_link_libraries(test_grid_astar_rejoin local_route_repair_grid_astar_plugin)
  endif()
endif()

ament_package()

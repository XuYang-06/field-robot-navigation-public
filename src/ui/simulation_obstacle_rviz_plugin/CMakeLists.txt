cmake_minimum_required(VERSION 3.5)
project(simulation_obstacle_rviz_plugin)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(${PROJECT_NAME} SHARED src/obstacle_tools.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE include)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp geometry_msgs std_msgs rviz_common rviz_rendering pluginlib)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)
install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
if(BUILD_TESTING)
  enable_testing()
  add_executable(obstacle_plugin_load_smoke test/plugin_load_smoke.cpp)
  ament_target_dependencies(obstacle_plugin_load_smoke pluginlib rviz_common)
  target_link_libraries(obstacle_plugin_load_smoke Qt5::Widgets)
  add_test(NAME obstacle_plugin_load_smoke COMMAND obstacle_plugin_load_smoke)
  set_tests_properties(obstacle_plugin_load_smoke PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
endif()
ament_package()

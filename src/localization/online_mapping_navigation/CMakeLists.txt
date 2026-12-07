cmake_minimum_required(VERSION 3.5)
project(online_mapping_navigation)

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
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

include_directories(${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})
link_directories(${PCL_LIBRARY_DIRS})

add_executable(online_mapping_health_monitor src/online_mapping_health_monitor.cpp)
ament_target_dependencies(
  online_mapping_health_monitor
  rclcpp sensor_msgs nav_msgs std_msgs std_srvs tf2)

add_executable(online_map_recorder src/online_map_recorder.cpp)
target_link_libraries(online_map_recorder ${PCL_LIBRARIES})
ament_target_dependencies(
  online_map_recorder
  rclcpp sensor_msgs std_msgs std_srvs pcl_conversions)

add_executable(localization_drift_monitor src/localization_drift_monitor.cpp)
ament_target_dependencies(
  localization_drift_monitor
  rclcpp nav_msgs std_msgs std_srvs tf2)

install(TARGETS
  online_mapping_health_monitor
  online_map_recorder
  localization_drift_monitor
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()

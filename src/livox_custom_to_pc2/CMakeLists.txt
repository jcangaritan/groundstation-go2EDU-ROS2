cmake_minimum_required(VERSION 3.8)
project(livox_custom_to_pc2)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(livox_custom_to_pc2_node src/livox_custom_to_pc2.cpp)
ament_target_dependencies(livox_custom_to_pc2_node rclcpp sensor_msgs livox_ros_driver2)

install(TARGETS livox_custom_to_pc2_node DESTINATION lib/${PROJECT_NAME})

ament_package()

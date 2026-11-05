cmake_minimum_required(VERSION 3.8)
project(x2_cloud_adapter)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-O3 -Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(cloud_adapter src/cloud_adapter.cpp)
ament_target_dependencies(cloud_adapter rclcpp sensor_msgs)

add_executable(slam_publisher src/slam_publisher.cpp)
ament_target_dependencies(slam_publisher rclcpp nav_msgs geometry_msgs tf2_ros)

install(TARGETS cloud_adapter slam_publisher DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()

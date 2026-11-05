cmake_minimum_required(VERSION 3.8)
project(x2_nav)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(GTSAM QUIET)   # only pgo_offline needs it; the robot builds without

# Sources are compiled from the PATCHED copies of FASTLIO2_ROS2's packages, so these tools
# run identical code to pgo_node / localizer_node. tools/bootstrap_nav_ws.sh passes the paths.
if(NOT FASTLIO2_LOC_DIR)
  message(FATAL_ERROR "pass -DFASTLIO2_LOC_DIR=<patched localizer package dir> (tools/bootstrap_nav_ws.sh does)")
endif()
set(LOC_SRC ${FASTLIO2_LOC_DIR}/src/localizers/icp_localizer.cpp ${FASTLIO2_LOC_DIR}/src/localizers/commons.cpp)
set(LOC_INC ${FASTLIO2_LOC_DIR}/src/localizers ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS})
set(TARGETS localizer_offline localizer_live)

add_executable(localizer_offline src/localizer_offline.cpp ${LOC_SRC})
target_include_directories(localizer_offline PRIVATE ${LOC_INC})
ament_target_dependencies(localizer_offline rclcpp rosbag2_cpp nav_msgs sensor_msgs pcl_conversions)
target_link_libraries(localizer_offline ${PCL_LIBRARIES} yaml-cpp)

add_executable(localizer_live src/localizer_live.cpp ${LOC_SRC})
target_include_directories(localizer_live PRIVATE ${LOC_INC})
ament_target_dependencies(localizer_live rclcpp nav_msgs sensor_msgs std_msgs pcl_conversions)
target_link_libraries(localizer_live ${PCL_LIBRARIES} yaml-cpp)

if(GTSAM_FOUND AND FASTLIO2_PGO_DIR)
  add_executable(pgo_offline
    src/pgo_offline.cpp
    ${FASTLIO2_PGO_DIR}/src/pgos/simple_pgo.cpp
    ${FASTLIO2_PGO_DIR}/src/pgos/commons.cpp)
  target_include_directories(pgo_offline PRIVATE ${FASTLIO2_PGO_DIR}/src/pgos ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(pgo_offline rclcpp rosbag2_cpp nav_msgs sensor_msgs pcl_conversions)
  target_link_libraries(pgo_offline ${PCL_LIBRARIES} gtsam yaml-cpp)
  list(APPEND TARGETS pgo_offline)
else()
  message(STATUS "GTSAM or FASTLIO2_PGO_DIR missing: pgo_offline NOT built (fine on the robot)")
endif()

install(TARGETS ${TARGETS} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_package()

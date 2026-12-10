cmake_minimum_required(VERSION 3.8)
project(closest_point)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Threads REQUIRED)

# Slamtec RPLiDAR SDK (build it first with `make` in the SDK directory)
set(RPLIDAR_SDK_DIR "$ENV{HOME}/ClonedRepos/rplidar_sdk" CACHE PATH "Path to the rplidar_sdk checkout")
set(RPLIDAR_SDK_LIB "${RPLIDAR_SDK_DIR}/output/Linux/Release/libsl_lidar_sdk.a")
if(NOT EXISTS "${RPLIDAR_SDK_LIB}")
  message(FATAL_ERROR "RPLiDAR SDK library not found at ${RPLIDAR_SDK_LIB}; run `make` in ${RPLIDAR_SDK_DIR} or set -DRPLIDAR_SDK_DIR=...")
endif()

add_executable(closest_point_node closest_point_node.cpp)
target_include_directories(closest_point_node PRIVATE
  "${RPLIDAR_SDK_DIR}/sdk/include"
  "${RPLIDAR_SDK_DIR}/sdk/src")
target_link_libraries(closest_point_node "${RPLIDAR_SDK_LIB}" Threads::Threads)
ament_target_dependencies(closest_point_node rclcpp geometry_msgs)

install(TARGETS closest_point_node DESTINATION lib/${PROJECT_NAME})

ament_package()

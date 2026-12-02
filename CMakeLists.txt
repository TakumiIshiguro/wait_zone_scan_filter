cmake_minimum_required(VERSION 3.8)
project(wait_zone_scan_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(wait_zone_scan_filter_component SHARED
  src/wait_zone_scan_filter.cpp
)
target_compile_features(wait_zone_scan_filter_component PUBLIC cxx_std_17)
target_include_directories(wait_zone_scan_filter_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(wait_zone_scan_filter_component
  rclcpp
  rclcpp_components
  sensor_msgs
  nav_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
)

# コンポーネント (wait_zone_scan_filter::WaitZoneScanFilter) と、単体の実行ファイル wait_zone_scan_filter
rclcpp_components_register_node(wait_zone_scan_filter_component
  PLUGIN "wait_zone_scan_filter::WaitZoneScanFilter"
  EXECUTABLE wait_zone_scan_filter
)

install(
  TARGETS wait_zone_scan_filter_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()

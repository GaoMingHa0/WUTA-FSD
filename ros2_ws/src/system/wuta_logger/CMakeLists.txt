cmake_minimum_required(VERSION 3.8)
project(wuta_logger)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(autoware_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(wuta_msgs REQUIRED)

add_executable(wuta_logger_node src/wuta_logger_node.cpp)

target_include_directories(wuta_logger_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

ament_target_dependencies(wuta_logger_node
  rclcpp
  ament_index_cpp
  builtin_interfaces
  autoware_msgs
  geometry_msgs
  std_msgs
  wuta_msgs
)

install(TARGETS wuta_logger_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()

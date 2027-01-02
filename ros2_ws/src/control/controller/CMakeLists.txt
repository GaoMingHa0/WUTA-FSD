cmake_minimum_required(VERSION 3.8)
project(controller)

set(CMAKE_CXX_STANDARD 17)

# 默认构建也要满足 MPC 的实时预算，保留显式指定的 Debug 等配置。
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(autoware_msgs REQUIRED)
find_package(wuta_msgs REQUIRED)
find_package(wuta_tools REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(controller_node
  src/controller_node.cpp
  src/twist_filter.cpp
  src/MPC.cpp
)

target_include_directories(controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

ament_target_dependencies(controller_node
  rclcpp
  geometry_msgs
  std_msgs
  visualization_msgs
  autoware_msgs
  wuta_msgs
  wuta_tools
)

target_link_libraries(controller_node
  Eigen3::Eigen
)

install(TARGETS controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}
  )
endif()

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_speed_pid test/test_speed_pid.cpp)
  target_include_directories(test_speed_pid PRIVATE include)
  add_test(NAME speed_pid COMMAND test_speed_pid)
  add_executable(test_mpc test/test_mpc.cpp src/MPC.cpp)
  target_include_directories(test_mpc PRIVATE include)
  target_link_libraries(test_mpc Eigen3::Eigen)
  add_test(NAME mpc COMMAND test_mpc)
endif()

ament_package()

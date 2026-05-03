cmake_minimum_required(VERSION 3.8)
project(rs_motor_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

ament_export_dependencies(rosidl_default_runtime)

include_directories(
  include
)

add_library(${PROJECT_NAME}_lib
  src/motor_cfg.cpp
)

set_target_properties(${PROJECT_NAME}_lib PROPERTIES
  OUTPUT_NAME ${PROJECT_NAME}
)

ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  std_msgs
  sensor_msgs
)

# MIT 제어 노드
add_executable(motor_control_set_node
  src/main.cpp
)

ament_target_dependencies(motor_control_set_node
  rclcpp
  std_msgs
)

target_link_libraries(motor_control_set_node
  ${PROJECT_NAME}_lib
)

# 모터 각도 모니터링 노드
add_executable(motor_monitor_node
  src/motor_monitor_node.cpp
)

ament_target_dependencies(motor_monitor_node
  rclcpp
  std_msgs
)

target_link_libraries(motor_monitor_node
  ${PROJECT_NAME}_lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS
    ${PROJECT_NAME}_lib
    motor_control_set_node
    motor_monitor_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
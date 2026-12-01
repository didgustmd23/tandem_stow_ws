cmake_minimum_required(VERSION 3.16)
project(ts_executor)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ts_interfaces REQUIRED)
find_package(rosgraph_msgs REQUIRED)

add_executable(drive_gate src/drive_gate.cpp)
ament_target_dependencies(drive_gate rclcpp geometry_msgs nav_msgs ts_interfaces)

add_executable(task_executor src/task_executor.cpp)
ament_target_dependencies(task_executor rclcpp rclcpp_action geometry_msgs sensor_msgs ts_interfaces)

# 시뮬레이션 시각 줄이기(시뮬레이션 전용)
add_executable(clock_throttle src/clock_throttle.cpp)
ament_target_dependencies(clock_throttle rclcpp rosgraph_msgs)

install(TARGETS drive_gate task_executor clock_throttle DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()

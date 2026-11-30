cmake_minimum_required(VERSION 3.20)
project(tracetools_launch_examples)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(ping
  src/ping.cpp
)
target_link_libraries(ping PRIVATE
  ament_cmake_ros_core::ament_ros_defaults
  rclcpp::rclcpp
  std_msgs::std_msgs
)

add_executable(pong
  src/pong.cpp
)
target_link_libraries(pong PRIVATE
  ament_cmake_ros_core::ament_ros_defaults
  rclcpp::rclcpp
  std_msgs::std_msgs
)

install(TARGETS
  ping
  pong
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

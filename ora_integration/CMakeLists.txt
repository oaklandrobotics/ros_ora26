cmake_minimum_required(VERSION 3.8)
project(ora_integration)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(ora_interfaces REQUIRED)

add_executable(imu_interface
  src/imu_interface.cpp
  src/can/socket_can.cpp
  src/can/epoll_event_loop.cpp
)

add_executable(integration_manager
  src/integration_manager.cpp
)

ament_target_dependencies(imu_interface
  rclcpp ament_index_cpp rclcpp_lifecycle lifecycle_msgs
  std_srvs sensor_msgs diagnostic_msgs ora_interfaces
)

ament_target_dependencies(integration_manager
  rclcpp ament_index_cpp rclcpp_lifecycle lifecycle_msgs
  std_srvs diagnostic_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS
  imu_interface
  integration_manager
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
